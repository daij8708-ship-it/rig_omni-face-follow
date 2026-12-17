#include "detector.h"
#include "sdkconfig.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include <new>
#include "human_face_detect.hpp"
#include <atomic>
#include <list>
#include "esp_timer.h"

#if !CONFIG_FREERTOS_TASK_CREATE_ALLOW_EXT_MEM || !CONFIG_SPIRAM ||                                    \
    !CONFIG_HUMAN_FACE_DETECT_MODEL_IN_FLASH_RODATA || !CONFIG_FLASH_HUMAN_FACE_DETECT_MSRMNP_S8_V1 || \
    !CONFIG_COMPILER_CXX_EXCEPTIONS
#error \
    "The onboard detector requires PSRAM, external task stacks, exceptions and the embedded int8 model pair"
#endif
namespace {
constexpr auto caps = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
// The prebuilt FlatBuffers archive and STL containers call operator new.
// Gate the two C++ ABI entry points by the sole inference task *and* the
// construction/run/destruction scope. No global PSRAM policy change.
std::atomic<TaskHandle_t> owner{nullptr};
struct AllocationScope {
    AllocationScope() { owner.store(xTaskGetCurrentTaskHandle()); }
    ~AllocationScope() { owner.store(nullptr); }
};
inline bool inDetector() {
    const auto active = owner.load();
    return active && !xPortInIsrContext() && active == xTaskGetCurrentTaskHandle();
}
void* checked(void* p, size_t n) {
    if (!p && n) throw std::bad_alloc{};
    return p;
}
uint32_t external(uint32_t requested) {
    // Preserve PIE alignment. An incompatible DMA/internal request must
    // not quietly consume the voice service's DRAM.
    if (requested & (MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA)) throw std::bad_alloc{};
    return caps | (requested & MALLOC_CAP_SIMD);
}
}  // namespace
extern "C" {
void* arm_face_malloc(size_t n) {
    return checked(heap_caps_malloc(n, caps), n);
}
void* arm_face_calloc(size_t n, size_t s) {
    return checked(heap_caps_calloc(n, s, caps), n && s);
}
void* arm_face_caps_malloc(size_t n, uint32_t c) {
    return checked(heap_caps_malloc(n, external(c)), n);
}
void* arm_face_aligned(size_t a, size_t n, uint32_t c) {
    return checked(heap_caps_aligned_alloc(a, n, external(c)), n);
}
void* arm_face_aligned_zero(size_t a, size_t n, size_t s, uint32_t c) {
    return checked(heap_caps_aligned_calloc(a, n, s, external(c)), n && s);
}
void* __real__Znwj(size_t);
void* __real__Znaj(size_t);
void* __wrap__Znwj(size_t n) {
    return inDetector() ? arm_face_malloc(n ? n : 1) : __real__Znwj(n);
}
void* __wrap__Znaj(size_t n) {
    return inDetector() ? arm_face_malloc(n ? n : 1) : __real__Znaj(n);
}
}
namespace arm_face::vision {
// Use the exact two official MSRMNP_S8_V1 stages. Split their execution
// so that a busy background cannot require ten separate refinement runs.
struct Cascade {
    human_face_detect::MSR msr{"human_face_detect_msr_s8_v1.espdl", .35f, .50f};
    human_face_detect::MNP mnp{"human_face_detect_mnp_s8_v1.espdl", .50f, .50f};
};
bool Engine::open() {
    if (model || heap_caps_get_largest_free_block(caps) < 512 * 1024 ||
        heap_caps_get_free_size(caps) < 1536 * 1024)
        return false;
    AllocationScope scope;
    try {
        model = new Cascade;
        return true;
    } catch (const std::bad_alloc&) {
        return false;
    }
}
bool Engine::detect(uint8_t* rgb, Selector& out) {
    if (!model || !rgb || heap_caps_get_free_size(caps) < 256 * 1024) return false;
    AllocationScope scope;
    try {
        auto& stages = *static_cast<Cascade*>(model);
        dl::image::img_t image{rgb, width, height, dl::image::DL_IMAGE_PIX_TYPE_RGB888};
        const auto start = esp_timer_get_time();
        auto& roi = stages.msr.run(image);
        const auto split = esp_timer_get_time();
        out.msrUs = uint32_t(split - start);
        out.proposals = roi.size();
        // MSR returns score-ranked NMS survivors. Give a continuing track
        // one priority slot, leaving the other slots in confidence order.
        auto nearest = roi.end();
        int distance = 52 * 52 + 1;
        for (auto it = roi.begin(); it != roi.end();) {
            const auto& b = it->box;
            if (b.size() != 4 || !std::isfinite(it->score)) return false;
            if (b[0] < 0 || b[1] < 0 || b[2] >= width || b[3] >= height || b[0] >= b[2] ||
                b[1] >= b[3] || b[2] <= pad || b[0] >= width - pad) {
                it = roi.erase(it);
                continue;
            }
            if (out.history) {
                const int dx = b[0] + b[2] - 2 * pad - out.previous.x, dy = b[1] + b[3] - out.previous.y;
                const int d = dx * dx + dy * dy;
                if (d < distance) {
                    nearest = it;
                    distance = d;
                }
            }
            ++it;
        }
        if (nearest != roi.end()) roi.splice(roi.begin(), roi, nearest);
        Candidate candidates[maxRefine]{};
        int count = 0;
        while (!roi.empty() && out.refined < maxRefine) {
            std::list<dl::detect::result_t> one;
            one.splice(one.begin(), roi, roi.begin());
            const auto& results = stages.mnp.run(image, one);
            ++out.refined;
            // ESP-DL 3.3.0 MNP reports max(softmax), including confident
            // background. For this pinned S8 model logits are [bg,face].
            // Check the winning class for this ROI before using its score.
            auto* logits = stages.mnp.get_raw_model()->get_output("score");
            if (!logits || logits->dtype != dl::DATA_TYPE_INT8 || logits->get_size() != 2 ||
                logits->exponent != -4 || !logits->data)
                return false;
            const auto* q = static_cast<const int8_t*>(logits->data);
            if (q[1] <= q[0]) {
                ++out.background;
                continue;
            }
            for (const auto& result : results) {
                const auto& b = result.box;
                if (b.size() != 4 || !std::isfinite(result.score)) return false;
                if (count == maxRefine) return false;
                auto c = fromCanvas(b[0], b[1], b[2], b[3], result.score);
                int i = count++;
                while (i > 0 && candidates[i - 1].box.score < c.box.score) {
                    candidates[i] = candidates[i - 1];
                    --i;
                }
                candidates[i] = c;
            }
        }
        for (int i = 0; i < count; ++i) {
            out.add(candidates[i]);
            for (int j = i + 1; j < count;) {
                if (!overlaps(candidates[i], candidates[j])) {
                    ++j;
                    continue;
                }
                for (int k = j; k + 1 < count; ++k) candidates[k] = candidates[k + 1];
                --count;
            }
        }
        out.mnpUs = uint32_t(esp_timer_get_time() - split);
        return true;
    } catch (const std::bad_alloc&) {
        return false;
    }
}
Engine::~Engine() {
    AllocationScope scope;
    delete static_cast<Cascade*>(model);
}
}  // namespace arm_face::vision
