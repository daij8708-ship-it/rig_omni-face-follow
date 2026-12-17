#include "camera_task.h"
#include "detector.h"
#include <memory>
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace arm_face {
namespace {
constexpr auto external = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
constexpr auto internal = MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT;
uint32_t low(uint32_t previous, uint32_t current) {
    return previous && previous < current ? previous : current;
}
const char* run() {
    using namespace vision;
    auto started = esp_timer_get_time();
    CameraStats stats{};
    std::unique_ptr<uint8_t, decltype(&heap_caps_free)> pixels(
        static_cast<uint8_t*>(heap_caps_aligned_alloc(16, bytes, external)), heap_caps_free);
    if (!pixels) return "VISION_MEMORY";
    Engine engine;
    if (!engine.open()) return "MODEL_LOAD";
    Selector selector{};
    Track track{};
    int64_t first = 0, done = esp_timer_get_time(), previousCapture = 0;
    stats.loadUs = uint32_t(done - started);
    // Get only frames already in the queue. The original camera and sensor
    // settings are kept; the native photo tool holds a mutually exclusive lease.
    while (!cameraCancelled()) {
        const int64_t now = esp_timer_get_time();
        if (now - done > gapUs) return "CAMERA_TIMEOUT";
        if (!esp_camera_available_frames()) {
            vTaskDelay(pdMS_TO_TICKS(4));
            continue;
        }
        camera_fb_t* fb = esp_camera_fb_get();
        if (!fb) return "CAMERA_READ";
        const int64_t capture = int64_t(fb->timestamp.tv_sec) * 1000000 + fb->timestamp.tv_usec;
        const int64_t read = esp_timer_get_time();
        const bool current = capture >= started && capture > previousCapture && capture <= read &&
                             read - capture <= 150000;
        const bool ok = fb->format == PIXFORMAT_RGB565 && fb->width == 240 && fb->height == 240 &&
                        (!current || canvas(fb->buf, fb->len, pixels.get()));
        esp_camera_fb_return(fb);
        if (!ok) return "CAMERA_FORMAT";
        if (!current) {
            ++stats.drops;
            vTaskDelay(1);
            continue;
        }
        if (cameraCancelled()) break;
        selector.begin(capture);
        const auto before = esp_timer_get_time();
        if (!engine.detect(pixels.get(), selector)) return "INFERENCE";
        done = esp_timer_get_time();
        if (cameraCancelled()) break;
        if (!first) first = done;
        previousCapture = capture;
        const bool fresh = done >= capture && done - capture <= frameUs;
        const Box box = fresh ? selector.finish(capture) : Box{};
        const bool confirmed = track.push(box, capture);
        stats.frame = {
            stats.frame.id + 1, capture,   box.x,     box.y,
            box.size,           box.score, confirmed, !fresh || (selector.eligible && !box.size)};
        stats.inferUs = uint32_t(done - before);
        stats.latencyUs = uint32_t(done - capture);
        stats.people = selector.eligible;
        if (box.size) ++stats.found;
        if (confirmed) ++stats.confirmed;
        if (!fresh) ++stats.stale;
        stats.stackFree = uxTaskGetStackHighWaterMark(nullptr);
        stats.internalMin = low(stats.internalMin, heap_caps_get_largest_free_block(internal));
        stats.psramMin = low(stats.psramMin, heap_caps_get_free_size(external));
        if (done > first) stats.fps = (stats.frame.id - 1) * 1.e6f / float(done - first);
        publishCamera(stats);
        vTaskDelay(1);
    }
    return nullptr;
}
}  // namespace

void cameraTask(void*) {
    // All model and canvas destructors run before the control task reaps the
    // suspended task. Deleting a running PSRAM-stack task would be unsafe.
    const char* failure = nullptr;
    try {
        failure = run();
    } catch (...) {
        failure = "VISION_EXCEPTION";
    }
    cameraFinished(failure);
    vTaskSuspend(nullptr);
}
}  // namespace arm_face
