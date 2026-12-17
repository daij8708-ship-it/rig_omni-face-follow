#pragma once
#include <cstddef>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <cstdint>

// The OV camera's first byte contains red. Convert once to interleaved
// RGB888, with the sensor's existing mirror/flip. The pinned MSR and MNP
// preprocessors do their own RGB -> BGR quantization. Never swap twice.
namespace arm_face::vision {
constexpr int width = 160, height = 120, pad = 20, bytes = width * height * 3;
constexpr int64_t frameUs = 1200000, gapUs = 1500000, historyUs = gapUs;
constexpr int maxRefine = 3;
struct Box {
    int x = 0, y = 0, size = 0, hits = 0;
    float score = 0;
};
inline bool canvas(const uint8_t* src, size_t n, uint8_t* dst) {
    if (!src || !dst || n != 240 * 240 * 2) return false;
    // Area filter in the three component planes. Scale the 2x2 sums to
    // 8 bits, not back to a second quantized 565 image. Preserve square faces.
    for (int y = 0; y < height; ++y) {
        auto* row = dst + y * width * 3;
        memset(row, 0, pad * 3);
        memset(row + (width - pad) * 3, 0, pad * 3);
        for (int x = 0; x < 120; ++x) {
            const uint8_t* p = src + y * 960 + x * 4;
            unsigned r = 0, g = 0, b = 0;
            for (int k = 0; k < 4; ++k) {
                auto* v = p + (k >> 1) * 480 + (k & 1) * 2;
                r += v[0] >> 3;
                g += ((v[0] & 7) << 3) | (v[1] >> 5);
                b += v[1] & 31;
            }
            auto* q = row + (pad + x) * 3;
            q[0] = uint8_t((r * 255 + 62) / 124);
            q[1] = uint8_t((g * 255 + 126) / 252);
            q[2] = uint8_t((b * 255 + 62) / 124);
        }
    }
    return true;
}
struct Candidate {
    Box box{};
    int area = 0, height = 0;
};
inline Candidate fromCanvas(int left, int top, int right, int bottom, float score) {
    if (!(score >= .70f && score <= 1.f) || left < 0 || top < 0 || right >= width || bottom >= height ||
        left >= right || top >= bottom || right <= pad || left >= width - pad)
        return {};
    if (left < pad) left = pad;
    if (right > width - pad) right = width - pad;
    const int x = left + right - 2 * pad, y = top + bottom, w = 2 * (right - left),
              h = 2 * (bottom - top);
    if (x < 8 || x > 232 || y < 8 || y > 232 || w < 14 || w > 140 || h < 8 || h > 3 * w || 2 * h < w)
        return {};
    return {{x, y, w, 1, score}, w * h, h};
}

// MNP is invoked one ROI at a time to check the actual winning class.
// Merge repeated detections of one face before counting people or locking.
inline bool overlaps(const Candidate& a, const Candidate& b) {
    const int dx = 2 * abs(a.box.x - b.box.x), dy = 2 * abs(a.box.y - b.box.y);
    int w = a.box.size + b.box.size - dx, h = a.height + b.height - dy;
    if (w <= 0 || h <= 0) return false;
    if (w > 2 * a.box.size) w = 2 * a.box.size;
    if (w > 2 * b.box.size) w = 2 * b.box.size;
    if (h > 2 * a.height) h = 2 * a.height;
    if (h > 2 * b.height) h = 2 * b.height;
    return 3 * w * h > 4 * (a.area + b.area);  // Intersection over union > 0.50
}
// One owner per optical track. Do not silently switch to another face
// while the old track has merely missed a few frames. No recognition.
struct Selector {
    Box previous{};
    int64_t at = 0;
    int eligible = 0, raw = 0;
    uint32_t proposals = 0, refined = 0, background = 0, msrUs = 0, mnpUs = 0;
    Candidate chosen{};
    bool history = false;
    int cost = 0;
    void begin(int64_t ts) {
        history = previous.size && ts > at && ts - at <= historyUs;
        if (!history) {
            previous = {};
            at = 0;
        }
        cost = 0;
        eligible = raw = 0;
        chosen = {};
        proposals = refined = background = msrUs = mnpUs = 0;
    }
    void add(const Candidate& c) {
        ++raw;
        const auto& b = c.box;
        if (!b.size) return;
        ++eligible;
        const int dx = previous.x - b.x, dy = previous.y - b.y;
        const int d = dx * dx + dy * dy;
        if (history && (d > 52 * 52 || b.size * 2 < previous.size || previous.size * 2 < b.size)) return;
        if (chosen.box.size && history && d > cost) return;
        if (chosen.box.size && (!history || cost == d) &&
            (c.area < chosen.area || (c.area == chosen.area && b.score <= chosen.box.score)))
            return;
        chosen = c;
        cost = d;
    }
    Box finish(int64_t ts) {
        if (chosen.box.size) {
            previous = chosen.box;
            at = ts;
        }
        return chosen.box;
    }
};

// Frame history is local to one vision session. Never count a stale frame.
struct Track {
    Box previous{};
    int64_t timestamp = 0;
    bool push(Box b, int64_t stamp) {
        if (stamp <= timestamp || !b.size) {
            previous = {};
            if (stamp > timestamp) timestamp = stamp;
            return false;
        }
        const int dx = b.x - previous.x, dy = b.y - previous.y;
        const bool confirmed = previous.size && stamp - timestamp <= gapUs && dx * dx <= 18 * 18 &&
                               dy * dy <= 16 * 16 && b.size * 2 > previous.size &&
                               previous.size * 2 > b.size;
        previous = b;
        timestamp = stamp;
        return confirmed;
    }
};
}  // namespace arm_face::vision
