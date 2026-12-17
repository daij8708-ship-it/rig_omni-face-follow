#pragma once
#include "safety.h"
#include "vision.h"

namespace arm_face {
struct Frame {
    uint32_t id = 0;
    int64_t capture = 0;
    int x = 0, y = 0, size = 0;
    float quality = 0;
    bool confirmed = false;
    bool uncertain = false;
    bool visible() const {
        return id && capture > 0 && confirmed && x >= 8 && x <= 232 && y >= 8 && y <= 232 &&
               size >= 14 && size <= 140 && quality >= .70f && quality <= 1.f;
    }
    Point error() const {
        const float dx = (120 - x) * .52056705f / 120, dy = (120 - y) * .52056705f / 120;
        return {atanf(dx) / rad, atan2f(dy, sqrtf(1 + dx * dx)) / rad};
    }
    bool matches(const Frame& f) const {
        const int64_t dt = capture - f.capture;
        return id > f.id && dt >= 40000 && dt <= vision::gapUs && near(size, f.size, 8 + f.size / 10) &&
               near(x, f.x, 18) && near(y, f.y, 16) && fabsf(float(x - f.x)) * 1000000 <= dt * 150.f &&
               fabsf(float(y - f.y)) * 1000000 <= dt * 130.f;
    }
};

constexpr int64_t controlUs = 20000, horizonUs = 1500000;
constexpr float dtNominal = .020f;
constexpr float wn = 7.0f, decay = .32f;
constexpr float acceleration[2] = {85.f, 58.f}, jerk[2] = {1350.f, 920.f};
constexpr float speed[2] = {yawSpeed, pitchSpeed};
constexpr float bound[2] = {yawLimit, pitchLimit};

// Constant velocity model at the epoch of the exposure. Q is a continuous
// white acceleration density integrated over the actual inter-frame gap.
struct Filter {
    float angle = 0, velocity = 0, p00 = .16f, p01 = 0, p11 = 36.f;
    int64_t stamp = 0;
    void observe(float z, int64_t t, float measuredVariance = .16f) {
        if (!stamp || t - stamp > horizonUs) {
            angle = z;
            velocity = 0;
            p00 = measuredVariance;
            p01 = 0;
            p11 = 36.f;
            stamp = t;
            return;
        }
        if (t <= stamp) return;
        const float dt = float(t - stamp) * 1.e-6f, q = 16.f;
        const float a = p00 + dt * (2 * p01 + dt * p11) + q * dt * dt * dt / 3;
        const float b = p01 + dt * p11 + .5f * q * dt * dt, c = p11 + q * dt;
        const float s = a + measuredVariance, k0 = a / s, k1 = b / s;
        const float prior = angle + dt * velocity;
        const float innovation = z - prior;
        angle = prior + k0 * innovation;
        velocity = clip(velocity + k1 * innovation, 32.f);
        p00 = measuredVariance * k0;
        p01 = measuredVariance * k1;
        p11 = fmaxf(.00001f, c - k1 * b);
        stamp = t;
    }
    float initialVelocity() const {
        // Do not extrapolate velocity that is indistinguishable from
        // sub-count measurement noise. This leaves the KF update intact.
        return velocity - clip(velocity, .75f * sqrtf(p11));
    }
    float predict(int64_t now, int axis) const {
        const float age = fmaxf(0, float(now - stamp) * 1.e-6f);
        const float reliable = initialVelocity();
        const float lead = reliable * decay * (1.f - expf(-age / decay));
        return angle + clip(lead, axis ? 1.2f : 1.8f);
    }
};

// One ring per joint. The five servo replies do not share a timestamp.
// Interpolate each decoded angle to the exposure before doing FK. Owned
// only by the robot task in its PSRAM session, outside the spinlock.
struct History {
    struct Sample {
        int64_t at;
        float q;
    };
    struct Series {
        static constexpr int size = 40;
        Sample records[size]{};
        int count = 0, head = 0;
        void push(int64_t at, float q) {
            if (count && at - records[head].at < 35000) return;
            if (count) head = (head + 1) % size;
            records[head] = {at, q};
            if (count < size) ++count;
        }
        bool get(int64_t at, float& result) const {
            if (!count) return false;
            const auto* hi = &records[head];
            if (at >= hi->at) {
                result = hi->q;
                return at - hi->at <= 110000;
            }
            for (int n = 1; n < count; ++n) {
                const auto* lo = &records[(head + size - n) % size];
                if (at >= lo->at) {
                    if (hi->at - lo->at > pairUs) return false;
                    const float k = float(at - lo->at) / float(hi->at - lo->at);
                    result = lo->q + k * (hi->q - lo->q);
                    return true;
                }
                hi = lo;
            }
            result = hi->q;
            return hi->at - at <= 80000;
        }
    } axis[5]{};

    void reset() {
        for (auto& a : axis) a.head = a.count = 0;
    }
    void push(const Feedback& f, const Profile& cal) {
        for (int k = 0; k < 5; k++)
            axis[k].push(f.sample[k] ? f.sample[k] : f.latest, decode(k, f.fb[k], cal));
    }
    bool get(int64_t at, Point& result) const {
        float q[5]{};
        for (int k = 0; k < 5; k++)
            if (!axis[k].get(at, q[k])) return false;
        auto ray = gaze(q);
        result = {ray.yaw / rad, (ray.pitch - homePitch) / rad};
        return std::isfinite(result.yaw) && std::isfinite(result.pitch);
    }
};

struct Governor {
    float pos = 0, vel = 0, acc = 0;
    void rest(float x) {
        pos = x;
        vel = 0;
        acc = 0;
    }
    void step(float ref, float dt, int axis) {
        const float vmax = speed[axis], amax = acceleration[axis], j = jerk[axis];
        ref = clip(ref, bound[axis]);
        const float want = clip(wn * wn * (ref - pos) - 2.f * wn * vel, amax);
        const float da = j * dt;
        // Reserve velocity headroom for the time needed to slew acceleration
        // back to zero. Clipping velocity alone causes a discontinuous jerk.
        const auto room = [&](float v) { return sqrtf(da * da + 2 * j * fmaxf(0.f, vmax - v)) - da; };
        const float planned = fmaxf(-room(-vel), fminf(room(vel), want));
        acc += clip(planned - acc, da);
        const float v1 = clip(vel + acc * dt, vmax);
        pos += .5f * (vel + v1) * dt;
        vel = v1;
        if (fabsf(pos) > bound[axis]) rest(clip(pos, bound[axis]));
    }
};

struct Tracker {
    Filter filter[2]{};
    Governor axis[2]{};
    Point bias{}, reference{}, lastSight{};
    int64_t lastCalc = 0, lastBias = 0, arrived = 0;
    uint32_t corrections = 0, cycles = 0;
    bool acquired = false, biasReady = false;
    void freeze(Point position) {
        axis[0].rest(position.yaw);
        axis[1].rest(position.pitch);
        acquired = false;
        arrived = lastCalc = 0;
    }
    void learnBias(Point pose, Point actual, int64_t stamp, int64_t lastWire) {
        if (stamp <= lastBias || (biasReady && (stamp - lastWire < 300000 || fabsf(axis[0].vel) > 1.f ||
                                                fabsf(axis[1].vel) > 1.f)))
            return;
        const float k = biasReady ? .13f : 1.f;
        bias.yaw += k * (clip(actual.yaw - pose.yaw, 6.f) - bias.yaw);
        bias.pitch += k * (clip(actual.pitch - pose.pitch, 12.f) - bias.pitch);
        lastBias = stamp;
        biasReady = true;
    }
    bool matches(const Frame& f, Frame prev, Point sight) const {
        if (f.matches(prev)) return true;
        if (!acquired) return false;
        // A moving camera can sweep more than the raw pixel gate at low FPS.
        // Test the residual displacement after the measured gaze shift.
        const float scale = rad * 120.f / .52056705f;
        prev.x += int(lroundf((sight.yaw - lastSight.yaw) * scale));
        prev.y += int(lroundf((sight.pitch - lastSight.pitch) * scale));
        return f.matches(prev);
    }
    void observe(Point sight, Point error, int64_t t, int64_t now, float confidence, int width,
                 Point pose) {
        if (!acquired) {
            // A different face after loss must never inherit the last velocity.
            filter[0] = Filter{};
            filter[1] = Filter{};
            axis[0].rest(pose.yaw);
            axis[1].rest(pose.pitch);
            reference = pose;
        }
        // Pixel noise and discretization are independent of the estimate.
        const float sigma = .32f + .55f * (1.f - confidence) + (width < 26 ? .14f : 0.f);
        filter[0].observe(sight.yaw + error.yaw, t, sigma * sigma);
        filter[1].observe(sight.pitch + error.pitch, t, sigma * sigma);
        lastSight = sight;
        acquired = true;
        arrived = now;
        ++corrections;
    }
    Point advance(int64_t now, float dt) {
        ++cycles;
        const float y = clip(filter[0].predict(now, 0) - bias.yaw, bound[0]);
        const float p = clip(filter[1].predict(now, 1) - bias.pitch, bound[1]);
        // Project the previous reference onto a small uncertainty interval.
        // Approach a stationary target from the near side. This avoids
        // chasing a last half count back and forth after quantization.
        reference.yaw = y - clip(y - reference.yaw, .55f);
        reference.pitch = p - clip(p - reference.pitch, .78f);
        axis[0].step(reference.yaw, dt, 0);
        axis[1].step(reference.pitch, dt, 1);
        return {axis[0].pos, axis[1].pos};
    }
};
// Only a real lock starts the loss clock. Missing camera data does not
// establish an empty scene and cannot authorize a search or automatic return.
struct Loss {
    enum Phase { Waiting, Locked, Damping, Scanning, Home };
    static constexpr int64_t holdUs = 2000000, homeUs = 5000000;
    int64_t sight = 0;
    Point center{};
    Phase phase = Waiting;
    static bool recent(const Frame& f, int64_t now) {
        return f.id && f.capture > 0 && now >= f.capture && now - f.capture <= vision::frameUs;
    }
    Phase observe(const Frame& f, int64_t now, Point pos, bool ready, bool empty) {
        const bool healthy = recent(f, now);
        if (healthy && f.visible()) {
            sight = f.capture;
            return phase = Locked;
        }
        if (!sight) return phase = Waiting;
        if (phase == Locked) center = pos;
        if (!healthy || now < sight) return phase = Damping;
        const int64_t dt = now - sight;
        if (dt >= homeUs) return phase = Home;
        return phase = dt >= holdUs && ready && empty ? Scanning : Damping;
    }
    bool permits(const Frame& f, int64_t now, bool empty) const {
        return phase == Scanning && empty && !f.confirmed && !f.size && recent(f, now) && sight > 0 &&
               now >= sight + holdUs && now < sight + homeUs;
    }
    static float ease(float x) {
        x = fminf(1.f, fmaxf(0.f, x));
        return x * x * x * (10.f + x * (6.f * x - 15.f));
    }
    Point reference(int64_t now) const {
        // Three continuous quintic sections. Approach +/-9 degrees inside
        // the remaining room, with zero endpoint slope and acceleration.
        const float t = float(now - sight - holdUs) * 1.e-6f;
        const float d = t < .8f    ? ease(t / .8f)
                        : t < 2.2f ? 1.f - 2.f * ease((t - .8f) / 1.4f)
                                   : ease((t - 2.2f) / .8f) - 1.f;
        return {clip(center.yaw + 9.f * d, bound[0]), clip(center.pitch, bound[1])};
    }
};
inline bool sameWire(const Target& a, const Target& b) {
    for (int k = 0; k < 5; ++k)
        if (a.wire[k] != b.wire[k]) return false;
    return true;
}
inline Point measuredSight(const Feedback& g, const Profile& cal) {
    const auto r = from_encoders(g.fb, cal);
    return {r.yaw / rad, (r.pitch - homePitch) / rad};
}
inline int64_t middle(const Feedback& g) {
    return g.earliest + (g.latest - g.earliest) / 2;
}
struct Speeds {
    int16_t value[5] = {35, 35, 35, 35, 35};
    int64_t changed[5]{}, coasting = 0;
    void damp(int64_t now) {
        // With an explicit no-face indication the previous
        // waypoint is the furthest authorized target. Ease only the remaining
        // in-flight travel. Speed register 0 would mean unrestricted speed.
        if (!coasting) {
            coasting = now;
            return;
        }
        if (now - coasting < controlUs) return;
        const float k = expf(-float(now - coasting) / 105000.f);
        for (auto& v : value) v = int16_t(fmaxf(12.f, v * k));
        coasting = now;
    }
    void plan(const Target& prev, const Target& next, int64_t now, int64_t nominal) {
        coasting = 0;
        for (int k = 0; k < 5; ++k) {
            const int delta = abs(next.wire[k] - prev.wire[k]);
            if (!delta) continue;
            // time=0 selects speed mode. Never send zero (unrestricted speed).
            // Use the interval between quantized changes of THIS joint.
            int64_t dt = changed[k] ? now - changed[k] : nominal;
            if (dt < nominal) dt = nominal;
            if (dt > 120000) dt = 120000;
            int raw = int((1000000LL * delta + dt - 1) / dt);
            value[k] = int16_t(raw < 12 ? 12 : raw > 350 ? 350 : raw);
            changed[k] = now;
        }
    }
};
inline bool payload(const int16_t* pos, const int16_t* speeds, uint8_t (&out)[30]) {
    if (!pos || !speeds) return false;
    for (int k = 0; k < 5; ++k) {
        if (pos[k] < 1 || pos[k] > 1023 || speeds[k] < 1 || speeds[k] > 350) return false;
        auto* d = out + 6 * k;
        d[0] = uint8_t(pos[k] >> 8);
        d[1] = uint8_t(pos[k]);
        d[2] = d[3] = 0;
        d[4] = uint8_t(speeds[k] >> 8);
        d[5] = uint8_t(speeds[k]);
    }
    return true;
}
}  // namespace arm_face
