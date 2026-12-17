#pragma once
#include "geometry.h"

namespace arm_face {
// The conversion belongs to the sensor. The reference belongs to one
// trial, and is never derived from a stored pose or adapted during movement.
struct Gravity {
    static constexpr int bias[3] = {-623, -1094, -1091};
    static constexpr int size = 28;
    static constexpr int64_t minSpanUs = 450000;
    static constexpr float scale = 9.8f / 16384.f;
    static void calibrated(const int16_t raw[3], float a[3]) {
        for (int k = 0; k < 3; k++)
            a[k] = float(int(raw[k]) - bias[k]) * (k == 2 ? 9.8f : -9.8f) / 16384.f;
    }
    static float squared(const float v[3]) { return v[0] * v[0] + v[1] * v[1] + v[2] * v[2]; }
    static bool magnitude(const float a[3]) {
        const float g2 = squared(a);
        return g2 >= 8.5f * 8.5f && g2 <= 11.2f * 11.2f;
    }
    static bool upright(const float a[3]) {
        // 30 degrees from sensor -Z. Do not use abs(z): inverted is unsafe.
        return magnitude(a) && a[2] < 0.f && 4.f * a[2] * a[2] >= 3.f * squared(a);
    }
    static bool vector(const int16_t raw[3], float a[3]) {
        calibrated(raw, a);
        return upright(a);
    }
    // Small immutable snapshot copied with the same cache revision as the IMU.
    // Never copy the sample ring onto the control task's stack.
    struct Window {
        int64_t first = 0, stamp = 0;
        int run = 0;
        float mean[3]{}, peak = 0, rms = 0;
        bool stable() const {
            return run == size && first > 0 && stamp - first >= minSpanUs && peak <= .55f &&
                   rms <= .28f && upright(mean);
        }
        bool ready(int64_t now) const { return now >= stamp && now - stamp <= 60000 && stable(); }
    } quiet{};
    void clear() {
        quiet = {};
        next = 0;
        for (auto& s : sum) s = 0;
    }
    void sample(bool eligible, int64_t us, const int16_t raw[3], const int16_t gyro[3]) {
        int64_t energy = 0;
        for (int i = 0; i < 3; ++i) energy += int64_t(gyro[i]) * gyro[i];
        float a[3]{};
        if (!eligible || us <= 0 || us <= quiet.stamp || energy >= 225LL * 32 * 32 || !vector(raw, a)) {
            clear();
            return;
        }
        if (quiet.stamp && us - quiet.stamp > 60000) clear();
        if (quiet.run == size) {
            for (int k = 0; k < 3; ++k) sum[k] -= history[next][k];
        } else
            ++quiet.run;
        for (int k = 0; k < 3; ++k) {
            history[next][k] = raw[k];
            sum[k] += raw[k];
        }
        times[next] = us;
        next = (next + 1) % size;
        quiet.stamp = us;
        quiet.first = times[quiet.run == size ? next : 0];
        if (quiet.run < size) return;
        // Compute the vector scatter about the SAME window mean. Integer
        // differences cancel the fixed bias. The sum fits in signed 64 bits
        // even for full-scale three-axis samples. No heap, no stale peaks.
        int64_t peak2 = 0, total2 = 0;
        for (int k = 0; k < 3; ++k)
            quiet.mean[k] = (float(sum[k]) / size - bias[k]) * (k == 2 ? scale : -scale);
        for (const auto& row : history) {
            int64_t d2 = 0;
            for (int k = 0; k < 3; ++k) {
                const int64_t d = int(row[k]) * size - sum[k];
                d2 += d * d;
            }
            total2 += d2;
            if (d2 > peak2) peak2 = d2;
        }
        quiet.peak = sqrtf(float(peak2)) * (scale / size);
        quiet.rms = sqrtf(float(total2) / size) * (scale / size);
    }

private:
    int16_t history[size][3]{};
    int64_t times[size]{};
    int sum[3]{}, next = 0;
};
// Separate from the original callback. Use paired wire targets during idle IK.
// Neither the mask nor a missing/disabled callback can grant motion.
struct PairedStall {
    struct Axis {
        int64_t request = 0;
        uint32_t revision = 0;
        int wire = 0, hits = 0;
    } axis[5]{};
    uint32_t mask = 0;
    template <int MaxPosition, int MaxLoad, int Samples>
    void sample(int k, bool paired, int64_t request, uint32_t revision, int wire, int fb, int raw_load) {
        if (k < 0 || k >= 5) return;
        auto& a = axis[k];
        if (!paired || request <= 0 || request <= a.request || wire < 1 || wire > 1023 || fb < 0 ||
            fb > 1023) {
            a.hits = 0;
            return;
        }
        if (request - a.request > pairUs || revision != a.revision || a.wire != wire) a.hits = 0;
        a.request = request;
        a.revision = revision;
        a.wire = wire;
        if ((wire - fb > MaxPosition || fb - wire > MaxPosition) &&
            (raw_load > MaxLoad || raw_load < -MaxLoad)) {
            if (a.hits < Samples) ++a.hits;
            if (a.hits >= Samples) mask |= uint32_t(1) << k;
        } else
            a.hits = 0;
    }
    bool ready(int64_t now) const {
        if (mask) return false;
        for (const auto& a : axis)
            if (a.hits || !a.request || now < a.request || now - a.request > pairUs) return false;
        return true;
    }
};
struct JointError {
    int axis = 0, wire = 0, fb = 0;
    int64_t ageUs = 0;
    int counts() const { return fb - wire; }
};
// Updated by the IMU / servo receive task even when the camera is blocked.
// Only the actuator owner may grant a step. A confirmed fault cannot be
// overwritten by a later normal reading between two control ticks.
struct Monitor {
    Profile sessionZero{};
    bool active = false;
    int64_t changed = 0, stamp = 0;
    int entry = 0, impacts = 0, spins = 0, wristFloor = 0;
    JointError error{};
    float reference[3]{}, norm = 0, gyro = 0, observed = 0;
    const char* fault = nullptr;
    void stop(const char* why) {
        if (!fault) fault = why;
    }

    void begin(const Profile& cal, const Gravity::Window& window, int64_t now) {
        *this = {};
        sessionZero = cal;
        if (!cal.valid()) {
            stop("ZERO_PROFILE_MISMATCH");
            return;
        }
        if (!window.ready(now)) {
            stop("PREFLIGHT_LOST");
            return;
        }
        const float n = sqrtf(Gravity::squared(window.mean));
        for (int k = 0; k < 3; ++k) reference[k] = window.mean[k] / n;
        stamp = window.stamp;
        active = true;
    }
    void sent(const Target& t, int64_t when) {
        entry = t.entry;
        if (entry == 1) wristFloor = t.origin[4];
        changed = when;
    }
    void feedback(int k, int fb, int64_t us) {
        if (!active || fault) return;
        // J5 may still be at the already admitted factory edge on first
        // retraction. Never accept outward drift or a return to that edge.
        const bool starting = !entry || (entry == 1 && changed && us >= changed &&
                                         us - changed <= transitUs && fb >= wristFloor);
        if (!jointRange(k, fb, sessionZero) && !(starting && factoryEdge(k, fb, sessionZero)))
            stop("JOINT_LIMIT");
        if (entry == 1 && k == 4 && fb > wristFloor) wristFloor = fb;
    }
    // Latch even a single current-revision fault between control ticks.
    // A later good reply cannot replace the faulting axis with a session peak.
    void paired(int k, int wire, int fb, int64_t us, bool stall) {
        if (!active || fault || k < 0 || k >= 5 || us < changed) return;
        const bool bad = !near(fb, wire, entry ? followCounts[k] : startCounts[k]);
        if (stall || bad || !error.axis || abs(fb - wire) > abs(error.counts()))
            error = {k + 1, wire, fb, changed ? us - changed : 0};
        if (stall)
            stop("SERVO_STALL");
        else if (bad)
            stop("JOINT_ERROR");
    }
    void sample(int64_t us, const int16_t raw[3], const float dps[3]) {
        if (!active || fault) return;
        if (us <= stamp || us <= 0 || (stamp && us - stamp > 60000)) {
            stop("IMU_TIMING");
            return;
        }
        stamp = us;
        float a[3];
        Gravity::calibrated(raw, a);
        float aa = 0, ww = 0;
        for (int k = 0; k < 3; ++k) {
            aa += a[k] * a[k];
            ww += dps[k] * dps[k];
        }
        norm = sqrtf(aa);
        gyro = sqrtf(ww);
        if (!std::isfinite(norm) || !std::isfinite(gyro)) {
            stop("IMU_INVALID");
            return;
        }
        // The sensor moves with the head. Its apparent gravity angle contains
        // motion acceleration and is a diagnostic, never a base tilt switch.
        float dot = 0;
        for (int k = 0; k < 3; ++k) dot += a[k] * reference[k];
        observed = norm > 1.e-5f ? acosf(clip(dot / norm, 1.f)) / rad : 0.f;
        // Count distinct physical samples, not passes through the robot loop.
        // A command change cannot erase an in-progress hazardous sequence.
        impacts = (norm < 3.f || norm > 20.f) ? impacts + 1 : 0;
        spins = gyro >= 250.f ? spins + 1 : 0;
        if (impacts >= 3) stop("IMU_IMPACT");
        if (spins >= 3) stop("IMU_SPIN");
    }
};
struct Feedback {
    int fb[5]{};
    int64_t sample[5]{};
    int64_t imu = 0, earliest = 0, latest = 0;
    bool paired = false;
    const char* fault = nullptr;
    bool pairedAt(int64_t now, int64_t after) const {
        return paired && !fault && earliest > after && earliest <= latest && latest <= now &&
               now - earliest <= pairUs;
    }
    bool fresh(int64_t now, int64_t after) const {
        return pairedAt(now, after) && imu > after && imu <= now && now - imu <= 60000;
    }
};
// Pair validity, write revisions, stalls and clock integrity are checked by the
// telemetry adapter. These checks are shared with the host simulation.
inline const char* validateAxis(const Target& expected, int k, int zero, int raw, int wire, int fb) {
    const auto& cal = expected.sessionZero;
    if (k < 0 || k >= 5 || !cal.valid() || zero != cal.zero[k]) return "ZERO_PROFILE_MISMATCH";
    if (raw != wire || wire != expected.wire[k]) return "WIRE_MISMATCH";
    const bool start = expected.entry == 0;
    if ((!jointRange(k, fb, cal) && !(start && factoryEdge(k, fb, cal))) ||
        (!jointRange(k, wire, cal) && !(start && factoryEdge(k, wire, cal))))
        return "JOINT_LIMIT";
    if (start && wire != cal.neutral(k)) return "START_JOINT";
    if (!near(fb, wire, start ? startCounts[k] : followCounts[k])) return "JOINT_ERROR";
    return nullptr;
}
}  // namespace arm_face
