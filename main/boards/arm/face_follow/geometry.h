#pragma once
#include "../ik.h"
#include <cmath>
#include <cstdlib>
#include <cstdint>

namespace arm_face {
// Mechanical limits are relative to each calibrated axis. No device-specific
// encoder reading belongs in this header. J4/J5 run in the opposite direction.
constexpr float tick = 300.f / 1024.f * 3.14159265358979323846f / 180.f;
constexpr float lo[5] = {-1.2f, -1.36f, -2.25f, -.85f, -1.05f};
constexpr float hi[5] = {1.2f, 1.25f, .44f, .85f, 1.27f};
constexpr int tolerance[5] = {10, 9, 11, 10, 9};
constexpr int delta[5] = {-1, -159, -349, 0, -249};
constexpr int outward(float x) {
    return int(x) + (x > int(x));
}
// Enclose the entire soft joint box, not just a finite sample of the 2D
// workspace. Reserve full feedback tolerance after rounding outwards.
constexpr int minZero(int k) {
    const int n = 1 + outward((k < 3 ? -lo[k] : hi[k]) / tick) + tolerance[k];
    return n > 100 ? n : 100;
}
constexpr int maxZero(int k) {
    const int n = 1023 - outward((k < 3 ? hi[k] : -lo[k]) / tick) - tolerance[k];
    return n < 900 ? n : 900;
}
constexpr bool axisSafe(int k, int z) {
    return k >= 0 && k < 5 && z >= minZero(k) && z <= maxZero(k) && z + delta[k] - tolerance[k] >= 1 &&
           z + delta[k] + tolerance[k] <= 1023;
}
// Immutable value snapshot. Epoch zero means no verified Flash publication.
// Publishing even the same five values invalidates the previous session.
struct Profile {
    int zero[5]{};
    uint32_t epoch = 0;
    constexpr unsigned mask() const {
        if (!epoch) return 31;
        unsigned bits = 0;
        for (int k = 0; k < 5; ++k)
            if (!axisSafe(k, zero[k])) bits |= 1u << k;
        return bits;
    }
    constexpr bool valid() const { return mask() == 0; }
    constexpr bool same(const Profile& p) const {
        if (epoch != p.epoch) return false;
        for (int k = 0; k < 5; ++k)
            if (zero[k] != p.zero[k]) return false;
        return true;
    }
    constexpr int neutral(int k) const { return zero[k] + delta[k]; }
    int encoder(int k, float degrees) const {
        // Match SetMotorAngle's double arithmetic before truncation.
        return int(zero[k] + degrees / 300.0 * 1024);
    }
};
inline bool decodeFlash(const uint32_t* words, int* zero) {
    if (!words || !zero) return false;
    for (int k = 0; k < 5; ++k)
        if (words[k] > 900 || !axisSafe(k, int(words[k]))) return false;
    for (int k = 0; k < 5; ++k) zero[k] = int(words[k]);
    return true;
}
constexpr float pi = 3.14159265358979323846f, rad = pi / 180.f;
inline bool near(int v, int ref, int tol) {
    return v >= ref - tol && v <= ref + tol;
}
inline float clip(float v, float d) {
    return v > d ? d : (v < -d ? -d : v);
}
struct Ray {
    float yaw, pitch;
};
inline Ray gaze(const float* q) {
    const float d = q[3], e = q[4], h = q[1] - q[2];
    const float x = cosf(d) * cosf(e), y = -sinf(d) * cosf(e), z = sinf(e);
    const float u = cosf(h) * x + sinf(h) * z;
    return {q[0] + atan2f(y, u), atan2f(-sinf(h) * x + cosf(h) * z, sqrtf(u * u + y * y))};
}
inline Ray from_encoders(const int* c, const Profile& cal) {
    if (!c || !cal.valid()) return {NAN, NAN};
    float q[5];
    for (int k = 0; k < 5; k++) {
        if (c[k] < 1 || c[k] > 1023) return {NAN, NAN};
        q[k] = (c[k] - cal.zero[k]) * (k < 3 ? 1.f : -1.f) * (300.f / 1024.f * pi / 180.f);
    }
    return gaze(q);
}
constexpr float reserve = .025f;
inline float margin(int k, float x) {
    return fminf(x - lo[k], hi[k] - x);
}
inline float decode(int k, int c, const Profile& cal) {
    return (c - cal.zero[k]) * (k < 3 ? tick : -tick);
}
inline bool pose(Ray goal, float* q) {
    // Smooth positive part with u(0)=0: retain the exact entry ray. At high
    // pitch extend the elbow, instead of pushing J5 against its cable stop.
    // At low pitch the shoulder moves back to keep the camera off the base.
    const float dp = goal.pitch - .30f;
    const float up = .5f * (dp + sqrtf(dp * dp + .0016f) - .04f);
    const float b = -.687f + .20f * dp + .91f * up;
    const float h = .85f + .13f * dp - 1.12f * up;
    const float d = -.135f * goal.yaw;
    const float A = cosf(h), B = sinf(h) * cosf(d);
    const float e = atan2f(B, A) + asinf(sinf(goal.pitch) / hypotf(A, B));
    const float u = A * cosf(d) * cosf(e) + sinf(h) * sinf(e);
    q[0] = goal.yaw - atan2f(-sinf(d) * cosf(e), u);
    q[1] = b;
    q[2] = b - h;
    q[3] = d;
    q[4] = e;
    for (int k = 0; k < 5; k++)
        if (!(margin(k, q[k]) >= reserve)) return false;
    return true;
}
constexpr float yawLimit = 35.f, pitchLimit = 28.f;
constexpr float yawSpeed = 25.f, pitchSpeed = 16.f;
constexpr float yawStep = 2.0f, pitchStep = 1.4f;
constexpr int deltaCounts[5] = {8, 5, 6, 4, 6};
// Feedback bands only. Never use these to widen command steps, geometry,
// Flash calibration bounds, UART pairing ages or the paired stall monitor.
constexpr int startCounts[5] = {8, 14, 18, 14, 14};
constexpr int followCounts[5] = {20, 28, 32, 24, 28};
constexpr int64_t transitUs = 450000;
constexpr int entrySteps = 10;
constexpr float homePitch = .30f;  // IK RPY pitch is -0.30, gaze pitch is positive.

constexpr int64_t minStepUs = 80000, activationUs = 35000, feedbackTimeoutUs = 3000000;
constexpr int64_t pairUs = 220000;
struct Point {
    float yaw = 0, pitch = 0;
};
inline bool inside(Point p) {
    return fabsf(p.yaw) <= yawLimit && fabsf(p.pitch) <= pitchLimit;
}
inline bool servoRange(int k, int c, const Profile& cal) {
    if (k < 0 || k >= 5 || c < 1 || c > 1023 || !cal.epoch || !axisSafe(k, cal.zero[k])) return false;
    // ik.cc LIM in gaze coordinates, including the signs of J3 and J4.
    constexpr float lo[5] = {-2.62f, -1.57f, -2.50f, -1.50f, -1.20f};
    constexpr float hi[5] = {2.62f, 1.57f, .50f, 1.50f, 1.30f};
    const float v = decode(k, c, cal);
    return v >= lo[k] && v <= hi[k];
}
inline bool jointRange(int k, int c, const Profile& cal) {
    return servoRange(k, c, cal) && margin(k, decode(k, c, cal)) >= 0;
}
inline bool factoryEdge(int k, int c, const Profile& cal) {
    // Factory neutral J5 sits at 1.273 rad. Allow the measured starting edge.
    // The sole return destination here is the exact calibrated neutral, via Path::back.
    return k == 4 && servoRange(k, c, cal) && c >= cal.neutral(4) - 1 && c <= cal.neutral(4);
}
struct Target {
    Profile sessionZero{};
    Point pos{};
    int entry = 0;
    int wire[5]{}, origin[5]{};
    float tilt = 0, pe = 0, oe = 0;
    bool ready() const { return entry == entrySteps; }
    bool neutral(const Profile& cal) {
        *this = {};
        if (!cal.valid()) return false;
        sessionZero = cal;
        for (int i = 0; i < 5; ++i) {
            wire[i] = cal.neutral(i);
            if (!jointRange(i, wire[i], cal) && !factoryEdge(i, wire[i], cal)) return false;
        }
        return true;
    }
};
inline float motionCost(const Target& a, const Target& b) {
    float cost = fabsf(b.pos.yaw - a.pos.yaw) + fabsf(b.pos.pitch - a.pos.pitch);
    // Entry is not free. Count the largest physical joint displacement, too.
    for (int k = 0; k < 5; ++k) cost = fmaxf(cost, fabsf(float(b.wire[k] - a.wire[k])) * 300.f / 1024.f);
    return cost;
}
inline bool continuous(const Target& a, const Target& b, const int fb[5], bool* wait = nullptr) {
    if (wait) *wait = false;
    bool backlog = false;
    const auto& cal = a.sessionZero;
    if (!cal.valid() || !cal.same(b.sessionZero) || !fb || !inside(a.pos) || !inside(b.pos) ||
        a.entry < 0 || a.entry > entrySteps || b.entry != (a.ready() ? entrySteps : a.entry + 1) ||
        !(fabsf(a.pos.yaw - b.pos.yaw) <= yawStep + .0001f &&
          fabsf(a.pos.pitch - b.pos.pitch) <= pitchStep + .0001f))
        return false;
    if (!a.ready() && (b.pos.yaw != 0 || b.pos.pitch != 0)) return false;
    for (int k = 0; k < 5; ++k) {
        const bool initial = a.entry == 0;
        if ((initial && a.wire[k] != cal.neutral(k)) ||
            (!jointRange(k, a.wire[k], cal) && !(initial && factoryEdge(k, a.wire[k], cal))) ||
            (!jointRange(k, fb[k], cal) && !(initial && factoryEdge(k, fb[k], cal))) ||
            !near(fb[k], a.wire[k], initial ? startCounts[k] : followCounts[k]) ||
            !jointRange(k, b.wire[k], cal) || !near(b.wire[k], a.wire[k], deltaCounts[k]))
            return false;
        // Never stack a new step that would put a still-valid measured axis
        // outside the following band. A smaller or returning step remains legal.
        if (!near(b.wire[k], fb[k], followCounts[k])) backlog = true;
        // The first two measured, inward-only transfers create wrist headroom.
        const bool entering = k == 4 && b.entry <= 2;
        if (entering && b.wire[k] <= a.wire[k]) return false;
        const float required = reserve + (entering ? 0.f : tolerance[k] * tick);
        if (!(margin(k, decode(k, b.wire[k], cal)) >= required)) return false;
    }
    if (wait) *wait = backlog;
    return !backlog;
}
inline bool envelope(const float p[3], const float r[9]) {
    // Bound the entire planned path, including the inward transfer and the
    // quantized endpoint. FK does not prove clearance to external objects.
    return p[0] >= .015f && p[0] <= .055f && fabsf(p[1]) <= .032f && p[2] >= .190f && p[2] <= .270f &&
           fabsf(atan2f(r[7], r[8])) <= 6.f * rad;
}
inline void toSolver(const float gaze[5], float q[5]) {
    for (int i = 0; i < 5; ++i) q[i] = (i == 2 || i == 3) ? -gaze[i] : gaze[i];
}
inline bool makeTarget(const Target& previous, Point requested, const int fb[5], Target& next,
                       bool* wait = nullptr) {
    if (wait) *wait = false;
    const auto& cal = previous.sessionZero;
    if (!cal.valid() || !inside(requested) || !fb || previous.entry < 0 || previous.entry > entrySteps)
        return false;
    next = {};
    next.sessionZero = cal;
    next.entry = previous.ready() ? entrySteps : previous.entry + 1;
    next.pos = previous.ready() ? requested : Point{};
    const Ray goal{next.pos.yaw * rad, homePitch + next.pos.pitch * rad};
    float g[5]{};
    if (!pose(goal, g)) return false;
    if (next.entry < entrySteps) {
        // Move J3 and J5 together to preserve the optical axis. Only then
        // interpolate the shoulder into the tracking pose, with fresh feedback
        // required for each of the ten increments. Use half-count bin centers.
        const float b = decode(1, cal.neutral(1), cal) + .5f * tick;
        const int retract = next.entry == 1 ? 6 : (next.entry == 2 ? 11 : 16);
        const float e = decode(4, cal.neutral(4) + retract, cal) - .5f * tick;
        const float t = next.entry <= 3 ? 0.f : float(next.entry - 3) / (entrySteps - 3);
        g[1] = b + t * (g[1] - b);
        g[4] = e + t * (g[4] - e);
        g[2] = g[1] - g[4] + homePitch;
    }
    float q[5], p[3], r[9], out[5];
    RigArmIK ik{};
    rig_arm_ik_init(&ik, .05f);
    toSolver(g, q);
    for (int k = 0; k < 5; ++k) {
        if (!(margin(k, g[k]) >= reserve)) return false;
        ik.q_prev[k] = q[k];
    }
    ik.has_prev = true;
    rig_arm_fk(q, p, r);
    if (!envelope(p, r) ||
        !rig_arm_ik_solve(&ik, p[0], p[1], p[2], atan2f(r[7], r[8]), atan2f(-r[6], hypotf(r[7], r[8])),
                          atan2f(r[3], r[0]), .65f, out, &next.pe, &next.oe) ||
        !(next.pe >= 0 && next.pe < .003f && next.oe >= 0 && next.oe < .01f))
        return false;
    // rig_arm_ik_solve returns installation-signed degrees. Keep the actual SetMotorAngle truncation
    // rule.
    float quantized[5];
    for (int k = 0; k < 5; ++k) {
        if (!(out[k] >= -150 && out[k] <= 150)) return false;
        next.origin[k] = fb[k];
        next.wire[k] = cal.encoder(k, out[k]);
        quantized[k] = decode(k, next.wire[k], cal);
        if (!(fabsf(quantized[k] - g[k]) < .007f)) return false;
    }
    if (!continuous(previous, next, fb, wait)) return false;
    const auto actual = from_encoders(next.wire, cal);
    if (!(fabsf(actual.yaw - goal.yaw) < .012f && fabsf(actual.pitch - goal.pitch) < .018f))
        return false;
    if (!(fabsf(sinf(quantized[2])) >= .50f)) return false;  // Elbow singularity guard.
    toSolver(quantized, q);
    float pq[3], rq[9];
    rig_arm_fk(q, pq, rq);
    float error = 0;
    for (int i = 0; i < 3; ++i) error += (pq[i] - p[i]) * (pq[i] - p[i]);
    if (!envelope(pq, rq) || !(error < .003f * .003f)) return false;
    // Gravitational direction in tool coordinates is the third row of R.
    const float dot = rq[6] * sinf(homePitch) + rq[8] * cosf(homePitch);
    next.tilt = acosf(clip(dot, 1.f)) / rad;
    return next.tilt >= 0 && next.tilt <= pitchLimit + 2.f;
}
}  // namespace arm_face
