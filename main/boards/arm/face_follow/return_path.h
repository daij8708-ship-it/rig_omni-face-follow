#pragma once
#include "tracking.h"

namespace arm_face {
// Rebuild the path for this calibration with all entry IK and clearance
// checks. Walk its exact reverse, never a direct interpolation across joints.
struct Path {
    Target row[entrySteps + 1]{};
    bool build(const Profile& cal) {
        if (!row[0].neutral(cal)) return false;
        for (int k = 1; k <= entrySteps; k++)
            if (!makeTarget(row[k - 1], {}, row[k - 1].wire, row[k])) return false;
        return true;
    }
    bool back(const Target& held, const Target& next, const Feedback& f, bool& wait) const {
        wait = false;
        const int i = held.entry;
        if (i <= 0 || i > entrySteps || next.entry != i - 1 ||
            !held.sessionZero.same(row[i].sessionZero) || !next.sessionZero.same(held.sessionZero) ||
            !sameWire(held, row[i]) || !sameWire(next, row[i - 1]) || !continuous(next, held, next.wire))
            return false;
        for (int k = 0; k < 5; k++) {
            const auto& cal = held.sessionZero;
            if (validateAxis(held, k, cal.zero[k], held.wire[k], held.wire[k], f.fb[k])) return false;
            if (!near(next.wire[k], f.fb[k], followCounts[k]) ||
                (!next.entry && !near(next.wire[k], f.fb[k], startCounts[k])))
                wait = true;
        }
        return !wait;
    }
};
enum class Stage { Off, Closing, Center, Unwind, Verify };
struct Return {
    Stage stage = Stage::Off;
    int64_t requested = 0, deadline = 0, step = 0, elapsed = 0, duration = 0;
    Point origin{};
    bool active() const { return stage != Stage::Off; }
    const char* label() const {
        switch (stage) {
            case Stage::Closing:
                return "STOPPING_VISION";
            case Stage::Center:
                return "RETURN_CENTER";
            case Stage::Unwind:
                return "RETURN_POSE";
            case Stage::Verify:
                return "VERIFY_POSE";
            default:
                return "OFF";
        }
    }

    void begin(int64_t now) {
        *this = Return{};
        stage = Stage::Closing;
        requested = now;
        deadline = now + 4850000;
    }
    static int64_t centerTime(Point p) {
        const float y = fabsf(p.yaw), v = fabsf(p.pitch);
        // Quintic maxima of speed, acceleration and jerk on [0,1].
        const float t1 = 1.875f * fmaxf(y / speed[0], v / speed[1]);
        const float t2 = sqrtf(5.774f * fmaxf(y / acceleration[0], v / acceleration[1]));
        const float t3 = cbrtf(60.f * fmaxf(y / jerk[0], v / jerk[1]));
        return int64_t(ceilf(fmaxf(.48f, fmaxf(t1, fmaxf(t2, t3))) * 50.f)) * controlUs;
    }
    // 320 ms total. Ease in and out and leave one full IMU period
    // between distinct reverse waypoints. Backlog holds can only add time.
    static int64_t unwindUs(int entry) {
        constexpr int interval[10] = {45, 35, 30, 25, 25, 25, 25, 30, 35, 45};
        return entry >= 1 && entry <= 10 ? interval[entry - 1] * 1000LL : 45000;
    }
    enum Action { Hold, Move, Release, Fault };
    // Mutate the caller's private draft only. No solver or UART inside a lock.
    Action plan(int64_t now, bool closed, const Feedback& f, const Target& held, int64_t last,
                Path& path, Target& next) {
        next = held;
        if (!active() || now >= deadline || now < requested || f.fault) return Fault;
        if (!closed || !f.fresh(now, 0) || f.latest <= last || f.imu < last) return Hold;
        if (stage == Stage::Closing) {
            if (!path.build(held.sessionZero)) return Fault;
            step = now;
            origin = held.pos;
            duration = centerTime(origin);
            stage = held.ready() ? Stage::Center : held.entry ? Stage::Unwind : Stage::Verify;
            return Hold;
        }
        if (stage == Stage::Verify) {
            if (held.entry || !sameWire(held, path.row[0])) return Fault;
            if (now - step < 100000 || f.earliest <= step || f.imu <= step) return Hold;
            for (int k = 0; k < 5; k++)
                if (!near(f.fb[k], held.wire[k], startCounts[k])) return Hold;
            return Release;
        }
        if (stage == Stage::Center) {
            if (now - step < controlUs) return Hold;
            const auto advance = now - step > 30000 ? 30000 : now - step;
            const auto cursor = elapsed + advance > duration ? duration : elapsed + advance;
            const float u = float(cursor) / duration;
            const float w = cursor == duration ? 0.f : 1.f - u * u * u * (10.f + u * (-15.f + 6.f * u));
            bool wait = false;
            if (!makeTarget(held, {w * origin.yaw, w * origin.pitch}, f.fb, next, &wait)) {
                next = held;
                return wait ? Hold : Fault;
            }
            step = now;
            elapsed = cursor;
            if (cursor == duration) stage = Stage::Unwind;
            return sameWire(held, next) ? Hold : Move;
        }
        if (now - step < unwindUs(held.entry) || held.entry <= 0 || held.entry > entrySteps) return Hold;
        next = path.row[held.entry - 1];
        bool wait = false;
        if (!path.back(held, next, f, wait)) {
            next = held;
            return wait ? Hold : Fault;
        }
        step = now;
        if (!next.entry) stage = Stage::Verify;
        return Move;
    }
};
}  // namespace arm_face
