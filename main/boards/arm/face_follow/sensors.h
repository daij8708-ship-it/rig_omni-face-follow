#pragma once
#include "safety.h"

namespace arm_face {

// Shared only via the board adapter's short critical sections. Each SCS009
// reply belongs to one particular read, not to whichever write arrived last.
struct Sensors {
    struct Axis {
        int64_t request = 0, reply = 0;
        uint32_t revision = 0;
        int commanded = 0, count = 0;
        bool pending = false;
    } axis[5]{};
    Gravity gravity{};
    Monitor monitor{};
    PairedStall stall{};
    Profile calibration{};
    int wire[5]{};
    uint32_t revisions[5]{};
    int64_t lastImu = 0;
    bool imuOk = false;
    const char* error = nullptr;

    void latch(const char* reason) {
        if (!error) error = reason;
    }
    bool begin(const Profile& cal, const int idle[5]) {
        *this = Sensors{};
        if (!cal.valid()) {
            latch("ZERO_PROFILE_MISMATCH");
            return false;
        }
        calibration = cal;
        for (int k = 0; k < 5; ++k) {
            if (idle[k] != cal.neutral(k)) {
                latch("START_JOINT");
                return false;
            }
            wire[k] = idle[k];
            revisions[k] = 1;
        }
        return true;
    }
    void sent(const Target& target, int64_t now) {
        for (int k = 0; k < 5; ++k) {
            if (wire[k] != target.wire[k]) ++revisions[k];
            wire[k] = target.wire[k];
        }
        monitor.sent(target, now);
    }
    void request(int k, int64_t now) {
        if (k < 0 || k >= 5) return;
        auto& a = axis[k];
        a.request = now;
        a.commanded = wire[k];
        a.revision = revisions[k];
        a.pending = true;
    }
    template <int MaxPosition, int MaxLoad, int Samples>
    void reply(int k, int count, int load, int64_t now) {
        if (k < 0 || k >= 5 || error) return;
        auto& a = axis[k];
        monitor.feedback(k, count, now);
        if (monitor.fault) {
            latch(monitor.fault);
            return;
        }
        if (!a.pending || now < a.request || now - a.request > 35000) {
            a.pending = false;
            a.reply = 0;
            return;
        }
        a.pending = false;
        a.reply = now;
        a.count = count;
        stall.sample<MaxPosition, MaxLoad, Samples>(k, true, a.request, a.revision, a.commanded, count,
                                                    load);
        if (stall.axis[k].hits || stall.mask) latch("SERVO_STALL");
        if (!near(count, a.commanded, followCounts[k])) latch("JOINT_ERROR");
        monitor.paired(k, wire[k], count, now, stall.mask != 0);
        if (monitor.fault) latch(monitor.fault);
    }
    void sample(int64_t us, const int16_t raw[3], const int16_t rot[3], bool calibrated) {
        imuOk = calibrated;
        lastImu = us;
        gravity.sample(calibrated, us, raw, rot);
        if (!monitor.active) return;
        if (!calibrated) {
            latch("IMU_WATCH");
            return;
        }
        const float rate[3] = {rot[0] / 32.f, rot[1] / 32.f, rot[2] / 32.f};
        monitor.sample(us, raw, rate);
        if (monitor.fault) latch(monitor.fault);
    }
    // Entry is conservative: every axis must have answered after activation.
    // In steady motion permit rolling sweeps, checking both old and new wire.
    Feedback read(int64_t now, const Profile& cal, const Target& target, int64_t last,
                  bool returning = false) const {
        Feedback f{};
        f.imu = lastImu;
        if (error)
            f.fault = error;
        else if (!calibration.same(cal) || !cal.same(target.sessionZero))
            f.fault = "ZERO_PROFILE_MISMATCH";
        else if (monitor.active && (!imuOk || now < lastImu || now - lastImu > 60000))
            f.fault = "IMU_WATCH";
        if (f.fault) return f;
        f.paired = stall.ready(now);
        f.earliest = now;
        for (int k = 0; k < 5; ++k) {
            const auto& a = axis[k];
            if (wire[k] != target.wire[k]) {
                f.fault = "WIRE_MISMATCH";
                return f;
            }
            if (a.pending || !a.reply || a.request <= 0 || a.reply < a.request || a.reply > now ||
                now - a.request > pairUs) {
                f.paired = false;
                continue;
            }
            if (!target.ready() && !returning && last &&
                (a.request <= last + activationUs || a.revision != revisions[k])) {
                f.paired = false;
                continue;
            }
            if (target.entry == 1 && k == 4 && last && now - last <= transitUs &&
                factoryEdge(k, target.origin[k], cal) && factoryEdge(k, a.count, cal) &&
                a.count >= target.origin[k] && wire[k] > a.count) {
                f.paired = false;
                continue;
            }
            if (auto bad = validateAxis(target, k, cal.zero[k], wire[k], wire[k], a.count)) {
                f.fault = bad;
                return f;
            }
            f.fb[k] = a.count;
            f.sample[k] = a.reply;
            if (a.request < f.earliest) f.earliest = a.request;
            if (a.reply > f.latest) f.latest = a.reply;
        }
        return f;
    }
};
}  // namespace arm_face
