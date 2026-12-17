#pragma once
#include "return_path.h"

namespace arm_face {

enum class Phase {
    Off,
    Preflight,
    Waiting,
    Entry,
    Tracking,
    Damping,
    Search,
    Returning,
    Standby,
    Frozen
};
enum class Action { Idle, Arm, Move, Park, Release, Freeze };
inline const char* expression(Phase phase) {
    switch (phase) {
        case Phase::Tracking:
        case Phase::Entry:
            return "happy";
        case Phase::Search:
            return "confused";
        case Phase::Damping:
            return "thinking";
        default:
            return "neutral";
    }
}
struct Input {
    Frame frame{};
    Feedback feedback{};
    Gravity::Window quiet{};
    bool stop = false, cameraClosed = false;
    const char* emergency = nullptr;
};

// Called by the ordinary robot task only. There is no motor writer in the
// camera or voice task. A draft is published only after the last safety check.
struct Controller {
    static constexpr int64_t sessionUs = 1800LL * 1000000;
    static constexpr float travelLimit = 36000.f;
    Target held{}, next{};
    Tracker tracker{};
    History history{};
    Path path{};
    Return home{}, proposedHome{};
    Speeds speeds{};
    Loss loss{};
    Frame previous{};
    Gravity::Window reference{};
    Phase phase = Phase::Off;
    int64_t started = 0, checking = 0, activated = 0, last = 0, lastPair = 0, entryDone = 0,
            standbyAt = 0;
    uint32_t consumed = 0;
    float travel = 0;
    bool closing = false;
    const char* reason = "OFF";

    bool start(const Profile& cal, int64_t now) {
        if (phase != Phase::Off || now <= 0 || !held.neutral(cal) || !path.build(cal)) return false;
        phase = Phase::Preflight;
        reason = "PREFLIGHT";
        started = checking = lastPair = now;
        return true;
    }
    Action fail(const char* why) {
        phase = Phase::Frozen;
        reason = why;
        return Action::Freeze;
    }
    void stop(int64_t now) {
        if (closing) return;
        closing = true;
        // An explicit stop takes precedence over automatic rearm.
        if (!home.active()) home.begin(now);
        phase = Phase::Returning;
        reason = "STOPPING_VISION";
    }
    static bool agrees(const Gravity::Window& a, const Gravity::Window& b) {
        float d2 = 0;
        for (int k = 0; k < 3; ++k) {
            const float d = a.mean[k] - b.mean[k];
            d2 += d * d;
        }
        return d2 <= .35f * .35f;
    }
    Action preflight(const Input& in, int64_t now) {
        if (now - checking >= 4000000) return fail("PREFLIGHT_TIMEOUT");
        if (!in.feedback.fresh(now, checking) || !in.quiet.ready(now) || in.quiet.first < checking)
            return Action::Idle;
        if (!reference.stamp) {
            reference = in.quiet;
            return Action::Idle;
        }
        if (now - reference.stamp < 1000000 || in.quiet.first <= reference.stamp) return Action::Idle;
        if (!agrees(reference, in.quiet)) return fail("GRAVITY_CHANGED");
        if (!Loss::recent(in.frame, now) || in.frame.capture < checking ||
            (standbyAt && !in.frame.visible()))
            return Action::Idle;
        reference = in.quiet;
        activated = now;
        phase = Phase::Waiting;
        reason = "WAIT_FACE";
        return Action::Arm;
    }
    Action suspend(Phase state, const char* why, int64_t now) {
        phase = state;
        reason = why;
        previous = {};
        tracker.freeze(held.pos);
        speeds.damp(now);
        return Action::Idle;
    }
    Action returning(const Input& in, int64_t now) {
        phase = Phase::Returning;
        if (closing && !activated && !held.entry) {
            reason = "STOPPING_VISION";
            if (!in.cameraClosed) return Action::Idle;
            phase = Phase::Off;
            reason = "INTERACTION_RESTORED";
            return Action::Release;
        }
        // Do not advance the unwind index until the corresponding packet
        // is actually sent. A stop arriving during automatic return may
        // cancel the draft just before the bus transaction.
        proposedHome = home;
        const auto result =
            proposedHome.plan(now, !closing || in.cameraClosed, in.feedback, held, last, path, next);
        reason = closing && !in.cameraClosed ? "STOPPING_VISION" : proposedHome.label();
        if (result != Return::Move) home = proposedHome;
        if (result == Return::Fault) return fail("RETURN_FAULT");
        if (result == Return::Move) return Action::Move;
        if (result == Return::Hold) {
            // The last fraction of a degree can round to the previous wire
            // tuple. Advance the mathematical pose to zero even then, so
            // reverse entry starts at exactly row 10 without a phantom write.
            if (sameWire(held, next)) held.pos = next.pos;
            return Action::Idle;
        }
        if (closing) {
            phase = Phase::Off;
            reason = "INTERACTION_RESTORED";
            return Action::Release;
        }
        standbyAt = now;
        phase = Phase::Standby;
        reason = "STANDBY";
        home = Return{};
        tracker = Tracker{};
        loss = Loss{};
        speeds = Speeds{};
        reference = {};
        previous = {};
        history.reset();
        last = activated = entryDone = 0;
        consumed = in.frame.id;
        return Action::Park;
    }
    Action step(const Input& in, int64_t now) {
        if (phase == Phase::Off) return Action::Idle;
        if (phase == Phase::Frozen) return Action::Freeze;
        const auto& g = in.feedback;
        const auto& f = in.frame;
        if (in.emergency) return fail(in.emergency);
        if (g.fault) return fail(g.fault);
        if (now < started || now < last || f.capture > now || f.id < consumed)
            return fail("CLOCK_ERROR");
        if (g.pairedAt(now, 0)) {
            lastPair = g.latest;
            history.push(g, held.sessionZero);
            if (!entryDone || g.earliest > entryDone) {
                auto ray = from_encoders(held.wire, held.sessionZero);
                tracker.learnBias({ray.yaw / rad, (ray.pitch - homePitch) / rad},
                                  measuredSight(g, held.sessionZero), middle(g), last);
            }
        }
        if (now - lastPair >= feedbackTimeoutUs) return fail("FEEDBACK_TIMEOUT");
        if (in.stop || now - started >= sessionUs || travel >= travelLimit) stop(now);
        if (home.active()) return returning(in, now);
        if (in.cameraClosed) return fail("CAMERA_STOPPED");
        if (phase == Phase::Standby) {
            if (!f.visible() || !Loss::recent(f, now) || f.capture <= standbyAt) return Action::Idle;
            checking = now;
            phase = Phase::Preflight;
            reason = "PREFLIGHT";
        }
        if (phase == Phase::Preflight) {
            if (standbyAt && !f.visible()) {
                phase = Phase::Standby;
                reference = {};
                reason = "STANDBY";
                return Action::Idle;
            }
            return preflight(in, now);
        }
        if (f.capture < activated || !Loss::recent(f, now)) {
            return suspend(Phase::Waiting, "WAIT_FRAME", now);
        }

        const bool empty = !f.size && !f.confirmed && !f.uncertain;
        const auto state = loss.observe(f, now, held.pos, held.ready(), empty);
        if (state == Loss::Home && empty && g.fresh(now, 0)) {
            home.begin(now);
            return returning(in, now);
        }
        const bool scan = loss.permits(f, now, empty);
        if (!scan && !f.visible()) {
            consumed = f.id;
            return loss.sight ? suspend(Phase::Damping, "DAMPING", now)
                              : suspend(Phase::Waiting, "WAIT_FACE", now);
        }
        if (!g.fresh(now, 0) || g.latest <= last || g.imu < last ||
            (entryDone && g.earliest <= entryDone)) {
            if (now - lastPair > pairUs) return suspend(Phase::Waiting, "WAIT_SYNC", now);
            return Action::Idle;
        }
        bool backlog = false;
        if (!held.ready()) {
            if (last && now - last < minStepUs) return Action::Idle;
            if (!last && (!in.quiet.ready(now) || !agrees(reference, in.quiet))) return Action::Idle;
            if (!makeTarget(held, {}, g.fb, next, &backlog))
                return backlog ? Action::Idle : fail("ENTRY_LIMIT");
            phase = Phase::Entry;
            reason = "ENTRY";
            consumed = f.id;
            return Action::Move;
        }
        if (scan) {
            consumed = f.id;
            if (phase != Phase::Search) tracker.freeze(held.pos);
            phase = Phase::Search;
            reason = "SEARCH_FACE";
        } else if (f.id > consumed) {
            consumed = f.id;
            if (f.capture < entryDone + activationUs) return Action::Idle;
            Point exposure{};
            if (!history.get(f.capture, exposure)) return suspend(Phase::Waiting, "WAIT_HISTORY", now);
            if (previous.id && !tracker.matches(f, previous, exposure))
                return suspend(Phase::Waiting, "WAIT_TRACK", now);
            previous = f;
            tracker.observe(exposure, f.error(), f.capture, now, f.quality, f.size, held.pos);
            phase = Phase::Tracking;
            reason = "TRACK_2D";
        }
        if (!scan && (!tracker.acquired || !tracker.arrived || now - tracker.arrived > horizonUs))
            return Action::Idle;
        if (now - last < controlUs || (tracker.lastCalc && now - tracker.lastCalc < controlUs))
            return Action::Idle;
        const float elapsed = float(now - last) * 1.e-6f;
        const float dt =
            fminf(elapsed,
                  tracker.lastCalc ? fminf(.032f, float(now - tracker.lastCalc) * 1.e-6f) : dtNominal);
        const Tracker prior = tracker;
        tracker.lastCalc = now;
        Point requested{};
        if (scan) {
            ++tracker.cycles;
            tracker.reference = loss.reference(now);
            tracker.axis[0].step(tracker.reference.yaw, dt, 0);
            tracker.axis[1].step(tracker.reference.pitch, dt, 1);
            requested = {tracker.axis[0].pos, tracker.axis[1].pos};
        } else {
            requested = tracker.advance(now, dt);
        }
        if (!makeTarget(held, requested, g.fb, next, &backlog)) {
            if (!backlog) return fail("IK_TRANSITION");
            tracker = prior;
            tracker.lastCalc = now;
            reason = "WAIT_JOINT";
            return Action::Idle;
        }
        if (!(fabsf(requested.yaw - held.pos.yaw) <= dt * speed[0] + .0001f &&
              fabsf(requested.pitch - held.pos.pitch) <= dt * speed[1] + .0001f))
            return fail("RATE_LIMIT");
        if (sameWire(held, next)) {
            held.pos = requested;
            return Action::Idle;
        }
        return Action::Move;
    }
    // Recheck the latest reply and image immediately before committing a draft.
    bool permitted(const Input& in, int64_t now) const {
        const auto& g = in.feedback;
        if (in.emergency || g.fault || (in.stop && !closing) || !g.fresh(now, 0) || g.latest <= last ||
            g.imu < last || !held.sessionZero.same(next.sessionZero))
            return false;
        bool wait = false;
        if (home.active()) {
            if (closing && !in.cameraClosed) return false;
            if (next.entry < held.entry) return path.back(held, next, g, wait);
        } else {
            if (in.cameraClosed || in.frame.id != consumed || !Loss::recent(in.frame, now) ||
                (!in.frame.visible() &&
                 !loss.permits(in.frame, now, !in.frame.size && !in.frame.uncertain)))
                return false;
            if (!last && (!in.quiet.ready(now) || !agrees(reference, in.quiet))) return false;
        }
        return continuous(held, next, g.fb);
    }
    Speeds plannedSpeeds(int64_t now) const {
        Speeds draft = speeds;
        const int64_t nominal = (!home.active() && !held.ready()) ? minStepUs : controlUs;
        draft.plan(held, next, now, nominal);
        return draft;
    }
    void commit(int64_t now, const Speeds& planned) {
        if (home.active()) home = proposedHome;
        speeds = planned;
        if (!held.ready() && next.ready()) entryDone = now;
        travel += motionCost(held, next);
        held = next;
        last = now;
    }
};
}  // namespace arm_face
