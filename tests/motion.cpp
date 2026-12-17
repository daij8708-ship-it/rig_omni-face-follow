// Portable tests of the same controller and the vendor IK used by the firmware.
// Timestamps are in microseconds. No board drivers, serial port or network.
#include "face_follow/controller.h"
#include "face_follow/ownership.h"
#include "face_follow/sensors.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <array>
#include <algorithm>
#include <iterator>
#include <vector>
using namespace arm_face;
#define CHECK(x)                                                 \
    do {                                                         \
        if (!(x)) {                                              \
            std::fprintf(stderr, "line %d: %s\n", __LINE__, #x); \
            std::exit(3);                                        \
        }                                                        \
    } while (0)
namespace {
constexpr Profile profiles[] = {
    {{512, 553, 536, 645, 446}, 1}, {{572, 540, 520, 645, 460}, 2}, {{452, 560, 545, 640, 440}, 3}};
constexpr int16_t still[3] = {2240, -1271, -17181};
constexpr int16_t other[3] = {3236, -997, -16737};
constexpr int16_t stationary[3] = {0, 0, 0};
constexpr int16_t tip[3] = {15000, 0, 0};
constexpr int16_t shock[3] = {30000, 30000, -20000};
constexpr int16_t spin[3] = {8000, 0, 0};

void savePose(FILE* file, const Target& t) {
    if (!file) return;
    float q[5];
    for (int k = 0; k < 5; ++k) q[k] = decode(k, t.wire[k], t.sessionZero);
    float solver[5], xyz[3], rotation[9];
    toSolver(q, solver);
    rig_arm_fk(solver, xyz, rotation);
    // In tool coordinates gravity is the negative third row of the FK rotation.
    const float row[8] = {q[0], q[1], q[2], q[3], q[4], -rotation[6], -rotation[7], -rotation[8]};
    CHECK(std::fwrite(row, sizeof(row), 1, file) == 1);
}
void geometry(int samplesPerDegree, FILE* poses = nullptr) {
    static_assert(yawLimit == 35.f && pitchLimit == 28.f);
    const int ny = int(samplesPerDegree * yawLimit), np = int(samplesPerDegree * pitchLimit);
    static_assert(std::size(profiles) == 3);
    int count = 0;
    float worst = 0, wristMargin = 10.f, minElbow = 10.f;
    std::array<int, 5> maxDifference{};
    for (const auto& profile : profiles) {
        std::vector<Target> previousYaw(2 * np + 1);
        CHECK(profile.valid());
        RigArmIK ik{};
        rig_arm_ik_init(&ik, .05f);
        float q[5];
        CHECK(rig_arm_ik_solve(&ik, .035f, -.01f, .2f, 0, -.3f, 0, .65f, q, nullptr, nullptr));
        Path path;
        CHECK(path.build(profile));
        for (const auto& target : path.row) savePose(poses, target);
        for (int k = 0; k < 5; ++k) {
            CHECK(profile.encoder(k, q[k]) == profile.neutral(k));
            CHECK(profile.neutral(k) == path.row[0].wire[k]);
            for (int j = 1; j <= entrySteps; ++j) {
                const auto& cur = path.row[j];
                CHECK(jointRange(k, cur.wire[k], profile));
                CHECK(near(cur.wire[k], path.row[j - 1].wire[k], deltaCounts[k]));
            }
        }
        for (int iy = -ny; iy <= ny; ++iy)
            for (int ip = -np; ip <= np; ++ip) {
                Point p{float(iy) / samplesPerDegree, float(ip) / samplesPerDegree};
                Target prior = path.row[entrySteps], out{};
                prior.pos = p;
                float joints[5];
                CHECK(pose({p.yaw * rad, homePitch + p.pitch * rad}, joints));
                for (int i = 0; i < 5; ++i)
                    prior.wire[i] = profile.encoder(i, joints[i] * (i < 3 ? 1.f : -1.f) / rad);
                CHECK(makeTarget(prior, p, prior.wire, out));
                savePose(poses, out);
                const auto index = ip + np;
                if (iy != -ny) CHECK(continuous(previousYaw[index], out, previousYaw[index].wire));
                if (ip != -np)
                    CHECK(continuous(previousYaw[index - 1], out, previousYaw[index - 1].wire));
                for (int k = 0; k < 5; ++k) {
                    if (iy != -ny)
                        maxDifference[k] = std::max(maxDifference[k],
                                                    abs(previousYaw[index].wire[k] - out.wire[k]));
                    if (ip != -np)
                        maxDifference[k] = std::max(
                            maxDifference[k], abs(previousYaw[index - 1].wire[k] - out.wire[k]));
                }
                previousYaw[index] = out;
                wristMargin = fminf(wristMargin, margin(4, decode(4, out.wire[4], profile)));
                minElbow = fminf(minElbow, fabsf(decode(2, out.wire[2], profile)));
                const auto ray = from_encoders(out.wire, profile);
                worst = fmaxf(worst, fmaxf(fabsf(ray.yaw / rad - p.yaw),
                                           fabsf((ray.pitch - homePitch) / rad - p.pitch)));
                for (int k = 0; k < 5; ++k) {
                    CHECK(out.wire[k] >= 1 && out.wire[k] <= 1023);
                    CHECK(jointRange(k, out.wire[k], profile));
                    CHECK(margin(k, decode(k, out.wire[k], profile)) >=
                          reserve + tolerance[k] * tick);
                }
                ++count;
            }
        const auto& start = path.row[entrySteps];
        Target bad{};
        for (const float sign : {-1.f, 1.f}) {
            CHECK(!inside({sign * 35.01f, 0}));
            CHECK(!inside({0, sign * 28.01f}));
        }
        CHECK(!makeTarget(start, {36, 0}, start.wire, bad));
        CHECK(!makeTarget(start, {0, -28.01f}, start.wire, bad));
        CHECK(!makeTarget(start, {NAN, 0}, start.wire, bad));
        CHECK(!makeTarget(start, {3, 0}, start.wire, bad));
        for (int k = 0; k < 5; ++k) {
            auto broken = profile;
            broken.zero[k] = minZero(k) - 1;
            CHECK(!path.build(broken));
            broken.zero[k] = maxZero(k) + 1;
            CHECK(!path.build(broken));
            CHECK(validateAxis(start, k, profile.zero[k], start.wire[k], start.wire[k], 1024));
            CHECK(validateAxis(start, k, profile.zero[k], start.wire[k], start.wire[k], 0));
        }
    }
    uint32_t erased[5] = {0xffffffffu, 540, 520, 645, 460};
    int zero[5];
    CHECK(!decodeFlash(erased, zero) && !Profile{}.valid());
    CHECK(count == 3 * (2 * ny + 1) * (2 * np + 1));
    CHECK(wristMargin > 5.f * rad && minElbow > 30.f * rad && worst < .55f);
    std::printf(
        "PASS adjacent yaw/pitch grid max counts %d/%d/%d/%d/%d, J5 margin %.4f deg, elbow >=%.4f "
        "deg\n",
        maxDifference[0], maxDifference[1], maxDifference[2], maxDifference[3], maxDifference[4],
        wristMargin / rad, minElbow / rad);
    std::printf(
        "PASS %d FK/IK grid points (3 calibrations, %.1f deg), ten-step entry, peak quantized gaze "
        "error %.4f deg\n",
        count, 1.0 / samplesPerDegree, worst);
}

void visionSelection() {
    using namespace arm_face::vision;
    Selector sel{};
    const auto a = fromCanvas(32, 32, 48, 56, .9f);
    const auto b = fromCanvas(72, 34, 102, 79, .89f);
    CHECK(a.box.size == 32 && b.box.size == 60);
    sel.begin(100000);
    sel.add(a);
    sel.add(b);
    CHECK(sel.finish(100000).x == b.box.x);
    sel.begin(700000);
    sel.add(fromCanvas(24, 22, 68, 85, .999f));
    sel.add(b);
    CHECK(sel.finish(700000).x == b.box.x);
    sel.begin(1300000);
    sel.add(a);
    CHECK(!sel.finish(1300000).size);
    sel.begin(2300000);
    sel.add(a);
    CHECK(sel.finish(2300000).size == 32);
    CHECK(overlaps(a, a) && !overlaps(a, b));
    CHECK(fromCanvas(25, 23, 32, 35, .70f).box.size == 14);
    CHECK(fromCanvas(25, 23, 95, 103, .71f).box.size == 140);
    CHECK(!fromCanvas(25, 23, 31, 35, .99f).box.size);
    CHECK(!fromCanvas(25, 23, 96, 103, .99f).box.size);
    CHECK(!fromCanvas(32, 32, 48, 56, NAN).box.size);
    Track track;
    CHECK(!track.push(a.box, 1));
    CHECK(track.push(a.box, 1500001));
    CHECK(!track.push(a.box, 3000002));
    CHECK(!track.push({}, 3200000));
    Frame f{1, 200000, 120, 120, 30, .90f, true};
    CHECK(Loss::recent(f, 1400000) && !Loss::recent(f, 1400001));
    std::puts("PASS primary face continuity, 14/140 px endpoints, gap and age limits");
}
void ownership() {
    Ownership gate{};
    CHECK(gate.command("status", false).accepted && !gate.busy());
    CHECK(!gate.command("yes", true).accepted && !gate.command("start", false).accepted);
    CHECK(gate.claimNative() && !gate.command("start", true).accepted);
    gate.native = false;
    CHECK(gate.command("start", true).accepted && gate.busy() && !gate.claimNative());
    auto id = gate.id;
    CHECK(gate.command("start", true).accepted && gate.id == id);
    CHECK(gate.command("stop", false).accepted && gate.stopping);
    CHECK(!gate.command("start", true).accepted);
    gate.finish(false);
    CHECK(!gate.busy() && gate.command("start", true).accepted && gate.id != id);
    gate.network(false);
    CHECK(gate.fault && gate.stopping);
    gate.finish(true);
    gate.network(true);
    CHECK(!gate.command("start", true).accepted && !gate.claimNative());
    CHECK(!std::strcmp(expression(Phase::Tracking), "happy"));
    CHECK(!std::strcmp(expression(Phase::Damping), "thinking"));
    CHECK(!std::strcmp(expression(Phase::Search), "confused"));
    CHECK(!std::strcmp(expression(Phase::Standby), "neutral"));
    std::puts("PASS voice intents, idempotence, native exclusion, disconnect and expressions");
}

void guards() {
    Gravity gravity;
    int64_t t = 1000000;
    for (auto raw : {still, other}) {
        gravity.clear();
        for (int i = 0; i < 28; ++i) gravity.sample(true, t += 20000, raw, stationary);
        CHECK(gravity.quiet.ready(t));
    }
    auto window = gravity.quiet;
    for (int i = 0; i < 36; ++i) gravity.sample(true, t += 20000, tip, stationary);
    CHECK(!gravity.quiet.ready(t));
    const int16_t inverted[3] = {0, 0, 16000};
    gravity.sample(true, t += 20000, inverted, stationary);
    CHECK(!gravity.quiet.run);
    gravity.sample(true, t += 20000, still, spin);
    CHECK(!gravity.quiet.run);
    for (int test = 0; test < 3; test++) {
        Monitor m;
        m.begin(profiles[0], window, window.stamp);
        const int16_t freeFall[3] = {-623, -1094, -1091};
        const float normal[3] = {60, 0, 0}, fast[3] = {250, 0, 0};
        for (int i = 1; i <= 80; i++) {
            m.sample(window.stamp + i * 20000, tip, normal);
            CHECK(!m.fault);
        }
        const auto raw = test == 0 ? shock : test == 1 ? freeFall : still;
        const auto rate = test == 2 ? fast : normal;
        for (int i = 1; i <= 6; i++) {
            m.sample(window.stamp + (80 + i) * 20000, i == 3 ? still : raw, i == 3 ? normal : rate);
            CHECK((m.fault != nullptr) == (i == 6));
        }
        CHECK(!strcmp(m.fault, test == 2 ? "IMU_SPIN" : "IMU_IMPACT"));
    }
    Monitor stale;
    stale.begin(profiles[0], window, window.stamp);
    float normal[3] = {0, 0, 0};
    stale.sample(window.stamp + 60001, still, normal);
    CHECK(stale.fault && !strcmp(stale.fault, "IMU_TIMING"));
    PairedStall stall;
    for (int i = 1; i <= 3; ++i) {
        stall.sample<100, 100, 3>(2, true, i * 40000, 1, 530, 410, 132);
        CHECK((stall.mask != 0) == (i == 3));
    }
    int16_t positions[5] = {512, 521, 295, 433, 322}, speeds[5] = {25, 48, 67, 12, 350};
    uint8_t packet[30]{};
    CHECK(payload(positions, speeds, packet));
    for (int i = 0; i < 5; ++i) {
        auto b = packet + i * 6;
        CHECK((b[0] * 256 + b[1]) == positions[i] && b[2] == 0 && b[3] == 0 &&
              (b[4] * 256 + b[5]) == speeds[i]);
    }
    speeds[0] = 0;
    CHECK(!payload(positions, speeds, packet));
    speeds[0] = 351;
    CHECK(!payload(positions, speeds, packet));
    std::puts(
        "PASS gravity windows, inverted and side poses, impact/free fall/spin x3, stall, UART payload");
}

// End-to-end deterministic plant. Every 8 ms a single joint is polled,
// a response takes 2 ms, the IMU runs at 50 Hz and image time is independent.
struct Plant {
    Profile cal;
    Controller c{};
    Sensors sensors{};
    vision::Track track{};
    int64_t now = 1000000, firstWrite = 0, frameAt = 0, pendingAt = 0;
    uint32_t id = 0;
    int polls = 0, writes = 0, peakCode = 0;
    int period = 200000, latency = 100000, lag = 0, sag = 0;
    int badAxis = -1, error = 0, load = 0;
    bool visible = false, camera = true, closed = false, stop = false, responses = true, quiet = true,
         cancelLast = false;
    const char* emergency = nullptr;
    Point goal{};
    Frame frame{}, queued{};
    std::vector<std::pair<int64_t, Target>> log;
    explicit Plant(const Profile& p) : cal(p) {
        CHECK(c.start(cal, now));
        CHECK(sensors.begin(cal, c.held.wire));
        log.emplace_back(now, c.held);
        frameAt = now + period;
    }
    int count(int axis) const {
        auto index = log.size() - 1;
        while (index && log[index].first > now - lag) --index;
        return log[index].second.wire[axis] + (axis == 2 ? sag : 0) + (axis == badAxis ? error : 0);
    }
    void capture() {
        queued = {++id, now};
        if (visible) {
            int actual[5];
            for (int i = 0; i < 5; ++i) actual[i] = count(i);
            Ray gaze = from_encoders(actual, cal);
            const float dx = tanf(goal.yaw * rad - gaze.yaw);
            const float dy = tanf(homePitch + goal.pitch * rad - gaze.pitch) * sqrtf(1 + dx * dx);
            queued.x = 120 - int(lroundf(dx * 120 / .52056705f));
            queued.y = 120 - int(lroundf(dy * 120 / .52056705f));
            queued.size = 42;
            queued.quality = .92f;
        }
        queued.confirmed = track.push({queued.x, queued.y, queued.size, 1, queued.quality}, now);
        frameAt = now + period;
        pendingAt = now + latency;
    }
    Action tick() {
        now += 2000;
        if (now % 20000 == 0) sensors.sample(now, quiet ? still : tip, stationary, true);
        if (camera && !closed) {
            if (pendingAt && now >= pendingAt) {
                frame = queued;
                pendingAt = 0;
            }
            if (now >= frameAt && !pendingAt) capture();
        }
        if (now % 8000 == 2000 && polls > 0 && responses) {
            int k = (polls - 1) % 5;
            sensors.reply<100, 100, 3>(k, count(k), k == badAxis ? load : 0, now);
        }
        Input in{};
        in.feedback = sensors.read(now, cal, c.held, c.last, c.home.active());
        in.quiet = sensors.gravity.quiet;
        in.frame = frame;
        in.stop = stop;
        in.cameraClosed = closed;
        in.emergency = emergency;
        auto a = c.step(in, now);
        if (a == Action::Arm) {
            sensors.monitor.begin(cal, c.reference, now);
            CHECK(!sensors.monitor.fault);
        } else if (a == Action::Move) {
            CHECK(c.permitted(in, now));
            auto cancelled = in;
            cancelled.emergency = "TOUCH_STOP";
            CHECK(!c.permitted(cancelled, now));
            if (!c.home.active()) {
                cancelled = in;
                cancelled.stop = true;
                CHECK(!c.permitted(cancelled, now));
                cancelled = in;
                cancelled.frame.id++;
                CHECK(!c.permitted(cancelled, now));
            }
            if (cancelLast && c.home.active() && c.held.entry == 1 && !c.next.entry) {
                // A user stop wins between the two checks on the last
                // unwind step. There was no packet and no state commit.
                cancelLast = false;
                stop = true;
                auto interrupted = in;
                interrupted.stop = true;
                CHECK(!c.permitted(interrupted, now));
                c.stop(now);
                CHECK(c.home.stage == Stage::Unwind && c.held.entry == 1);
                return Action::Idle;
            }
            if (!firstWrite) firstWrite = now;
            CHECK(!c.last || now - c.last >= controlUs);
            auto old = c.held;
            c.commit(now, c.plannedSpeeds(now));
            for (int k = 0; k < 5; k++) {
                const int value = c.held.wire[k];
                CHECK(jointRange(k, value, cal) || (!c.held.entry && factoryEdge(k, value, cal)));
                CHECK(near(value, old.wire[k], deltaCounts[k]));
                CHECK(c.speeds.value[k] >= 1 && c.speeds.value[k] <= 350);
                peakCode = std::max(peakCode, int(c.speeds.value[k]));
            }
            CHECK(inside(c.held.pos));
            log.emplace_back(now, c.held);
            sensors.sent(c.held, now);
            ++writes;
        }
        if (now % 8000 == 0) sensors.request((polls++) % 5, now);
        return a;
    }
    void run(int milliseconds) {
        for (int i = 0; i < milliseconds; i += 2) {
            if (tick() == Action::Freeze) {
                std::fprintf(stderr, "unexpected freeze %s at %.3f, entry=%d, writes=%d\n", c.reason,
                             now * 1.e-6, c.held.entry, writes);
                std::fprintf(stderr,
                             "return phase=%d origin=(%.4f,%.4f) pos=(%.6f,%.6f) elapsed=%lld/%lld\n",
                             int(c.home.stage), c.home.origin.yaw, c.home.origin.pitch, c.held.pos.yaw,
                             c.held.pos.pitch, (long long)c.home.elapsed, (long long)c.home.duration);
                CHECK(false);
            }
        }
    }
    void acquire() {
        goal = {8, 4};
        visible = true;
        run(5200);
        CHECK(c.phase == Phase::Tracking && c.held.ready() && writes > 10);
    }
};
void closedLoop() {
    for (auto p : profiles) {
        Plant sim(p);
        sim.run(3000);
        CHECK(sim.c.phase == Phase::Waiting && !sim.writes);
        sim.acquire();
        const auto& c = sim.c;
        CHECK(c.entryDone - sim.firstWrite >= 720000 && c.entryDone - sim.firstWrite <= 1200000);
        CHECK(c.tracker.cycles > 120 && c.tracker.corrections > 10);
        CHECK(std::abs(c.held.pos.yaw - 8.f) < 1.4f && std::abs(c.held.pos.pitch - 4.f) < 1.7f);
        float maximum = 0, peakPitch = 0;
        for (const auto& row : sim.log) {
            maximum = fmaxf(maximum, row.second.pos.yaw);
            peakPitch = fmaxf(peakPitch, row.second.pos.pitch);
        }
        CHECK(maximum < 8.5f && peakPitch < 4.5f);
        const auto cycles = c.tracker.cycles;
        sim.run(1000);
        const auto hz = c.tracker.cycles - cycles;
        CHECK(hz >= 48 && hz <= 50);
        sim.goal = {-5, -3};
        sim.run(3600);
        CHECK(c.held.pos.yaw < -3.5f && c.held.pos.pitch < -1.4f);
        auto before = sim.writes;
        sim.stop = true;
        sim.run(160);
        CHECK(c.phase == Phase::Returning && before == sim.writes);
        sim.closed = true;
        const auto since = sim.now;
        for (int n = 0; n < 1000 && c.phase != Phase::Off; ++n) sim.run(2);
        CHECK(c.phase == Phase::Off && !c.held.entry && sameWire(c.held, c.path.row[0]));
        CHECK(sim.now - since <= 1400000 && sim.now - since >= 800000);
        std::printf(
            "PASS calibration %u: entry span %.0f ms, %u Hz, peak %.3f/%.3f deg, return %.0f ms, peak "
            "speed code %d\n",
            p.epoch, (c.entryDone - sim.firstWrite) * .001, hz, maximum, peakPitch,
            (sim.now - since) * .001, sim.peakCode);
    }
}
void lossAndReturn() {
    Plant s(profiles[0]);
    s.acquire();
    s.visible = false;
    s.run(500);
    CHECK(s.c.phase == Phase::Damping);
    const auto stamp = s.c.loss.sight;
    int stopped = s.writes;
    while (s.now < stamp + 1998000) s.run(2);
    CHECK(s.c.phase == Phase::Damping && s.writes == stopped);
    s.run(500);
    CHECK(s.c.phase == Phase::Search && s.writes > stopped);
    s.visible = true;
    s.run(900);
    CHECK(s.c.phase == Phase::Tracking);
    s.run(1500);
    s.visible = false;
    s.run(600);
    const int64_t lost = s.c.loss.sight;
    const float center = s.c.loss.center.yaw;
    float left = 0, right = 0;
    while (s.now < lost + 4998000) {
        s.run(2);
        const float d = s.c.held.pos.yaw - center;
        left = fminf(left, d);
        right = fmaxf(right, d);
        CHECK(fabsf(d) <= 9.01f);
    }
    CHECK(left < -6 && right > 6 && s.c.phase == Phase::Search);
    s.run(2000);
    CHECK(s.c.phase == Phase::Standby && !s.c.held.entry);
    stopped = s.writes;
    s.run(1500);
    CHECK(s.writes == stopped);
    s.visible = true;
    s.run(5600);
    CHECK(s.c.phase == Phase::Tracking && s.writes > stopped + 10);
    std::printf(
        "PASS lost face: hold 2 s, sweep %.3f..%.3f deg, reacquire, after 5 s home, standby and rearm\n",
        left, right);
    Plant blocked(profiles[0]);
    blocked.acquire();
    blocked.camera = false;
    blocked.run(1300);
    stopped = blocked.writes;
    blocked.run(6000);
    CHECK(blocked.writes == stopped && blocked.c.phase == Phase::Waiting);
    std::puts("PASS stale camera cannot authorize a search or home");
}

void partialStops() {
    for (auto p : profiles)
        for (int n = 0; n <= entrySteps; ++n) {
            Plant s(p);
            s.visible = true;
            for (int tick = 0; tick < 2400 && s.c.held.entry < n; ++tick) s.run(2);
            CHECK(s.c.held.entry == n);
            const auto before = s.writes;
            s.stop = true;
            s.run(130);
            CHECK(s.writes == before && s.c.phase == Phase::Returning);
            s.closed = true;
            for (int i = 0; i < 2500 && s.c.phase != Phase::Off; ++i) s.run(2);
            CHECK(s.c.phase == Phase::Off && !s.c.held.entry && sameWire(s.c.held, s.c.path.row[0]));
            CHECK(s.writes == before + n);
        }
    std::puts(
        "PASS graceful stop during preflight and at each of 10 entry waypoints for 3 calibrations");
}
void loaded() {
    for (auto p : profiles) {
        for (int interval : {200000, 650000}) {
            Plant s(p);
            s.period = interval;
            s.latency = interval == 200000 ? 120000 : 610000;
            s.frameAt = s.now + interval;
            s.lag = 250000;
            s.sag = -14;
            s.visible = true;
            s.goal = {8, 4};
            s.run(9200);
            CHECK(s.c.held.ready() && s.c.phase == Phase::Tracking && s.c.tracker.corrections > 6);
            CHECK(s.c.held.pos.yaw > 5.f && s.c.held.pos.yaw <= 9.f);
            s.stop = true;
            s.closed = true;
            for (int i = 0; i < 2500 && s.c.phase != Phase::Off; ++i) s.run(2);
            CHECK(s.c.phase == Phase::Off && !s.c.held.entry && sameWire(s.c.held, s.c.path.row[0]));
        }
    }
    std::puts(
        "PASS loaded plant, J3 sag -14 counts, lag 250 ms, 200/650 ms visual cadence and guarded "
        "return");
}

void limitsAndRaces() {
    Plant s(profiles[1]);
    s.acquire();
    s.visible = false;
    s.cancelLast = true;
    for (int n = 0; n < 4000 && s.cancelLast; ++n) s.run(2);
    CHECK(s.stop && !s.closed && s.c.held.entry == 1 && s.c.home.active());
    const int sent = s.writes;
    s.run(240);
    CHECK(s.writes == sent && !s.cancelLast);
    s.closed = true;
    s.run(400);
    CHECK(s.c.phase == Phase::Off && s.writes == sent + 1 && sameWire(s.c.held, s.c.path.row[0]));
    for (int axis = 0; axis < 2; ++axis) {
        Governor g;
        for (int dir : {1, -1, 1, 0}) {
            const float goal = dir * bound[axis];
            const float side = goal > g.pos ? 1.f : -1.f;
            for (int i = 0; i < 280; ++i) {
                const auto before = g;
                g.step(goal, .020f, axis);
                CHECK(fabsf(g.acc - before.acc) <= .020f * jerk[axis] + .001f);
                CHECK(fabsf(g.vel) <= speed[axis] + .001f);
                CHECK(fabsf(g.acc) <= acceleration[axis] + .001f);
                CHECK(side * (g.pos - goal) < .001f);
            }
            CHECK(fabsf(g.pos - goal) < .001f);
        }
    }
    std::puts(
        "PASS concurrent stop at the last automatic return step, bidirectional rate/acceleration/jerk "
        "and overshoot bounds");
}
void fullExcursions() {
    int ticks = 0, returns = 0;
    float overshoot = 0;
    for (const auto& profile : profiles) {
        Path p;
        CHECK(p.build(profile));
        for (int side : {-1, 1}) {
            Target held = p.row[entrySteps];
            Governor planner[2]{};
            for (int direction : {1, -1, 1}) {
                const float y = direction * yawLimit, v = side * direction * pitchLimit;
                for (int i = 0; i < 280; ++i) {
                    planner[0].step(y, .020f, 0);
                    planner[1].step(v, .020f, 1);
                    const Point pos{planner[0].pos, planner[1].pos};
                    overshoot = fmaxf(overshoot, fmaxf(direction * (pos.yaw - y),
                                                       side * direction * (pos.pitch - v)));
                    Target next{};
                    CHECK(makeTarget(held, pos, held.wire, next));
                    held = next;
                    ++ticks;
                }
                CHECK(fabsf(held.pos.pitch - v) < .001f && fabsf(held.pos.yaw - y) < .001f);
                // Check a stop from this corner on a copy. The planner itself keeps
                // its velocity and position history for the next full reversal.
                Return home;
                int64_t now = 1000000, last = now;
                home.begin(now);
                auto origin = held;
                for (int i = 0; i < 240 && home.active(); ++i) {
                    now += controlUs;
                    Feedback g{};
                    g.paired = true;
                    g.earliest = g.latest = g.imu = now;
                    for (int k = 0; k < 5; ++k) g.fb[k] = origin.wire[k];
                    Target next{};
                    auto result = home.plan(now, true, g, origin, last, p, next);
                    CHECK(result != Return::Fault);
                    if (result == Return::Move) {
                        for (int k = 0; k < 5; ++k)
                            CHECK(near(next.wire[k], origin.wire[k], deltaCounts[k]));
                        last = now;
                    }
                    if (result == Return::Release) {
                        CHECK(sameWire(origin, p.row[0]));
                        ++returns;
                        break;
                    }
                    origin = next;
                }
            }
        }
    }
    CHECK(ticks == 5040 && overshoot < .001f && returns == 18);
    std::printf(
        "PASS full +/-35 x +/-28 deg bidirectional 50 Hz: %d cycles, %d corner returns, max "
        "overshoot %.6f deg\n",
        ticks, returns, overshoot);
}

// Unlike the direct planner sweep, this drives the Kalman loop with delayed
// camera observations. Keep successive faces in the camera field of view.
void wideTracking() {
    int runs = 0;
    int64_t longest = 0;
    for (const auto& profile : profiles) {
        for (int side : {-1, 1}) {
            Plant s(profile);
            s.acquire();
            for (int direction : {1, -1}) {
                const Point start = s.goal;
                const Point goal{direction * yawLimit, side * direction * pitchLimit};
                for (int i = 1; i <= 350; ++i) {
                    const float t = float(i) / 350;
                    s.goal = {start.yaw + t * (goal.yaw - start.yaw),
                              start.pitch + t * (goal.pitch - start.pitch)};
                    s.run(20);
                }
                s.run(2600);
                CHECK(s.c.phase == Phase::Tracking && s.c.held.ready());
                CHECK(fabsf(s.c.held.pos.pitch - goal.pitch) < 1.7f);
                CHECK(fabsf(s.c.held.pos.yaw - goal.yaw) < 1.7f);
                ++runs;
            }
            s.stop = s.closed = true;
            const auto since = s.now;
            for (int i = 0; i < 2450 && s.c.phase != Phase::Off; ++i) s.run(2);
            CHECK(s.c.phase == Phase::Off && sameWire(s.c.held, s.c.path.row[0]));
            longest = std::max(longest, s.now - since);
        }
    }
    CHECK(runs == 12 && longest <= 4850000);
    std::printf("PASS delayed camera and Kalman: %d wide tracking ramps, 6 stops, "
                "longest return %.0f ms\n", runs, .001 * longest);
}

void emergencies() {
    for (int which = 0; which < 8; ++which) {
        Plant s(profiles[1]);
        s.acquire();
        const auto wire = s.c.held;
        if (which == 0) s.emergency = "TOUCH_STOP";
        if (which == 1) s.emergency = "BOOT_STOP";
        if (which == 2) ++s.cal.zero[0];
        if (which == 3) ++s.cal.epoch;
        if (which == 4) {
            s.badAxis = 1;
            s.error = 36;
        }
        if (which == 5) {
            s.badAxis = 0;
            s.error = 150;
            s.load = 150;
        }
        if (which == 6) {
            s.stop = true;
            s.closed = true;
            s.run(100);
            s.emergency = "TOUCH_STOP";
        }
        if (which == 7) {
            s.responses = false;
        }
        const auto before = s.writes;
        for (int i = 0; i < 1700 && s.c.phase != Phase::Frozen; i++) s.tick();
        CHECK(s.c.phase == Phase::Frozen);
        if (which < 4 || which == 6) CHECK(s.writes == before);
        if (which == 5) CHECK(!strcmp(s.c.reason, "SERVO_STALL"));
        if (which == 7) CHECK(!strcmp(s.c.reason, "FEEDBACK_TIMEOUT"));
        const auto count = s.writes;
        s.emergency = nullptr;
        s.stop = true;
        s.closed = true;
        for (int i = 0; i < 200; i++) CHECK(s.tick() == Action::Freeze);
        CHECK(count == s.writes);
        if (which < 4) CHECK(sameWire(wire, s.c.held));
    }
    Plant tilted(profiles[2]);
    tilted.quiet = false;
    for (int n = 0; n < 2200; n++) tilted.tick();
    CHECK(tilted.c.phase == Phase::Frozen && !tilted.writes);
    std::puts(
        "PASS touch/BOOT, live zero drift and epoch, joint error, stall, emergency during return, "
        "feedback timeout and failed preflight");
}
}  // namespace

int main(int argc, char** argv) {
    CHECK(argc == 1 || (argc == 2 && !std::strcmp(argv[1], "--dump-poses")));
    if (argc == 2) {
        FILE* poses = std::fopen("poses.dat", "wb");
        CHECK(poses);
        geometry(2, poses);
        CHECK(std::fclose(poses) == 0);
        return 0;
    }
    geometry(2);   // Full half-degree increments and adjacent command deltas.
    geometry(10);  // Also check quantization between the coarser samples.
    visionSelection();
    ownership();
    guards();
    closedLoop();
    lossAndReturn();
    partialStops();
    loaded();
    limitsAndRaces();
    fullExcursions();
    wideTracking();
    emergencies();
}
