#include "service.h"
#include "camera_task.h"
#include "controller.h"
#include "ownership.h"
#include "sensors.h"

#include "../board_config.h"
#include "../ble_remote_control.h"
#include "../idle_motion.h"
#include "../robot.h"
#include "application.h"
#include "board.h"
#include "config.h"
#include "display.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/idf_additions.h"
#include "scs009.h"
#include "scs_bus.h"
#include <cJSON.h>
#include <new>

namespace arm_face {
namespace {
constexpr auto external = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
constexpr int64_t pollUs = 8000;
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
struct Lock {
    Lock() { portENTER_CRITICAL(&mux); }
    ~Lock() { portEXIT_CRITICAL(&mux); }
};
struct Status {
    Phase phase = Phase::Off;
    const char* reason = "OFF";
    CameraStats camera{};
    uint32_t steps = 0, highWater = 0;
    float yaw = 0, pitch = 0, norm = 0, gyro = 0;
    int entry = 0;
    bool cameraLive = false;
};
struct Shared {
    Ownership owner{};
    Profile profile{};
    uint32_t epoch = 0;
    int idle[5]{};
    bool stallEnabled = false, listening = false, cameraExited = false, wireUncertain = false;
    Sensors sensors{};
    Status status{};
} shared;

// These pointers and the solver itself are owned only by robot_task.
Controller* controller = nullptr;
TaskHandle_t camera = nullptr;
int64_t pollAt = 0, stackCheckAt = 0;
int pollAxis = 0;

bool pressed() {
    return gpio_get_level(BOOT_BUTTON_GPIO) == 0 || gpio_get_level(TOUCH_BUTTON_GPIO) == 0;
}
bool available() {
    const auto state = Application::GetInstance().GetDeviceState();
    return (state == kDeviceStateIdle || state == kDeviceStateListening ||
            state == kDeviceStateSpeaking || state == kDeviceStateConnecting) &&
           !calibrate_mode && teach_state == TEACH_IDLE && !Action_ID && !control_mode &&
           !ble_remote_is_running() && !idle_motion_is_enabled() && arm_x == .035f && arm_y == -.01f &&
           arm_z == .2f && arm_roll == 0 && arm_yaw == 0 && arm_pitch == -.3f && arm_w == .65f;
}
Profile liveCalibration() {
    Profile p = shared.profile;
    for (int k = 0; k < 5; ++k)
        if (motor[k].ZeroPos != p.zero[k]) p.epoch = 0;
    return p;
}
const char* label(Phase p) {
    switch (p) {
        case Phase::Off:
            return "OFF";
        case Phase::Preflight:
            return "PREFLIGHT";
        case Phase::Waiting:
            return "WAIT_FACE";
        case Phase::Entry:
            return "ENTRY";
        case Phase::Tracking:
            return "TRACK_2D";
        case Phase::Damping:
            return "DAMPING";
        case Phase::Search:
            return "SEARCH_FACE";
        case Phase::Returning:
            return "RETURNING";
        case Phase::Standby:
            return "STANDBY";
        case Phase::Frozen:
            return "FROZEN";
    }
    return "UNKNOWN";
}
void displayPhase(Phase phase) {
    // Dialogue owns the display while listening/speaking. Use only existing
    // Arm assets and post changes to the application thread, never from RX.
    static const char* published = "neutral";
    auto& app = Application::GetInstance();
    if (app.GetDeviceState() != kDeviceStateIdle) {
        published = "neutral";
        return;
    }
    const auto name = expression(phase);
    if (!strcmp(name, published)) return;
    published = name;
    app.Schedule([name]() {
        if (Application::GetInstance().GetDeviceState() != kDeviceStateIdle) return;
        {
            Lock lock;
            if (strcmp(name, expression(shared.status.phase))) return;
        }
        if (auto display = Board::GetInstance().GetDisplay()) display->SetEmotion(name);
    });
}

void finish(bool park, const char* why) {
    if (controller) {
        controller->~Controller();
        heap_caps_free(controller);
        controller = nullptr;
    }
    {
        Lock lock;
        // An emergency wins even in the final home-verification tick.
        if (shared.listening && pressed()) shared.owner.interrupt("TOUCH_OR_BOOT");
        if (shared.listening && shared.sensors.error) shared.owner.interrupt(shared.sensors.error);
        if (shared.owner.fault) {
            why = shared.owner.fault;
            park = park || shared.status.steps != 0;
        }
        park = park || shared.wireUncertain;
        shared.listening = false;
        shared.status.phase = park ? Phase::Frozen : Phase::Off;
        shared.status.reason = why;
        shared.status.cameraLive = false;
        shared.owner.finish(park);
    }
    displayPhase(Phase::Off);
}
void reapCamera() {
    if (!camera) return;
    {
        Lock lock;
        if (!shared.cameraExited) return;
    }
    if (eTaskGetState(camera) != eSuspended) return;
    vTaskDeleteWithCaps(camera);
    camera = nullptr;
    Lock lock;
    shared.status.cameraLive = false;
}
void launch(int64_t now, bool eligible) {
    Profile cal;
    const char* denied = nullptr;
    {
        Lock lock;
        cal = liveCalibration();
        if (shared.owner.stopping)
            denied = shared.owner.fault ? shared.owner.fault : "CANCELLED";
        else if (!eligible || !shared.stallEnabled)
            denied = "CONTROL_CONFLICT";
        else if (!shared.sensors.begin(cal, shared.idle))
            denied = shared.sensors.error;
        shared.cameraExited = false;
    }
    if (denied) {
        finish(false, denied);
        return;
    }
    void* storage = heap_caps_malloc(sizeof(Controller), external);
    if (!storage) {
        finish(false, "CONTROL_MEMORY");
        return;
    }
    controller = new (storage) Controller{};
    if (!controller->start(cal, now)) {
        finish(false, "ENTRY_GEOMETRY");
        return;
    }
    pollAt = stackCheckAt = now;
    pollAxis = 0;
    {
        Lock lock;
        shared.listening = true;
        shared.status.cameraLive = true;
    }
    if (xTaskCreatePinnedToCoreWithCaps(cameraTask, "arm_face", 12288, nullptr, 2, &camera, 1,
                                        external) != pdPASS) {
        camera = nullptr;
        finish(false, "CAMERA_TASK");
    }
}
Input snapshot(const Controller& c, int64_t& now) {
    Input in{};
    const bool conflict = !available();
    Lock lock;
    now = esp_timer_get_time();
    if (pressed()) shared.owner.interrupt("TOUCH_OR_BOOT");
    if (conflict || !shared.stallEnabled) shared.owner.interrupt("CONTROL_CONFLICT");
    in.frame = shared.status.camera.frame;
    in.stop = shared.owner.stopping;
    in.emergency = shared.owner.fault;
    in.cameraClosed = !shared.status.cameraLive;
    in.feedback = shared.sensors.read(now, liveCalibration(), c.held, c.last, c.home.active());
    in.quiet = shared.sensors.gravity.quiet;
    return in;
}
void poll(int64_t now) {
    if (now < pollAt || serial_lock) return;
    {
        Lock lock;
        if (shared.owner.fault || shared.sensors.error) return;
        shared.sensors.request(pollAxis, now);
    }
    ReadMotorState(uint8_t(pollAxis + 1));
    pollAxis = (pollAxis + 1) % 5;
    pollAt = now + pollUs;
}
enum class Write { Sent, Cancelled, Inhibited, Uncertain };
Write transmit(const Controller& c, const Speeds& speeds) {
    uint8_t ids[5] = {1, 2, 3, 4, 5}, data[30]{};
    int16_t pos[5]{};
    for (int k = 0; k < 5; ++k) pos[k] = int16_t(c.next.wire[k]);
    if (!payload(pos, speeds.value, data)) return Write::Inhibited;
    {
        Lock lock;
        if (shared.owner.fault || shared.sensors.error || pressed() ||
            !liveCalibration().same(c.next.sessionZero) || !shared.stallEnabled)
            return Write::Inhibited;
        if (shared.owner.stopping && !c.closing) return Write::Cancelled;
    }
    // Do not hold an ISR spin lock while the UART drains. A partial write
    // cannot be retried safely and cannot release the arm to the idle writer.
    return scs_try_sync_write(SCS009_GOAL_POSITION, 6, 5, ids, data) ? Write::Sent : Write::Uncertain;
}
}  // namespace

NativeUse::NativeUse() {
    Lock lock;
    held_ = shared.owner.claimNative();
}
NativeUse::~NativeUse() {
    if (held_) {
        Lock lock;
        shared.owner.native = false;
    }
}
bool busy() {
    Lock lock;
    return shared.owner.busy();
}
bool interrupt(const char* cause) {
    Lock lock;
    return shared.owner.interrupt(cause);
}
void network(bool connected) {
    Lock lock;
    shared.owner.network(connected);
}
void publishCalibration(const uint32_t* words) {
    Profile next{};
    Lock lock;
    if (decodeFlash(words, next.zero)) {
        if (!++shared.epoch) ++shared.epoch;
        next.epoch = shared.epoch;
    }
    shared.owner.interrupt("ZERO_PROFILE_MISMATCH");
    shared.profile = next;
}
void stallProtection(bool enabled) {
    Lock lock;
    shared.stallEnabled = enabled;
    if (!enabled) shared.owner.interrupt("PROTECTION");
}
void idleCommand(const short counts[5]) {
    Lock lock;
    for (int k = 0; k < 5; ++k) shared.idle[k] = counts[k];
}
void imu(int64_t stamp, const int16_t raw[3], const int16_t gyro[3], bool calibrated) {
    Lock lock;
    if (shared.listening) shared.sensors.sample(stamp, raw, gyro, calibrated);
}
void reply(int axis, int position, int load) {
    Lock lock;
    if (shared.listening)
        shared.sensors.reply<STALL_POS_THRESHOLD, STALL_TOR_THRESHOLD, STALL_DEBOUNCE_COUNT>(
            axis, position, load, esp_timer_get_time());
}
bool cameraCancelled() {
    Lock lock;
    return shared.owner.stopping || !shared.owner.active;
}
void publishCamera(const CameraStats& stats) {
    Lock lock;
    if (!shared.owner.stopping) shared.status.camera = stats;
}
void cameraFinished(const char* fault) {
    Lock lock;
    if (fault && !shared.owner.stopping) shared.owner.interrupt(fault);
    shared.cameraExited = true;
}

bool control(bool robotAvailable) {
    {
        Lock lock;
        if (!shared.owner.active) return shared.owner.frozen;
        if (!robotAvailable) shared.owner.interrupt("CONTROL_CONFLICT");
    }
    if (!controller) {
        launch(esp_timer_get_time(), robotAvailable && available() && !pressed());
        return true;
    }
    reapCamera();
    auto& c = *controller;
    int64_t now = 0;
    const auto in = snapshot(c, now);
    auto result = c.step(in, now);
    if (c.closing) {
        Lock lock;
        shared.owner.stopping = true;
    }
    if (result == Action::Arm) {
        Lock lock;
        if (!shared.owner.stopping) shared.sensors.monitor.begin(c.held.sessionZero, c.reference, now);
    } else if (result == Action::Move) {
        // Revalidate after IK, including concurrent user stop, a newer camera
        // observation, a new servo reply, IMU interlocks and live calibration.
        const auto current = snapshot(c, now);
        if (current.emergency || current.feedback.fault) {
            result = c.fail(current.emergency ? current.emergency : current.feedback.fault);
        } else if (current.stop && !c.closing) {
            c.stop(now);
        } else if (!c.permitted(current, now)) {
            if (c.home.active())
                result = c.fail("RETURN_INTERLOCK");
            else
                c.suspend(Phase::Waiting, "WAIT_SYNC", now);
        } else {
            const auto speeds = c.plannedSpeeds(now);
            const auto sent = transmit(c, speeds);
            if (sent == Write::Cancelled)
                c.stop(now);
            else if (sent != Write::Sent) {
                Lock lock;
                shared.wireUncertain = sent == Write::Uncertain;
                result = c.fail(shared.wireUncertain ? "UART_ERROR" : "WRITE_INHIBITED");
            } else {
                c.commit(now, speeds);
                Lock lock;
                shared.sensors.sent(c.held, now);
                ++shared.status.steps;
            }
        }
    } else if (result == Action::Release) {
        finish(false, c.reason);
        return true;
    }
    if (result == Action::Freeze) {
        interrupt(c.reason);
        if (!camera) {
            // If no target was written, a rejected preflight can simply let
            // the unchanged factory owner continue. Never auto-home a fault.
            finish(c.last != 0 || c.held.entry != 0, c.reason);
            return true;
        }
    } else
        poll(esp_timer_get_time());
    const bool sampleStack = now >= stackCheckAt;
    const uint32_t highWater = sampleStack ? uxTaskGetStackHighWaterMark(nullptr) : 0;
    if (sampleStack) stackCheckAt = now + 500000;
    {
        Lock lock;
        auto& s = shared.status;
        s.phase = c.phase;
        s.reason = c.reason;
        if (sampleStack) s.highWater = highWater;
        s.entry = c.held.entry;
        s.yaw = c.held.pos.yaw;
        s.pitch = c.held.pos.pitch;
        s.norm = shared.sensors.monitor.norm;
        s.gyro = shared.sensors.monitor.gyro;
    }
    displayPhase(c.phase);
    return true;
}

cJSON* command(const char* action, bool boardReady) {
    Status status;
    Ownership owner;
    Ownership::Answer answer{};
    const bool eligible = boardReady && available() && !pressed();
    {
        Lock lock;
        const auto previous = shared.owner.id;
        answer =
            shared.owner.command(action, eligible && shared.stallEnabled && liveCalibration().valid());
        if (shared.owner.id != previous) {
            shared.status = Status{};
            shared.status.phase = Phase::Preflight;
            shared.status.reason = "PREFLIGHT";
        }
        status = shared.status;
        owner = shared.owner;
    }
    auto* json = cJSON_CreateObject();
    const auto& cameraStats = status.camera;
    const auto& f = cameraStats.frame;
    const auto phase = status.phase;
    const bool running = owner.active && !owner.stopping &&
                         (phase == Phase::Waiting || phase == Phase::Entry || phase == Phase::Tracking ||
                          phase == Phase::Damping || phase == Phase::Search);
    cJSON_AddBoolToObject(json, "accepted", answer.accepted);
    cJSON_AddStringToObject(json, "result", answer.reason);
    cJSON_AddStringToObject(json, "device_state", label(phase));
    cJSON_AddStringToObject(json, "reason", owner.fault ? owner.fault : status.reason);
    cJSON_AddBoolToObject(json, "enabled", owner.active && !owner.stopping);
    cJSON_AddBoolToObject(json, "busy", owner.busy());
    cJSON_AddBoolToObject(json, "camera_active", status.cameraLive);
    cJSON_AddBoolToObject(json, "follow_pending",
                          owner.active && !owner.stopping && phase == Phase::Preflight);
    cJSON_AddBoolToObject(json, "follow_running", running);
    cJSON_AddBoolToObject(
        json, "motion_output",
        !owner.fault && !owner.frozen &&
            ((running &&
              (phase == Phase::Entry || phase == Phase::Tracking || phase == Phase::Search)) ||
             (phase == Phase::Returning && status.entry && (!owner.stopping || !status.cameraLive))));
    cJSON_AddNumberToObject(json, "frames", f.id);
    cJSON_AddNumberToObject(json, "found", cameraStats.found);
    cJSON_AddNumberToObject(json, "confirmed", cameraStats.confirmed);
    cJSON_AddNumberToObject(json, "stale", cameraStats.stale);
    cJSON_AddNumberToObject(json, "queue_drops", cameraStats.drops);
    cJSON_AddNumberToObject(json, "people", cameraStats.people);
    cJSON_AddNumberToObject(json, "fps", cameraStats.fps);
    cJSON_AddNumberToObject(json, "infer_ms", cameraStats.inferUs / 1000.);
    cJSON_AddNumberToObject(json, "latency_ms", cameraStats.latencyUs / 1000.);
    cJSON_AddNumberToObject(json, "model_load_ms", cameraStats.loadUs / 1000.);
    cJSON_AddNumberToObject(json, "face_width", f.size);
    cJSON_AddNumberToObject(json, "dram_largest_min", cameraStats.internalMin);
    cJSON_AddNumberToObject(json, "psram_free_min", cameraStats.psramMin);
    cJSON_AddNumberToObject(json, "vision_stack_free", cameraStats.stackFree);
    cJSON_AddNumberToObject(json, "robot_stack_free", status.highWater);
    cJSON_AddNumberToObject(json, "steps", status.steps);
    cJSON_AddNumberToObject(json, "entry", status.entry);
    cJSON_AddNumberToObject(json, "yaw_deg", status.yaw);
    cJSON_AddNumberToObject(json, "pitch_deg", status.pitch);
    cJSON_AddNumberToObject(json, "imu_norm", status.norm);
    cJSON_AddNumberToObject(json, "gyro_dps", status.gyro);
    return json;
}
}  // namespace arm_face
