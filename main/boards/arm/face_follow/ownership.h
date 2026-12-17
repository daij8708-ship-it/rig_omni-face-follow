#pragma once
#include <cstdint>
#include <cstring>

namespace arm_face {

// All changes are serialized by the board adapter. Voice is an intent, never
// a motor permit. Repeating start cannot extend the life of a session.
struct Ownership {
    uint32_t id = 0;
    bool active = false, stopping = false, native = false, offline = false, frozen = false;
    const char* fault = nullptr;
    struct Answer {
        bool accepted;
        const char* reason;
    };

    bool busy() const { return active || frozen; }
    bool claimNative() {
        if (busy() || native) return false;
        native = true;
        return true;
    }
    bool interrupt(const char* cause) {
        if (!active) return frozen;
        if (!fault) fault = cause;
        stopping = true;
        return true;
    }
    void network(bool connected) {
        offline = !connected;
        if (offline) interrupt("VOICE_NETWORK_LOST");
    }
    Answer command(const char* op, bool eligible) {
        if (!op || !strcmp(op, "status")) return {true, "STATUS"};
        if (!strcmp(op, "stop")) {
            if (frozen || fault) return {false, "FROZEN"};
            if (!active) return {true, "ALREADY_OFF"};
            stopping = true;
            return {true, "STOP_REQUESTED"};
        }
        if (strcmp(op, "start")) return {false, "INVALID_ACTION"};
        if (frozen || fault) return {false, "FROZEN"};
        if (active) return {!stopping, stopping ? "STOPPING" : "ALREADY_ACTIVE"};
        if (offline) return {false, "VOICE_NETWORK_LOST"};
        if (native || !eligible) return {false, "CONTROL_CONFLICT"};
        active = true;
        if (!++id) ++id;
        return {true, "PREFLIGHT"};
    }
    void finish(bool park) {
        active = stopping = false;
        frozen = park;
        if (!park) fault = nullptr;
    }
};
}  // namespace arm_face
