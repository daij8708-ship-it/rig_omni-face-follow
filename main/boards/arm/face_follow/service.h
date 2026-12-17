#pragma once
#include <cstdint>
struct cJSON;

namespace arm_face {

// Native motion, camera and OTA use the same exclusion boundary as voice.
class NativeUse {
    bool held_;

public:
    NativeUse();
    NativeUse(const NativeUse&) = delete;
    NativeUse& operator=(const NativeUse&) = delete;
    ~NativeUse();
    explicit operator bool() const { return held_; }
};

cJSON* command(const char* action, bool boardReady);
bool busy();
bool interrupt(const char* cause);
void network(bool connected);
void publishCalibration(const uint32_t* words);
void imu(int64_t stamp, const int16_t raw[3], const int16_t gyro[3], bool calibrated);
void reply(int axis, int position, int load);
void stallProtection(bool enabled);
void idleCommand(const short counts[5]);
bool control(bool robotAvailable);
}  // namespace arm_face
