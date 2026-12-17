#pragma once
#include "tracking.h"

namespace arm_face {
struct CameraStats {
    Frame frame{};
    uint32_t found = 0, confirmed = 0, stale = 0, drops = 0, people = 0;
    uint32_t inferUs = 0, latencyUs = 0, loadUs = 0, stackFree = 0, internalMin = 0, psramMin = 0;
    float fps = 0;
};
bool cameraCancelled();
void publishCamera(const CameraStats& stats);
void cameraFinished(const char* fault);
void cameraTask(void*);
}  // namespace arm_face
