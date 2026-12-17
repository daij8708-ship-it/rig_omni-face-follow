#pragma once
#include "vision.h"
namespace arm_face::vision {
// The implementation includes ESP-DL in one translation unit only. The
// host harness supplies synthetic proposals at this same boundary.
class Engine {
    void* model = nullptr;

public:
    Engine() = default;
    Engine(const Engine&) = delete;
    Engine& operator=(const Engine&) = delete;
    bool open();
    bool detect(uint8_t* rgb, Selector& out);
    ~Engine();
};
}  // namespace arm_face::vision
