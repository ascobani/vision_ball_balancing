#pragma once

#include <cstdint>

#include "config.h"
#include "vision.hpp"

// Platform tilt in degrees. +x makes the ball roll toward the camera pole (robot +X),
// +y toward servo 1 (robot +Y).
struct Tilt {
    float x;
    float y;
};

struct Balancer {
    float kp = PID_KP;
    float ki = PID_KI;
    float kd = PID_KD;

    // Integral in degrees: ends up holding the correction for a platform that is not level.
    float trimX = 0;
    float trimY = 0;
    uint64_t prevTime = 0;
};

// Call once per camera frame. Holds the platform level while the ball is not detected.
Tilt balance_step(Balancer &state, const BallPosition &pos, const BallVelocity &velocity, uint64_t nowUs);
