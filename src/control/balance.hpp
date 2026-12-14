#pragma once

#include <cstdint>

#include "config.h"
#include "vision.hpp"

// derece: +x direğe, +y servo 1'e doğru
struct Tilt {
    float x;
    float y;
};

struct Balancer {
    float kp = PID_KP;
    float ki = PID_KI;
    float kd = PID_KD;

    float trimX = 0;
    float trimY = 0;
    uint64_t prevTime = 0;
};

Tilt balance_step(Balancer &state, const BallPosition &pos, const BallVelocity &velocity, uint64_t nowUs);
