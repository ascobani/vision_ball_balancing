#pragma once

#include "esp_camera.h"

struct BallPosition {
    float x;
    float y;
    bool detected;
};

BallPosition process_picture(const camera_fb_t &picture);


struct BallTracker {
    float prevX = 0;
    float prevY = 0;

    float vx = 0;
    float vy = 0;

    uint64_t prevTime = 0;
    bool initialized = false;
};


struct BallVelocity {
    float x;
    float y;
};

// Returns 0 while the ball is not detected and on the first frame it is seen again.
BallVelocity update_velocity(
    BallTracker &state,
    const BallPosition &pos,
    uint64_t nowUs
    );
