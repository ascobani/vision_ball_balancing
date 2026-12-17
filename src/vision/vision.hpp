#pragma once

#include "config.h"
#include "esp_camera.h"

struct PlatformCenter {
    int x = PLATFORM_CENTER_X_PX;
    int y = PLATFORM_CENTER_Y_PX;
};

extern PlatformCenter platformCenter;

bool find_platform(const camera_fb_t &picture);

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

BallVelocity update_velocity(
    BallTracker &state,
    const BallPosition &pos,
    uint64_t nowUs
    );
