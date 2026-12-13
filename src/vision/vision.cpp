//
// Created by Ali Sinan COBANİ on 15.10.2026.
//

#include "config.h"
#include "vision.hpp"

BallPosition process_picture(const camera_fb_t &picture) {
    BallPosition pos{};


    uint64_t sum_x = 0;
    uint64_t sum_y = 0;
    uint32_t count = 0;

    // Platform disinda kalan her sey (masa, kablolar) yok sayilir. 5 piksel pay: platform
    // egilince kenari biraz kayar.
    constexpr int radius = PLATFORM_RADIUS_PX - 5;

    for (int y = 0; y < picture.height; y++) {
        for (int x = 0; x < picture.width; x++) {
            const int dx = x - PLATFORM_CENTER_X_PX;
            const int dy = y - PLATFORM_CENTER_Y_PX;
            if (dx * dx + dy * dy > radius * radius) {
                continue;
            }
            uint8_t pixel = picture.buf[y * picture.width + x];
            // Siyah platform uzerinde beyaz top: 255 beyaz, esikten parlak pikseller top sayilir.
            // Esik degeri config.h icinde, kalibrasyon icin tools/get_image.py kullan.
            if (pixel >= BALL_MIN_BRIGHTNESS) {
                sum_x += x;
                sum_y += y;
                count++;
            }
        }
    }

    if (count >= BALL_MIN_PIXELS) {
        pos.x = static_cast<float>(sum_x) / count;
        pos.y = static_cast<float>(sum_y) / count;
        pos.detected = true;
        return pos;
    }

    pos.x = 0;
    pos.y = 0;
    pos.detected = false;

    return pos;
}


BallVelocity update_velocity(BallTracker &state, const BallPosition &pos, uint64_t now) {
    // No ball means no position: start over instead of treating (0, 0) as a real one.
    if (!pos.detected) {
        state = BallTracker{};
        return BallVelocity{0, 0};
    }

    const float x = pos.x;
    const float y = pos.y;

    if (!state.initialized) {
        state.prevTime = now; // First sighting: dt is 0 below, so velocity starts at 0.
        state.initialized = true;
    }
    float dt = (now - state.prevTime) * 1e-6f;

    if (dt <= 0) {
        state.prevX = x;
        state.prevY = y;
        state.vx = state.vy = 0;
        state.prevTime = now;
        return BallVelocity{0, 0};
    }

    float rawVx = (x - state.prevX) / dt;
    float rawVy = (y - state.prevY) / dt;

    // Low Pass Filter
    constexpr float filterTau =
            CAM_CAPTURE_INTERVAL_MS * 1e-3f;

    float alpha = dt / (filterTau + dt);

    state.vx += alpha * (rawVx - state.vx);
    state.vy += alpha * (rawVy - state.vy);

    state.prevX = x;
    state.prevY = y;
    state.prevTime = now;

    return BallVelocity{state.vx, state.vy};
}
