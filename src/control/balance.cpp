#include "balance.hpp"

#include <algorithm>
#include <cmath>

// Image pixels to robot millimetres. Image y points down, so it is flipped first.
static void to_robot(float imageX, float imageY, float &x, float &y) {
    constexpr float MM_PER_PX = PLATFORM_DIAMETER_MM / (2.0f * PLATFORM_RADIUS_PX);
    constexpr float ROTATION = CAMERA_ROTATION_DEG * static_cast<float>(M_PI) / 180.0f;
    const float c = std::cos(ROTATION), s = std::sin(ROTATION);
    x = (c * imageX + s * imageY) * MM_PER_PX;
    y = (s * imageX - c * imageY) * MM_PER_PX;
}

Tilt balance_step(Balancer &state, const BallPosition &pos, const BallVelocity &velocity, uint64_t nowUs) {
    const float dt = state.prevTime == 0 ? 0.0f : std::min((nowUs - state.prevTime) * 1e-6f, 0.1f);
    state.prevTime = nowUs;

    if (!pos.detected) {
        return {state.trimX, state.trimY};
    }

    float x, y, vx, vy;
    to_robot(pos.x - PLATFORM_CENTER_X_PX, pos.y - PLATFORM_CENTER_Y_PX, x, y);
    to_robot(velocity.x, velocity.y, vx, vy);

    state.trimX = std::clamp(state.trimX - state.ki * x * dt, -BALANCE_MAX_TRIM_DEG, BALANCE_MAX_TRIM_DEG);
    state.trimY = std::clamp(state.trimY - state.ki * y * dt, -BALANCE_MAX_TRIM_DEG, BALANCE_MAX_TRIM_DEG);

    Tilt tilt{state.trimX - state.kp * x - state.kd * vx, state.trimY - state.kp * y - state.kd * vy};
    const float size = std::hypot(tilt.x, tilt.y);
    if (size > BALANCE_MAX_TILT_DEG) {
        tilt.x *= BALANCE_MAX_TILT_DEG / size;
        tilt.y *= BALANCE_MAX_TILT_DEG / size;
    }
    return tilt;
}
