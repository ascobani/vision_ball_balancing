#include "balance.hpp"

#include <algorithm>
#include <cmath>

// piksel -> mm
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

    // integral
    state.trimX = std::clamp(state.trimX - state.ki * x * dt, -BALANCE_MAX_TRIM_DEG, BALANCE_MAX_TRIM_DEG);
    state.trimY = std::clamp(state.trimY - state.ki * y * dt, -BALANCE_MAX_TRIM_DEG, BALANCE_MAX_TRIM_DEG);

    // PID
    Tilt tilt{state.trimX - state.kp * x - state.kd * vx, state.trimY - state.kp * y - state.kd * vy};
    // takılan topu iter
    const float distance = std::hypot(x, y);
    if (distance > STUCK_DISTANCE_MM && std::hypot(vx, vy) < STUCK_SPEED_MM_S) {
        tilt.x -= STUCK_EXTRA_TILT_DEG * x / distance;
        tilt.y -= STUCK_EXTRA_TILT_DEG * y / distance;
    }
    // eğim sınırı
    const float size = std::hypot(tilt.x, tilt.y);
    if (size > BALANCE_MAX_TILT_DEG) {
        tilt.x *= BALANCE_MAX_TILT_DEG / size;
        tilt.y *= BALANCE_MAX_TILT_DEG / size;
    }
    return tilt;
}
