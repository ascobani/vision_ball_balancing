#include "vision.hpp"

#include <algorithm>
#include <cmath>

PlatformCenter platformCenter;

// siyah dairenin kenarı: içi koyu, dışı açık
bool find_platform(const camera_fb_t &picture) {
    constexpr int POINTS = 72;
    constexpr int EDGE = 2;

    int bestScore = 0;
    int bestCount = 0;
    PlatformCenter best;

    for (int r = PLATFORM_RADIUS_PX - 3; r <= PLATFORM_RADIUS_PX + 3; r++) {
        int inX[POINTS], inY[POINTS], outX[POINTS], outY[POINTS];
        for (int i = 0; i < POINTS; i++) {
            const float angle = 2 * static_cast<float>(M_PI) * i / POINTS;
            inX[i] = std::lround((r - EDGE) * std::cos(angle));
            inY[i] = std::lround((r - EDGE) * std::sin(angle));
            outX[i] = std::lround((r + EDGE) * std::cos(angle));
            outY[i] = std::lround((r + EDGE) * std::sin(angle));
        }

        const int margin = r + EDGE;
        for (int y = std::max(margin, PLATFORM_CENTER_Y_PX - PLATFORM_SEARCH_PX);
             y <= std::min<int>(picture.height - 1 - margin, PLATFORM_CENTER_Y_PX + PLATFORM_SEARCH_PX); y++) {
            for (int x = std::max(margin, PLATFORM_CENTER_X_PX - PLATFORM_SEARCH_PX);
                 x <= std::min<int>(picture.width - 1 - margin, PLATFORM_CENTER_X_PX + PLATFORM_SEARCH_PX); x++) {
                int score = 0;
                int count = 0;
                for (int i = 0; i < POINTS; i++) {
                    const int in = picture.buf[(y + inY[i]) * picture.width + x + inX[i]];
                    const int out = picture.buf[(y + outY[i]) * picture.width + x + outX[i]];
                    const int step = std::clamp(out - in, 0, 40);
                    score += step;
                    count += step >= 10;
                }
                if (score > bestScore) {
                    bestScore = score;
                    bestCount = count;
                    best.x = x;
                    best.y = y;
                }
            }
        }
    }

    if (bestCount < POINTS / 2) {
        return false;
    }
    platformCenter = best;
    return true;
}

BallPosition process_picture(const camera_fb_t &picture) {
    BallPosition pos{};

    uint64_t sum_x = 0;
    uint64_t sum_y = 0;
    uint32_t count = 0;

    constexpr int radius = PLATFORM_RADIUS_PX - 5;

    for (int y = 0; y < picture.height; y++) {
        for (int x = 0; x < picture.width; x++) {
            // platform dışını atla
            const int dx = x - platformCenter.x;
            const int dy = y - platformCenter.y;
            if (dx * dx + dy * dy > radius * radius) {
                continue;
            }
            uint8_t pixel = picture.buf[y * picture.width + x];
            // parlak piksel = top
            if (pixel >= BALL_MIN_BRIGHTNESS) {
                sum_x += x;
                sum_y += y;
                count++;
            }
        }
    }

    if (count >= BALL_MIN_PIXELS) {
        // ağırlık merkezi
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
    if (!pos.detected) {
        state = BallTracker{};
        return BallVelocity{0, 0};
    }

    const float x = pos.x;
    const float y = pos.y;

    if (!state.initialized) {
        state.prevTime = now;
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

    // low pass filter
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
