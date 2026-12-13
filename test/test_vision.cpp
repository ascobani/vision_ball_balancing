// Host check, no board needed:
//   c++ -std=c++17 -Itest/stubs -Isrc/common -Isrc/vision test/test_vision.cpp src/vision/vision.cpp -o /tmp/test_vision && /tmp/test_vision
#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "config.h"
#include "vision.hpp"

int main() {
    constexpr int W = 320, H = 240;
    std::vector<uint8_t> px(W * H, 255); // white desk all around
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            if (std::hypot(x - PLATFORM_CENTER_X_PX, y - PLATFORM_CENTER_Y_PX) <= PLATFORM_RADIUS_PX)
                px[y * W + x] = 40; // black platform, lifted a bit by auto exposure
    const camera_fb_t frame{px.data(), px.size(), W, H};

    assert(!process_picture(frame).detected); // empty platform

    px[120 * W + 160] = 255; // a single hot pixel is not a ball
    assert(!process_picture(frame).detected);
    px[120 * W + 160] = 40;

    // 20 x 20 white ball covering x 100..119, y 60..79: centre is 109.5, 69.5
    for (int y = 60; y < 80; y++)
        for (int x = 100; x < 120; x++) px[y * W + x] = 240;
    const BallPosition pos = process_picture(frame);
    assert(pos.detected);
    assert(std::fabs(pos.x - 109.5f) < 0.01f);
    assert(std::fabs(pos.y - 69.5f) < 0.01f);

    // Velocity: the ball sits still at (160, 120), is lost, then returns at (200, 120).
    // None of that is real motion, so no frame may report any.
    BallTracker tracker;
    uint64_t now = 5000000; // the first frame arrives 5 s after boot
    const auto step = [&](BallPosition p) { return update_velocity(tracker, p, now += 33000); };
    const auto still = [](BallVelocity v) { return v.x == 0 && v.y == 0; };
    assert(still(step({160, 120, true})));
    assert(still(step({160, 120, true})));
    assert(still(step({0, 0, false})));
    assert(still(step({200, 120, true})));
    assert(step({203, 120, true}).x > 0); // real motion still registers

    puts("vision ok");
}
