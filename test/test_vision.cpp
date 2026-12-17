#undef NDEBUG
#include <cassert>
#include <cmath>
#include <cstdio>
#include <vector>

#include "config.h"
#include "vision.hpp"

int main() {
    constexpr int W = 320, H = 240;
    std::vector<uint8_t> px(W * H, 255);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            if (std::hypot(x - PLATFORM_CENTER_X_PX, y - PLATFORM_CENTER_Y_PX) <= PLATFORM_RADIUS_PX)
                px[y * W + x] = 40;
    const camera_fb_t frame{px.data(), px.size(), W, H};

    // kayan platform bulunur, boş görüntüde eski merkez kalır
    std::vector<uint8_t> moved(W * H, 150);
    const camera_fb_t movedFrame{moved.data(), moved.size(), W, H};
    assert(!find_platform(movedFrame));
    assert(platformCenter.x == PLATFORM_CENTER_X_PX && platformCenter.y == PLATFORM_CENTER_Y_PX);
    for (int y = 0; y < H; y++)
        for (int x = 0; x < W; x++)
            if (std::hypot(x - PLATFORM_CENTER_X_PX - 9, y - PLATFORM_CENTER_Y_PX + 12) <= PLATFORM_RADIUS_PX)
                moved[y * W + x] = 40;
    assert(find_platform(movedFrame));
    assert(std::abs(platformCenter.x - PLATFORM_CENTER_X_PX - 9) <= 1);
    assert(std::abs(platformCenter.y - PLATFORM_CENTER_Y_PX + 12) <= 1);
    platformCenter = {};

    // boş platform
    assert(!process_picture(frame).detected);

    // tek parlak piksel top değil
    px[120 * W + 160] = 255;
    assert(!process_picture(frame).detected);
    px[120 * W + 160] = 40;

    for (int y = PLATFORM_CENTER_Y_PX - 30; y < PLATFORM_CENTER_Y_PX - 10; y++)
        for (int x = PLATFORM_CENTER_X_PX - 30; x < PLATFORM_CENTER_X_PX - 10; x++) px[y * W + x] = 240;
    // beyaz top
    const BallPosition pos = process_picture(frame);
    assert(pos.detected);
    assert(std::fabs(pos.x - (PLATFORM_CENTER_X_PX - 20.5f)) < 0.01f);
    assert(std::fabs(pos.y - (PLATFORM_CENTER_Y_PX - 20.5f)) < 0.01f);

    // duran topun hızı 0
    BallTracker tracker;
    uint64_t now = 5000000;
    const auto step = [&](BallPosition p) { return update_velocity(tracker, p, now += 33000); };
    const auto still = [](BallVelocity v) { return v.x == 0 && v.y == 0; };
    assert(still(step({160, 120, true})));
    assert(still(step({160, 120, true})));
    assert(still(step({0, 0, false})));
    assert(still(step({200, 120, true})));
    assert(step({203, 120, true}).x > 0);

    puts("vision ok");
}
