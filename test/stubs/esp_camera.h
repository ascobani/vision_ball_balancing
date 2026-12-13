// Host-only stand-in: just the camera_fb_t fields vision.cpp uses.
#pragma once
#include <cstddef>
#include <cstdint>

struct camera_fb_t {
    uint8_t *buf;
    size_t len;
    size_t width;
    size_t height;
};
