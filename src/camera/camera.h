#ifndef VISION_BALL_BALANCING_CAMERA_H
#define VISION_BALL_BALANCING_CAMERA_H

#include "esp_err.h"
#include "esp_camera.h"

esp_err_t init_camera(void);

[[nodiscard]] camera_fb_t *capture_picture(void);

void release_picture(camera_fb_t *picture);

void set_camera_exposure(int exposure);

void dump_picture(const camera_fb_t &picture);

#endif
