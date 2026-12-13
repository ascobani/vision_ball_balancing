#include <unistd.h>

#include "esp_system.h"
#include "esp_timer.h"

#include "balance.hpp"
#include "camera.h"
#include "config.h"
#include "logger.h"
#include "servo.h"
#include "vision/vision.hpp"

extern "C" void app_main(void) {
    LOG_INFO("Starting vision ball balancing (ESP-IDF %s)", esp_get_idf_version());

    const esp_err_t cameraError = init_camera();
    if (cameraError != ESP_OK) {
        LOG_ERROR("Camera initialization failed: %s (0x%x)",
                  esp_err_to_name(cameraError), static_cast<unsigned int>(cameraError));
        return;
    }

    LOG_INFO("Camera ready");

    BallTracker tracker;
    Balancer balancer;

    // Set from the console: 0 servos untouched, 'l' level, 'x' tilt toward the pole, 'b' balance.
    char mode = 0;

    for (;;) {
        // No delay in this loop: capture_picture() sleeps until the camera has a new frame.
        camera_fb_t *picture = capture_picture();
        if (picture == nullptr) {
            continue;
        }

        const BallPosition pos = process_picture(*picture);
        const uint64_t now = esp_timer_get_time();
        const BallVelocity velocity = update_velocity(tracker, pos, now);

        Tilt tilt{0, 0};
        if (mode == 'x') {
            tilt.x = 4;
        } else if (mode == 'b') {
            tilt = balance_step(balancer, pos, velocity, now);
        }
        if (mode != 0) {
            servo_set_platform_tilt(tilt.x, tilt.y);
        }
        LOG_INFO("Ball: %d at %.1f %.1f  Velocity: vX:%.2f vY:%.2f  Tilt: %.2f %.2f",
                 pos.detected, pos.x, pos.y, velocity.x, velocity.y, tilt.x, tilt.y);

        // The read does not block; command stays 0 if no key was sent.
        char command = 0;
        read(STDIN_FILENO, &command, 1);
        if (command == 'p') {
            dump_picture(*picture); // for tools/get_image.py
        }
        release_picture(picture);

        if (command == 's') {
            servo_test();
        } else if (command == 'l' || command == 'x' || command == 'b') {
            if (mode == 0 && servo_init() != ESP_OK) {
                LOG_ERROR("Servo initialization failed");
                continue;
            }
            mode = command;
            balancer.trimX = balancer.trimY = 0;
            balancer.prevTime = 0;
        } else if (command >= '1' && command <= '6') {
            // 1/2 kp, 3/4 ki, 5/6 kd: odd keys lower the gain by 10 %, even keys raise it.
            float *gains[] = {&balancer.kp, &balancer.ki, &balancer.kd};
            *gains[(command - '1') / 2] *= (command - '0') % 2 ? 0.9f : 1.1f;
            LOG_WARN("Gains: kp %.4f ki %.4f kd %.4f", balancer.kp, balancer.ki, balancer.kd);
        }
    }
}
