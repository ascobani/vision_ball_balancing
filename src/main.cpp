#include <unistd.h>

#include "esp_system.h"
#include "esp_timer.h"

#include "control/balance.hpp"
#include "camera.h"
#include "logger.h"
#include "servo.h"
#include "vision/vision.hpp"

extern "C" void app_main(void) {
    LOG_INFO("Starting vision ball balancing (ESP-IDF %s)", esp_get_idf_version());

    const esp_err_t cameraError = init_camera();
    if (cameraError != ESP_OK) {
        LOG_ERROR("Camera initialization failed: %s (0x%x)",
                  esp_err_to_name(cameraError), static_cast<unsigned int>(cameraError));
        sleep(1);
        esp_restart();
    }

    LOG_INFO("Camera ready");

    BallTracker tracker;
    Balancer balancer;

    if (servo_init() != ESP_OK) {
        LOG_ERROR("Servo initialization failed");
        sleep(1);
        esp_restart();
    }

    // platform düz dursun
    servo_set_platform_tilt(0, 0);
    sleep(2);
    for (int i = 0; i < 3; i++) {
        release_picture(capture_picture());
    }
    if (camera_fb_t *picture = capture_picture()) {
        const bool found = find_platform(*picture);
        LOG_WARN("Platform %s: %d %d", found ? "found" : "not found", platformCenter.x, platformCenter.y);
        release_picture(picture);
    }

    for (;;) {
        camera_fb_t *picture = capture_picture();
        if (picture == nullptr) {
            continue;
        }

        const BallPosition pos = process_picture(*picture);
        const uint64_t now = esp_timer_get_time();
        const BallVelocity velocity = update_velocity(tracker, pos, now);

        const Tilt tilt = balance_step(balancer, pos, velocity, now);
        servo_set_platform_tilt(tilt.x, tilt.y);
        LOG_INFO("Ball: %d at %.1f %.1f  Velocity: vX:%.2f vY:%.2f  Tilt: %.2f %.2f",
                 pos.detected, pos.x, pos.y, velocity.x, velocity.y, tilt.x, tilt.y);

        char command = 0;
        read(STDIN_FILENO, &command, 1);
        if (command == 'p') {
            dump_picture(*picture);
        }
        release_picture(picture);
    }
}
