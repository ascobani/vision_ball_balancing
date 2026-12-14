#include <cmath>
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
        sleep(1);
        esp_restart();
    }

    LOG_INFO("Camera ready");

    BallTracker tracker;
    Balancer balancer;

    // l: düz dur, x: direğe eğ, c: daire, b: dengele
    char mode = 'b';
    if (servo_init() != ESP_OK) {
        LOG_ERROR("Servo initialization failed");
        mode = 0;
    }

    int exposure = CAMERA_EXPOSURE;

    for (;;) {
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
        } else if (mode == 'c') {
            const float turn = (now % 3000000) * 1e-6f / 3 * 2 * static_cast<float>(M_PI);
            tilt = {BALANCE_MAX_TILT_DEG * cosf(turn), BALANCE_MAX_TILT_DEG * sinf(turn)};
        } else if (mode == 'b') {
            tilt = balance_step(balancer, pos, velocity, now);
        }
        if (mode != 0) {
            servo_set_platform_tilt(tilt.x, tilt.y);
        }
        LOG_INFO("Ball: %d at %.1f %.1f  Velocity: vX:%.2f vY:%.2f  Tilt: %.2f %.2f",
                 pos.detected, pos.x, pos.y, velocity.x, velocity.y, tilt.x, tilt.y);

        char command = 0;
        read(STDIN_FILENO, &command, 1);
        if (command == 'p') {
            dump_picture(*picture);
        }
        release_picture(picture);

        if (command == 's') {
            servo_test();
        } else if (command == 'l' || command == 'x' || command == 'c' || command == 'b') {
            if (mode == 0 && servo_init() != ESP_OK) {
                LOG_ERROR("Servo initialization failed");
                continue;
            }
            mode = command;
            balancer.trimX = balancer.trimY = 0;
            balancer.prevTime = 0;
        } else if (command >= '1' && command <= '6') {
            // 1-6: kp, ki, kd azalt/artır
            float *gains[] = {&balancer.kp, &balancer.ki, &balancer.kd};
            *gains[(command - '1') / 2] *= (command - '0') % 2 ? 0.9f : 1.1f;
            LOG_WARN("Gains: kp %.4f ki %.4f kd %.4f", balancer.kp, balancer.ki, balancer.kd);
        } else if (command == '7' || command == '8') {
            // 7/8: pozlama
            exposure = command == '7' ? exposure * 4 / 5 : exposure * 5 / 4;
            set_camera_exposure(exposure);
        } else if (command == 'q' || command == 'w' || command == 'e') {
            // q/w/e: kolu kaldır, Q/W/E: indir
            servo_trim(command == 'q' ? 0 : command == 'w' ? 1 : 2, 1);
        } else if (command == 'Q' || command == 'W' || command == 'E') {
            servo_trim(command == 'Q' ? 0 : command == 'W' ? 1 : 2, -1);
        }
    }
}
