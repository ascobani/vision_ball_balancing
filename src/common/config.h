#ifndef VISION_BALL_BALANCING_CONFIG_H
#define VISION_BALL_BALANCING_CONFIG_H

#ifndef DEBUG_MODE
#define DEBUG_MODE 1
#endif

// servo
#define SERVO_1_PIN             1
#define SERVO_2_PIN             2
#define SERVO_3_PIN             4

#define SERVO_COUNT             3
#define SERVO_FREQUENCY_HZ      50

#define SERVO_MIN_PULSE_US      500
#define SERVO_MAX_PULSE_US      2500
#define SERVO_CENTER_PULSE_US   1500

#define SERVO_MIN_ANGLE         0
#define SERVO_MAX_ANGLE         180
#define SERVO_CENTER_ANGLE      90

// kamera
#define CAM_PWDN_PIN            -1
#define CAM_RESET_PIN           -1

#define CAM_XCLK_PIN            10
#define CAM_SIOD_PIN            40
#define CAM_SIOC_PIN            39

#define CAM_Y2_PIN              15
#define CAM_Y3_PIN              17
#define CAM_Y4_PIN              18
#define CAM_Y5_PIN              16
#define CAM_Y6_PIN              14
#define CAM_Y7_PIN              12
#define CAM_Y8_PIN              11
#define CAM_Y9_PIN              48

#define CAM_VSYNC_PIN           38
#define CAM_HREF_PIN            47
#define CAM_PCLK_PIN            13

#define CAM_XCLK_FREQ_HZ        20000000
#define CAM_CAPTURE_INTERVAL_MS 33

// top: ışık değişirse ayarla
#define CAMERA_EXPOSURE         544
#define BALL_MIN_BRIGHTNESS     110
#define BALL_MIN_PIXELS         30

// platform: merkez açılışta bulunur, bulunamazsa bu değerler
#define PLATFORM_CENTER_X_PX    152
#define PLATFORM_CENTER_Y_PX    108
#define PLATFORM_SEARCH_PX      20
#define PLATFORM_RADIUS_PX      65
#define PLATFORM_DIAMETER_MM    172.5f
#define CAMERA_ROTATION_DEG     90.0f

#define CONTROL_FREQUENCY_HZ    100
#define CONTROL_INTERVAL_MS     (1000 / CONTROL_FREQUENCY_HZ)

// PID (derece, mm, s)
#define PID_KP                  0.04f
#define PID_KI                  0.02f
#define PID_KD                  0.04f
// takılan top
#define STUCK_EXTRA_TILT_DEG    2.0f
#define STUCK_DISTANCE_MM       8.0f
#define STUCK_SPEED_MM_S        15.0f
#define BALANCE_MAX_TILT_DEG    8.0f
#define BALANCE_MAX_TRIM_DEG    3.0f

// mekanik
#define SERVO_ARM_LENGTH_MM     20.0f
#define PLATFORM_RADIUS_MM      65.0f
#define SERVO_MAX_TILT_DEG      15.0f
#define SERVO_MIN_SAFE_ANGLE    30.0f
#define SERVO_MAX_SAFE_ANGLE    150.0f

#endif
