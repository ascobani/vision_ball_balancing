/*
 * Created by Ali Sinan COBANİ on 15.10.2026.
 */

#ifndef VISION_BALL_BALANCING_CONFIG_H
#define VISION_BALL_BALANCING_CONFIG_H

#ifndef DEBUG_MODE
#define DEBUG_MODE 1
#endif

// GPIO assignments
#define SERVO_1_PIN             1   // D0
#define SERVO_2_PIN             2   // D1
#define SERVO_3_PIN             4   // D3

// Servo settings
#define SERVO_COUNT             3
#define SERVO_FREQUENCY_HZ      50

// Pulse widths (microseconds)
#define SERVO_MIN_PULSE_US      500
#define SERVO_MAX_PULSE_US      2500
#define SERVO_CENTER_PULSE_US   1500

// Servo angles
#define SERVO_MIN_ANGLE         0
#define SERVO_MAX_ANGLE         180
#define SERVO_CENTER_ANGLE      90

// Camera control
#define CAM_PWDN_PIN            -1
#define CAM_RESET_PIN           -1

// Camera clock and SCCB
#define CAM_XCLK_PIN            10
#define CAM_SIOD_PIN            40
#define CAM_SIOC_PIN            39

// Camera data pins
#define CAM_Y2_PIN              15
#define CAM_Y3_PIN              17
#define CAM_Y4_PIN              18
#define CAM_Y5_PIN              16
#define CAM_Y6_PIN              14
#define CAM_Y7_PIN              12
#define CAM_Y8_PIN              11
#define CAM_Y9_PIN              48

// Camera synchronization
#define CAM_VSYNC_PIN           38
#define CAM_HREF_PIN            47
#define CAM_PCLK_PIN            13

// Camera clock and example capture interval
#define CAM_XCLK_FREQ_HZ        20000000
#define CAM_CAPTURE_INTERVAL_MS 33      // ~30 fps (1000 / 30)

// Ball detection: white ball on a black platform.
// Calibrate with tools/get_image.py; it depends on lighting and auto exposure.
#define BALL_MIN_BRIGHTNESS     140     // 0 black .. 255 white
#define BALL_MIN_PIXELS         30      // Fewer bright pixels than this is noise

// Platform in the image. Measure these in a tools/get_image.py frame once the camera is
// fixed. Everything outside this circle is ignored.
#define PLATFORM_CENTER_X_PX    160
#define PLATFORM_CENTER_Y_PX    120
#define PLATFORM_RADIUS_PX      110
#define PLATFORM_DIAMETER_MM    172.5f  // top_panel in the CAD model
// Angle that turns image directions into robot directions, see src/control/README.md.
#define CAMERA_ROTATION_DEG     0.0f

#define CONTROL_FREQUENCY_HZ    100
#define CONTROL_INTERVAL_MS     (1000 / CONTROL_FREQUENCY_HZ)

// Starting values from tools/simulator - must be tuned on the real platform
#define PID_KP                  0.04f   // degrees of tilt per mm from the centre
#define PID_KI                  0.02f   // degrees per second per mm
#define PID_KD                  0.04f  // degrees per mm/s
#define BALANCE_MAX_TILT_DEG    8.0f
#define BALANCE_MAX_TRIM_DEG    3.0f    // Limit of the integral part

// Mechanical dimensions for inverse kinematics (in millimeters & degrees)
#define SERVO_ARM_LENGTH_MM     20.0f   // Servo kolunun (horn) delikler arasi uzunlugu (mm)
#define PLATFORM_RADIUS_MM      65.0f   // Platform merkezinden servo kollarina olan yaricap (mm)
#define SERVO_MAX_TILT_DEG      15.0f   // Platformun maksimum egilme acisi (derece)
#define SERVO_MIN_SAFE_ANGLE    30.0f   // Mekanik zorlanmayi onlemek icin alt aci siniri
#define SERVO_MAX_SAFE_ANGLE    150.0f  // Mekanik zorlanmayi onlemek icin ust aci siniri

#endif // VISION_BALL_BALANCING_CONFIG_H
