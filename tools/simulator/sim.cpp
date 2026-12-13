// Simulated hardware around the real firmware code: vision.cpp, balance.cpp, servo.cpp and
// ik_3rrs.h are compiled in unchanged. Built two ways by build.sh: as the browser simulator,
// and as a command line check that runs every scenario below.
#include <algorithm>
#include <cmath>
#include <cstdint>

#include "balance.hpp"
#include "driver/ledc.h"
#include "ik_3rrs.h"
#include "servo.h"
#include "vision.hpp"

namespace {
constexpr int W = 320, H = 240;
constexpr float DEG = static_cast<float>(M_PI) / 180;
constexpr float PLATFORM_R = PLATFORM_DIAMETER_MM / 2;
constexpr float BALL_R = 20;          // 40 mm table tennis ball
constexpr float TOP_ABOVE_JOINTS = 21; // CAD: joints at 82 mm, platform surface at 103 mm
constexpr float CAMERA_Z = 103 + 245; // CAD: camera 245 mm above the platform
constexpr float FOCAL_PX = PLATFORM_RADIUS_PX * 245 / PLATFORM_R;

enum Option { FRAME_MS, LOST_SHARE, PLAY_DEG, TABLE_TILT, ARM_ERROR, DESK, CAMERA_TURN, GRAVITY_SHARE, SERVO_TAU, EXTRA_DELAY, OPTIONS };
constexpr float DEFAULTS[OPTIONS] = {
    45,    // ms between camera frames
    0.02f, // share of frames lost
    0.5f,  // degrees of play in gears and joints
    1.0f,  // degrees the table is off level
    0,     // degrees the servo arms are mounted off, see ARM_PATTERN
    255,   // brightness of the desk around the platform
    0,     // degrees the camera is turned compared to CAMERA_ROTATION_DEG
    0.6f,  // 3/5 for a hollow ball, 5/7 for a solid one
    30,    // servo response time in ms
    0,     // ms of extra delay before a command reaches the servos, up to 255
};
constexpr float ARM_PATTERN[3] = {1, -0.6f, 0.4f};
float option[OPTIONS];

uint8_t image[W * H];
struct Pose { float roll, pitch, z; };
struct World {
    int ms;
    float x, y, vx, vy;       // ball on the platform, mm
    bool held, onPlatform;
    float servo[3], arm[3];   // servo shaft angle; crank angle after gear play
    Pose pose;
    // The frame being exposed shows the world as it was when the exposure started.
    float shotX, shotY; bool shotBall; Pose shotPose;
    int processAt;
} w;

// Firmware state, as in main.cpp
BallTracker tracker;
Balancer balancer;
char mode;
BallPosition seen;
Tilt tilt;

uint32_t rng;
float chance() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (rng >> 8) / 16777216.0f; }

// Draw what the camera sees: one ray per pixel against the platform plane and the ball.
void take_picture() {
    float R[3][3];
    ik3rrs::rotm(w.shotPose.roll, w.shotPose.pitch, 0, R);
    const float n[3] = {R[0][2], R[1][2], R[2][2]};
    const float top[3] = {n[0] * TOP_ABOVE_JOINTS, n[1] * TOP_ABOVE_JOINTS, w.shotPose.z + n[2] * TOP_ABOVE_JOINTS};
    float b[3];
    for (int i = 0; i < 3; i++) b[i] = top[i] + R[i][0] * w.shotX + R[i][1] * w.shotY + n[i] * BALL_R;
    const float c = std::cos((option[CAMERA_TURN] + CAMERA_ROTATION_DEG) * DEG), s = std::sin((option[CAMERA_TURN] + CAMERA_ROTATION_DEG) * DEG);

    for (int v = 0; v < H; v++) {
        for (int u = 0; u < W; u++) {
            const float ix = (u - PLATFORM_CENTER_X_PX) / FOCAL_PX, iy = (v - PLATFORM_CENTER_Y_PX) / FOCAL_PX;
            const float d[3] = {c * ix + s * iy, s * ix - c * iy, -1};
            float light = option[DESK];
            const float t = ((top[2] - CAMERA_Z) * n[2] + top[0] * n[0] + top[1] * n[1]) / (d[0] * n[0] + d[1] * n[1] + d[2] * n[2]);
            const float px = d[0] * t - top[0], py = d[1] * t - top[1], pz = CAMERA_Z + d[2] * t - top[2];
            if (px * px + py * py + pz * pz < PLATFORM_R * PLATFORM_R) light = 45;
            if (w.shotBall) {
                const float oz = CAMERA_Z - b[2];
                const float A = d[0] * d[0] + d[1] * d[1] + 1, B = -(d[0] * b[0] + d[1] * b[1]) - oz;
                const float C = b[0] * b[0] + b[1] * b[1] + oz * oz - BALL_R * BALL_R, D = B * B - A * C;
                if (D > 0) {
                    const float hit = (-B - std::sqrt(D)) / A;
                    // Lamp from the upper left, so one side of the ball is darker, as in the real frames.
                    const float nx = (d[0] * hit - b[0]) / BALL_R, ny = (d[1] * hit - b[1]) / BALL_R, nz = (oz - hit) / BALL_R;
                    light = 95 + 160 * std::max(0.0f, -0.45f * nx + 0.35f * ny + 0.82f * nz);
                }
            }
            image[v * W + u] = static_cast<uint8_t>(std::clamp(light + (chance() - 0.5f) * 12, 0.0f, 255.0f));
        }
    }
}

// The body of the loop in main.cpp.
void firmware_loop() {
    const camera_fb_t picture{image, sizeof image, W, H};
    const BallPosition pos = process_picture(picture);
    const uint64_t now = 1000000ull + w.ms * 1000ull;
    const BallVelocity velocity = update_velocity(tracker, pos, now);
    tilt = {0, 0};
    if (mode == 'x') tilt.x = 4;
    else if (mode == 'b') tilt = balance_step(balancer, pos, velocity, now);
    if (mode != 0) servo_set_platform_tilt(tilt.x, tilt.y);
    seen = pos;
}

// Platform pose for the current crank angles: Newton on the firmware's inverse kinematics.
void solve_pose() {
    for (int i = 0; i < 4; i++) {
        float phi[3], f[3], J[3][3], step[3];
        if (!ik3rrs::crankAngles(w.pose.roll, w.pose.pitch, phi, w.pose.z)) return;
        for (int k = 0; k < 3; k++) f[k] = w.arm[k] - phi[k];
        if (std::fabs(f[0]) + std::fabs(f[1]) + std::fabs(f[2]) < 0.005f) return;
        for (int j = 0; j < 3; j++) {
            constexpr float STEP = 0.05f;
            Pose p = w.pose;
            (j == 0 ? p.roll : j == 1 ? p.pitch : p.z) += STEP;
            float moved[3];
            if (!ik3rrs::crankAngles(p.roll, p.pitch, moved, p.z)) return;
            for (int k = 0; k < 3; k++) J[k][j] = (moved[k] - phi[k]) / STEP;
        }
        if (!ik3rrs::solve3(J, f, step)) return;
        w.pose.roll += step[0]; w.pose.pitch += step[1]; w.pose.z += step[2];
    }
}

void step_ms() {
    constexpr float DT = 0.001f;
    w.ms++;

    if (w.ms % static_cast<int>(option[FRAME_MS]) == 0) {
        if (chance() >= option[LOST_SHARE]) {
            take_picture();
            w.processAt = w.ms + 12; // measured on the board
        }
        w.shotX = w.x; w.shotY = w.y; w.shotBall = w.onPlatform; w.shotPose = w.pose;
    }
    if (w.ms == w.processAt) firmware_loop();

    for (int k = 0; k < 3; k++) {
        static float target[3];
        static uint32_t sent[3][256];
        sent[k][w.ms & 255] = stub_duty[LEDC_CHANNEL_1 + k];
        const uint32_t duty = sent[k][(w.ms - static_cast<int>(option[EXTRA_DELAY])) & 255];
        if (w.ms % 20 == 0 && duty != 0) target[k] = (duty * 20000.0f / 16384 - 500) * 180 / 2000; // next 50 Hz pulse
        if (duty == 0) target[k] = w.servo[k];
        const float error = target[k] - w.servo[k];
        if (std::fabs(error) > 0.2f) // MG90S: 5 us dead band, 0.1 s per 60 degrees
            w.servo[k] += std::clamp(error * 1000 / option[SERVO_TAU], -600.0f, 600.0f) * DT;
        const float crank = ik3rrs::PHI_NEUTRAL + w.servo[k] - 90 + option[ARM_ERROR] * ARM_PATTERN[k];
        w.arm[k] = std::clamp(w.arm[k], crank - option[PLAY_DEG] / 2, crank + option[PLAY_DEG] / 2);
    }
    solve_pose();

    if (w.onPlatform && !w.held) {
        const float roll = (w.pose.roll - option[TABLE_TILT] * 0.6f) * DEG, pitch = (w.pose.pitch + option[TABLE_TILT] * 0.8f) * DEG;
        const float g = 9810 * option[GRAVITY_SHARE];
        w.vx += g * std::sin(pitch) * DT;
        w.vy -= g * std::cos(pitch) * std::sin(roll) * DT;
        const float speed = std::hypot(w.vx, w.vy), drag = 0.004f * g * DT; // rolling resistance
        const float keep = speed > drag ? 1 - drag / speed : 0;
        w.vx *= keep; w.vy *= keep;
        w.x += w.vx * DT; w.y += w.vy * DT;
        if (std::hypot(w.x, w.y) > PLATFORM_R) w.onPlatform = false;
    }
}
} // namespace

#define EXPORT extern "C" __attribute__((used, visibility("default")))

EXPORT void sim_key(char key) {
    if (key == 'l' || key == 'x' || key == 'b') {
        if (mode == 0) servo_init();
        mode = key;
        balancer.trimX = balancer.trimY = 0;
        balancer.prevTime = 0;
        if (key != 'l') w.held = false;
    } else if (key >= '1' && key <= '6') {
        float *gains[] = {&balancer.kp, &balancer.ki, &balancer.kd};
        *gains[(key - '1') / 2] *= (key - '0') % 2 ? 0.9f : 1.1f;
    }
}
EXPORT void sim_place(float x, float y) { w.x = x; w.y = y; w.vx = w.vy = 0; w.onPlatform = true; w.held = mode == 0 || mode == 'l'; }
EXPORT void sim_flick(float vx, float vy) { if (!w.held) { w.vx += vx; w.vy += vy; } }
EXPORT void sim_option(int id, float value) { option[id] = value; }
EXPORT void sim_gains(float kp, float ki, float kd) { balancer.kp = kp; balancer.ki = ki; balancer.kd = kd; }
EXPORT void sim_reset(int seed) {
    std::copy(DEFAULTS, DEFAULTS + OPTIONS, option);
    rng = 2463534242u + seed * 7919u;
    w = {};
    w.processAt = -1;
    w.pose = w.shotPose = {0, 0, ik3rrs::Z0};
    std::fill(w.servo, w.servo + 3, 90.0f);
    std::fill(w.arm, w.arm + 3, ik3rrs::PHI_NEUTRAL);
    std::fill(stub_duty, stub_duty + 4, 0u);
    tracker = {}; balancer = {}; mode = 0; seen = {}; tilt = {};
    sim_place(45, -35);
}
EXPORT void sim_step(int ms) { while (ms-- > 0) step_ms(); }
EXPORT const uint8_t *sim_image() { return image; }
EXPORT const float *sim_state() {
    static float s[26];
    const float v[] = {w.ms / 1000.0f, w.x, w.y, w.vx, w.vy, float(w.onPlatform), float(w.held), w.pose.roll, w.pose.pitch, w.pose.z,
                       w.servo[0], w.servo[1], w.servo[2], w.arm[0], w.arm[1], w.arm[2], float(seen.detected), seen.x, seen.y,
                       tilt.x, tilt.y, balancer.kp, balancer.ki, balancer.kd, float(mode), 0};
    std::copy(v, v + 26, s);
    return s;
}

#ifndef __wasm__
#include <cstdio>
#include <vector>

struct Case { const char *name; std::vector<std::pair<int, float>> set; bool mustBalance; };
const Case CASES[] = {
    {"as designed", {}, true},
    {"table 3 degrees off level", {{TABLE_TILT, 3}}, true},
    {"arms mounted 4 degrees off", {{ARM_ERROR, 4}}, true},
    {"loose joints (1.5 degrees)", {{PLAY_DEG, 1.5f}}, true},
    {"slow servos", {{SERVO_TAU, 80}}, true},
    {"solid ball", {{GRAVITY_SHARE, 5.0f / 7}}, true},
    {"11 fps camera", {{FRAME_MS, 90}}, true},
    {"60 ms more delay than expected", {{EXTRA_DELAY, 60}}, true},
    {"30% of frames lost", {{LOST_SHARE, 0.3f}}, true},
    {"dark desk", {{DESK, 60}}, true},
    {"camera turned 90 degrees", {{CAMERA_TURN, 90}}, false}, // must fail: proves the direction matters
};

// RMS distance from the centre over the last 5 s of 20 s, worst of several runs. 999 = fell off.
float settled(const Case &c, const float *gains) {
    float worst = 0;
    for (int seed = 1; seed <= 4; seed++) {
        sim_reset(seed);
        for (const auto &o : c.set) sim_option(o.first, o.second);
        if (gains) sim_gains(gains[0], gains[1], gains[2]);
        sim_key('l'); sim_step(1000); sim_key('b');
        float sum = 0;
        for (int ms = 0; ms < 20000; ms++) {
            if (ms == 9000) sim_flick(100, 60);
            sim_step(1);
            if (ms >= 15000) sum += w.x * w.x + w.y * w.y;
            if (!w.onPlatform) return 999;
        }
        worst = std::max(worst, std::sqrt(sum / 5000));
    }
    return worst;
}

int main(int argc, char **argv) {
    if (argc > 1 && argv[1][0] == 'd') { // "delay": how much extra delay it survives
        for (int extra = 0; extra <= 200; extra += 20) {
            const float s = settled({"", {{EXTRA_DELAY, float(extra)}}, true}, nullptr);
            if (s == 999) printf("+%3d ms: ball falls off\n", extra);
            else printf("+%3d ms: stays within %.1f mm\n", extra, s);
        }
        return 0;
    }
    if (argc > 1) { // "gains": search for the best ones
        struct Row { float worst, normal, g[3]; };
        std::vector<Row> rows;
        for (float kp : {0.02f, 0.03f, 0.04f, 0.05f, 0.06f, 0.07f})
            for (float ki : {0.01f, 0.02f, 0.03f, 0.04f})
                for (float kd : {0.02f, 0.025f, 0.03f, 0.035f, 0.04f, 0.045f, 0.05f, 0.06f}) {
                    Row r{0, 0, {kp, ki, kd}};
                    for (const Case &c : CASES) {
                        if (!c.mustBalance || r.worst == 999) continue;
                        const float s = settled(c, r.g);
                        if (&c == CASES) r.normal = s;
                        r.worst = std::max(r.worst, s);
                    }
                    rows.push_back(r);
                }
        std::sort(rows.begin(), rows.end(), [](const Row &a, const Row &b) { return a.worst < b.worst; });
        for (int i = 0; i < 10; i++) printf("worst case %.1f mm, as designed %.1f mm: kp %.3f ki %.3f kd %.3f\n", rows[i].worst, rows[i].normal, rows[i].g[0], rows[i].g[1], rows[i].g[2]);
        return 0;
    }
    bool ok = true;
    for (const Case &c : CASES) {
        const float s = settled(c, nullptr);
        const bool good = c.mustBalance ? s < 20 : s == 999;
        ok &= good;
        if (s == 999) printf("%-30s ball falls off%s\n", c.name, c.mustBalance ? "   <-- PROBLEM" : " (expected)");
        else printf("%-30s stays within %.1f mm of the centre%s\n", c.name, s, good ? "" : "   <-- PROBLEM");
    }
    puts(ok ? "simulation ok" : "simulation FAILED");
    return ok ? 0 : 1;
}
#endif
