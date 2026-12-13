// ik_3rrs.h — Ball balancer (3-RRS) ters kinematik, XIAO ESP32S3 için
// Geometri CAD modelinden alındı (Base_MG90S / Link2_MG90S / Link1 v7 / top_ring v2).
// Kullanım:
//   float a[3];
//   if (ik3rrs::servoAngles(roll_deg, pitch_deg, a)) { servoA.write(a[0]); ... }
// roll  = X ekseni etrafında eğim (derece),  pitch = Y ekseni etrafında eğim (derece)
// Servo A: +Y yönündeki kol (90°), B: 210°, C: 330° (üstten bakınca, direk +X tarafında).
#pragma once
#include <math.h>

namespace ik3rrs {

// ---- geometri (mm) ----
constexpr float SH_R = 40.0f;      // servo mili, merkezden yarıçap
constexpr float SH_Z = -9.79f;     // servo mili yüksekliği
constexpr float L1   = 45.0f;      // krank (Link2): mil -> pim
constexpr float L2   = 73.996f;    // Link1: pim -> rotil bilye merkezi
constexpr float RB   = 71.402f;    // platformdaki bilye merkezleri yarıçapı
constexpr float Z0   = 82.0f;      // nötr: bilye düzlemi yüksekliği
constexpr float PHI_NEUTRAL = 24.171f;            // nötrde krank açısı (yataydan, derece)
constexpr float PHI_MIN = -4.14f, PHI_MAX = 85.86f;  // CAD çarpışma taramasından krank sınırları

// Servo kalibrasyonu: nötrde servo komutu ve dönüş yönü (+1 / -1). Montajdan sonra ayarla.
static float SERVO_CENTER[3] = {90.0f, 90.0f, 90.0f};
static float SERVO_SIGN[3]   = {1.0f, 1.0f, 1.0f};

static const float ANG[3] = {90.0f * (float)M_PI / 180.0f, 210.0f * (float)M_PI / 180.0f, 330.0f * (float)M_PI / 180.0f};

static inline void rotm(float roll, float pitch, float yaw, float R[3][3]) {
  float r = roll * (float)M_PI / 180, p = pitch * (float)M_PI / 180, y = yaw * (float)M_PI / 180;
  float cr = cosf(r), sr = sinf(r), cp = cosf(p), sp = sinf(p), cy = cosf(y), sy = sinf(y);
  // R = Rz(yaw) * Ry(pitch) * Rx(roll)
  R[0][0] = cy * cp; R[0][1] = cy * sp * sr - sy * cr; R[0][2] = cy * sp * cr + sy * sr;
  R[1][0] = sy * cp; R[1][1] = sy * sp * sr + cy * cr; R[1][2] = sy * sp * cr - cy * sr;
  R[2][0] = -sp;     R[2][1] = cp * sr;                R[2][2] = cp * cr;
}

// bilye k'nın dünya konumu
static inline void ball(int k, float z, float roll, float pitch, float x, float y, float yaw, float B[3]) {
  float R[3][3]; rotm(roll, pitch, yaw, R);
  float bx = RB * cosf(ANG[k]), by = RB * sinf(ANG[k]);
  B[0] = R[0][0] * bx + R[0][1] * by + x;
  B[1] = R[1][0] * bx + R[1][1] * by + y;
  B[2] = R[2][0] * bx + R[2][1] * by + z;
}

// bilyenin kendi bacak düzleminden sapması (3-RRS kısıtı: 0 olmalı)
static inline void residual(float z, float roll, float pitch, const float q[3], float f[3]) {
  for (int k = 0; k < 3; k++) {
    float B[3]; ball(k, z, roll, pitch, q[0], q[1], q[2], B);
    f[k] = sinf(ANG[k]) * B[0] - cosf(ANG[k]) * B[1];      // D_k · B
  }
}

static inline bool solve3(float A[3][3], const float b[3], float x[3]) {
  float det = A[0][0] * (A[1][1] * A[2][2] - A[1][2] * A[2][1]) - A[0][1] * (A[1][0] * A[2][2] - A[1][2] * A[2][0]) + A[0][2] * (A[1][0] * A[2][1] - A[1][1] * A[2][0]);
  if (fabsf(det) < 1e-9f) return false;
  for (int c = 0; c < 3; c++) {
    float M[3][3];
    for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) M[i][j] = (j == c) ? b[i] : A[i][j];
    x[c] = (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1]) - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0]) + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0])) / det;
  }
  return true;
}

// tam çözüm: platformun parazitik x, y, yaw hareketini Newton ile bulur, krank açılarını verir
static inline bool crankAngles(float roll, float pitch, float phi[3], float z = Z0) {
  float q[3] = {0, 0, 0};
  for (int it = 0; it < 8; it++) {
    float f[3]; residual(z, roll, pitch, q, f);
    if (fabsf(f[0]) + fabsf(f[1]) + fabsf(f[2]) < 1e-4f) break;
    float J[3][3]; const float h = 1e-3f;
    for (int j = 0; j < 3; j++) {
      float qp[3] = {q[0], q[1], q[2]}; qp[j] += h; float fp[3]; residual(z, roll, pitch, qp, fp);
      for (int i = 0; i < 3; i++) J[i][j] = (fp[i] - f[i]) / h;
    }
    float dq[3], nf[3] = {-f[0], -f[1], -f[2]};
    if (!solve3(J, nf, dq)) return false;
    for (int j = 0; j < 3; j++) q[j] += dq[j];
  }
  for (int k = 0; k < 3; k++) {
    float B[3]; ball(k, z, roll, pitch, q[0], q[1], q[2], B);
    float rb = cosf(ANG[k]) * B[0] + sinf(ANG[k]) * B[1];   // radyal
    float dr = rb - SH_R, dz = B[2] - SH_Z, d = sqrtf(dr * dr + dz * dz);
    float c = (L1 * L1 + d * d - L2 * L2) / (2 * L1 * d);
    if (c > 1 || c < -1) return false;                       // erişilemez poz
    phi[k] = (atan2f(dz, dr) - acosf(c)) * 180.0f / (float)M_PI;
    if (phi[k] < PHI_MIN || phi[k] > PHI_MAX) return false;   // çarpışma sınırı
  }
  return true;
}

// servo komut açıları (0..180). false dönerse poz sınır dışı: eğimi küçült.
constexpr float MAX_TILT_DEG = 15.0f;   // simülasyonda her yönde 18.5° mümkün; 15° güvenli pay bırakır

static inline bool servoAngles(float roll, float pitch, float out[3]) {
  float m = sqrtf(roll * roll + pitch * pitch);
  if (m > MAX_TILT_DEG) { roll *= MAX_TILT_DEG / m; pitch *= MAX_TILT_DEG / m; }   // eğimi sınırla
  float phi[3];
  if (!crankAngles(roll, pitch, phi)) return false;
  for (int k = 0; k < 3; k++) {
    float a = SERVO_CENTER[k] + SERVO_SIGN[k] * (phi[k] - PHI_NEUTRAL);
    if (a < 0 || a > 180) return false;
    out[k] = a;
  }
  return true;
}

}  // namespace ik3rrs
