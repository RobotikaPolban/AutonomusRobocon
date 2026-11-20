#pragma once
// =====================================================================
//  kinematics.h - kinematika mekanum + IK planar lengan (tanpa Arduino)
// =====================================================================
#include <math.h>

#define K_PI      3.14159265358979f
#define K_DEG2RAD (K_PI / 180.0f)
#define K_RAD2DEG (180.0f / K_PI)

static inline float kClamp(float v, float lo, float hi) {
  if (!(v >= lo)) return lo;      // NaN ikut ke lo
  if (v > hi) return hi;
  return v;
}

static inline bool kFinite(float v) { return (v == v) && ((v - v) == 0.0f); }

// Roda logis: 0 FL, 1 FR, 2 RL, 3 RR.  vx maju, vy kiri, wz CCW.  L = lx + ly.
// Keluaran: kecepatan sudut tiap roda (rad/s), positif = roda mendorong robot maju.
static inline void mecanumIK(float vx, float vy, float wz, float r, float L, float w[4]) {
  w[0] = (vx - vy - L * wz) / r;
  w[1] = (vx + vy + L * wz) / r;
  w[2] = (vx + vy - L * wz) / r;
  w[3] = (vx - vy + L * wz) / r;
}

static inline void mecanumFK(const float w[4], float r, float L, float* vx, float* vy, float* wz) {
  *vx = r * 0.25f * ( w[0] + w[1] + w[2] + w[3]);
  *vy = r * 0.25f * (-w[0] + w[1] + w[2] - w[3]);
  *wz = r * 0.25f / L * (-w[0] + w[1] - w[2] + w[3]);
}

static inline float kRamp(float cur, float target, float maxStep) {
  float d = target - cur;
  if (d > maxStep) return cur + maxStep;
  if (d < -maxStep) return cur - maxStep;
  return target;
}

static inline float kWrap180(float deg) {
  while (deg > 180.0f) deg -= 360.0f;
  while (deg < -180.0f) deg += 360.0f;
  return deg;
}

// IK planar 3 link. (x,z) = ujung alat relatif bahu (mm), phiDeg = pitch alat dari horizontal.
// out[0..2] = theta1 (bahu, absolut dari horizontal), theta2 (siku, relatif), theta3 (pergelangan, relatif) dalam derajat.
// Mengembalikan false bila di luar jangkauan.
static inline bool armPlanarIK(float x, float z, float phiDeg, float L1, float L2, float L3,
                               bool elbowUp, float out[3]) {
  if (!kFinite(x) || !kFinite(z) || !kFinite(phiDeg)) return false;
  float phi = phiDeg * K_DEG2RAD;
  float wx = x - L3 * cosf(phi);
  float wz = z - L3 * sinf(phi);
  float D = (wx * wx + wz * wz - L1 * L1 - L2 * L2) / (2.0f * L1 * L2);
  if (D > 1.0f && D < 1.0001f) D = 1.0f;
  if (D < -1.0f && D > -1.0001f) D = -1.0f;
  if (!(D >= -1.0f && D <= 1.0f)) return false;
  float s = sqrtf(1.0f - D * D);
  if (elbowUp) s = -s;
  float th2 = atan2f(s, D);
  float th1 = atan2f(wz, wx) - atan2f(L2 * sinf(th2), L1 + L2 * cosf(th2));
  float th3 = phi - th1 - th2;
  out[0] = kWrap180(th1 * K_RAD2DEG);
  out[1] = kWrap180(th2 * K_RAD2DEG);
  out[2] = kWrap180(th3 * K_RAD2DEG);
  return true;
}
