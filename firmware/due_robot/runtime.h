#pragma once
// =====================================================================
//  runtime.h - konfigurasi yang bisa diubah dari UI + pemotongan ke batas mutlak
// =====================================================================
#include "config.h"
#include "protocol.h"
#include "kinematics.h"

static RuntimeConfig g_cfg;
static bool g_cfgFromJetson = false;

static void cfgDefaults() {
  const uint8_t m[4] = DEFAULT_MAP;
  g_cfg.invert_motor = DEFAULT_INVERT_MOTOR;
  g_cfg.invert_enc   = DEFAULT_INVERT_ENC;
  for (uint8_t i = 0; i < 4; i++) g_cfg.map[i] = m[i];
  g_cfg.kp = DEFAULT_KP; g_cfg.ki = DEFAULT_KI; g_cfg.kd = DEFAULT_KD;
  g_cfg.max_vx = DEFAULT_MAX_VX; g_cfg.max_vy = DEFAULT_MAX_VY; g_cfg.max_wz = DEFAULT_MAX_WZ;
  g_cfg.accel_lin = DEFAULT_ACCEL_LIN; g_cfg.accel_ang = DEFAULT_ACCEL_ANG;
  g_cfg.test_pwm_max = DEFAULT_TEST_PWM;
  g_cfg.arm_speed_pct = DEFAULT_ARM_SPEED_PCT;
  g_cfg.arm_torque_pct = DEFAULT_ARM_TORQUE_PCT;
}

static bool clampF(float& v, float lo, float hi) {
  if (!(v >= lo)) { v = lo; return true; }
  if (v > hi) { v = hi; return true; }
  return false;
}
static bool clampU8(uint8_t& v, uint8_t lo, uint8_t hi) {
  if (v < lo) { v = lo; return true; }
  if (v > hi) { v = hi; return true; }
  return false;
}

// Mengembalikan 0 = ok, 1 = ada nilai yang dipotong ke batas mutlak, 2 = ditolak (pemetaan tidak valid)
static uint8_t cfgSanitize(RuntimeConfig& c) {
  bool seen[4] = {false, false, false, false};
  for (uint8_t i = 0; i < 4; i++) {
    if (c.map[i] > 3 || seen[c.map[i]]) return 2;
    seen[c.map[i]] = true;
  }
  bool cl = false;
  c.invert_motor &= 0x0F;
  c.invert_enc &= 0x0F;
  cl |= clampF(c.kp, 0.0f, 200.0f);
  cl |= clampF(c.ki, 0.0f, 500.0f);
  cl |= clampF(c.kd, 0.0f, 50.0f);
  cl |= clampF(c.max_vx, 0.0f, HARD_MAX_VX);
  cl |= clampF(c.max_vy, 0.0f, HARD_MAX_VY);
  cl |= clampF(c.max_wz, 0.0f, HARD_MAX_WZ);
  cl |= clampF(c.accel_lin, 0.05f, HARD_MAX_ACCEL_LIN);
  cl |= clampF(c.accel_ang, 0.05f, HARD_MAX_ACCEL_ANG);
  cl |= clampU8(c.test_pwm_max, 0, HARD_MAX_TEST_PWM);
  cl |= clampU8(c.arm_speed_pct, 1, HARD_MAX_ARM_SPEED_PCT);
  cl |= clampU8(c.arm_torque_pct, 0, HARD_MAX_ARM_TORQUE_PCT);
  return cl ? 1 : 0;
}
