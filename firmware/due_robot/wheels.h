#pragma once
// =====================================================================
//  wheels.h - 4 roda mekanum: driver Cytron bawaan + encoder quadrature + PID + odometri
//  Roda logis: 0 FL, 1 FR, 2 RL, 3 RR.  Kanal fisik: 0..3 (pin di config.h)
//  Mandiri: tidak membutuhkan instalasi library CytronMotorDriver eksternal.
// =====================================================================
#include "config.h"
#include "protocol.h"
#include "kinematics.h"
#include "runtime.h"

#ifndef digitalPinToInterrupt
#define digitalPinToInterrupt(p) (p)
#endif

#ifndef CYTRON_MOTOR_DRIVER_H
#define CYTRON_MOTOR_DRIVER_H
enum MODE
{
  PWM_DIR,
  PWM_PWM
};

class CytronMD
{
public:
  CytronMD() : mode_(PWM_DIR), pin1_(0), pin2_(0) {}
  CytronMD(MODE mode, uint8_t pin1, uint8_t pin2) { begin(mode, pin1, pin2); }

  void begin(MODE mode, uint8_t pin1, uint8_t pin2)
  {
    mode_ = mode;
    pin1_ = pin1;
    pin2_ = pin2;
    pinMode(pin1_, OUTPUT);
    pinMode(pin2_, OUTPUT);
    digitalWrite(pin1_, LOW);
    digitalWrite(pin2_, LOW);
  }

  void setSpeed(int16_t speed)
  {
    if (speed > 255)
      speed = 255;
    else if (speed < -255)
      speed = -255;

    switch (mode_)
    {
    case PWM_DIR:
      if (speed >= 0)
      {
        analogWrite(pin1_, speed);
        digitalWrite(pin2_, LOW);
      }
      else
      {
        analogWrite(pin1_, -speed);
        digitalWrite(pin2_, HIGH);
      }
      break;
    case PWM_PWM:
      if (speed >= 0)
      {
        analogWrite(pin1_, speed);
        analogWrite(pin2_, 0);
      }
      else
      {
        analogWrite(pin1_, 0);
        analogWrite(pin2_, -speed);
      }
      break;
    }
  }

private:
  MODE mode_;
  uint8_t pin1_;
  uint8_t pin2_;
};
#endif

static const uint8_t W_PWM_PIN[4] = {PIN_M0_PWM, PIN_M1_PWM, PIN_M2_PWM, PIN_M3_PWM};
static const uint8_t W_DIR_PIN[4] = {PIN_M0_DIR, PIN_M1_DIR, PIN_M2_DIR, PIN_M3_DIR};
static const uint8_t W_ENC_A_PIN[4] = {PIN_M0_ENC_A, PIN_M1_ENC_A, PIN_M2_ENC_A, PIN_M3_ENC_A};
static const uint8_t W_ENC_B_PIN[4] = {PIN_M0_ENC_B, PIN_M1_ENC_B, PIN_M2_ENC_B, PIN_M3_ENC_B};

static CytronMD g_motor[4];

// ---------------- encoder (per kanal fisik) ----------------
static volatile int32_t g_encCount[4];
static volatile uint8_t g_encPrev[4];
static volatile int8_t  g_motorSign[4] = {+1, +1, +1, +1};
static const int8_t QTAB[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};

static inline void encUpdate(uint8_t ch)
{
  if (W_ENC_B_PIN[ch] == 255) {
    g_encCount[ch] += g_motorSign[ch];
    return;
  }
  uint8_t a = digitalRead(W_ENC_A_PIN[ch]) ? 1 : 0;
  uint8_t b = digitalRead(W_ENC_B_PIN[ch]) ? 1 : 0;
  uint8_t cur = (uint8_t)((a << 1) | b);
  g_encCount[ch] += QTAB[(g_encPrev[ch] << 2) | cur];
  g_encPrev[ch] = cur;
}
static void isrEnc0() { encUpdate(0); }
static void isrEnc1() { encUpdate(1); }
static void isrEnc2() { encUpdate(2); }
static void isrEnc3() { encUpdate(3); }
static void (*const ISR_TABLE[4])() = {isrEnc0, isrEnc1, isrEnc2, isrEnc3};

// ---------------- keadaan kontrol ----------------
struct WheelState
{
  float target_w; // rad/s
  float omega;    // rad/s terfilter
  float integ;
  float prev_err;
  int32_t last_ticks;
  int16_t pwm;
  uint16_t no_tick_ms; // durasi tanpa perubahan tick saat target aktif
  bool enc_fault;      // true bila encoder tidak merespons -> fallback feed-forward
};
static WheelState g_w[4];
static float g_tgtVx, g_tgtVy, g_tgtWz;
static float g_curVx, g_curVy, g_curWz;
static float g_odomX, g_odomY, g_odomTh;
static uint32_t g_lastVelMs;

static bool g_testActive;
static uint8_t g_testWheel;
static int16_t g_testPwm;
static bool g_testRaw;
static uint32_t g_testDeadline;

#define WHEEL_CPR_QUAD   (ENC_PPR * 4.0f * GEAR_RATIO)
#define WHEEL_CPR_SINGLE (ENC_PPR * 2.0f * GEAR_RATIO)
#define WHEEL_L (WHEEL_LX_M + WHEEL_LY_M)
#define WHEEL_FF ((float)PWM_LIMIT / WHEEL_MAX_OMEGA)
#define OMEGA_ALPHA 0.4f
#define ENC_FAULT_MS 200u
#define ENC_FAULT_MIN_W 0.5f

static inline float wheelCpr(uint8_t i)
{
  return (W_ENC_B_PIN[g_cfg.map[i]] == 255) ? WHEEL_CPR_SINGLE : WHEEL_CPR_QUAD;
}

static inline int clampI(int v, int lo, int hi) { return v < lo ? lo : (v > hi ? hi : v); }

static int32_t wheelTicks(uint8_t i)
{
  uint8_t ch = g_cfg.map[i];
  noInterrupts();
  int32_t v = g_encCount[ch];
  interrupts();
  if (W_ENC_B_PIN[ch] == 255)
    return v;
  return (g_cfg.invert_enc & (1 << i)) ? -v : v;
}

static bool wheelsHasEncFault()
{
  for (uint8_t i = 0; i < 4; i++)
    if (g_w[i].enc_fault)
      return true;
  return false;
}

static void motorDrive(uint8_t ch, int physPwm, int signPwm)
{
  int p = clampI(physPwm, -PWM_LIMIT, PWM_LIMIT);
  if (signPwm > 0) g_motorSign[ch] = +1;
  else if (signPwm < 0) g_motorSign[ch] = -1;
  g_motor[ch].setSpeed(p);
}
static void motorRaw(uint8_t ch, int pwm)
{
  motorDrive(ch, pwm, pwm);
}
static void motorLogical(uint8_t i, int pwm)
{
  pwm = clampI(pwm, -PWM_LIMIT, PWM_LIMIT);
  g_w[i].pwm = (int16_t)pwm;
  uint8_t ch = g_cfg.map[i];
  int phys = (g_cfg.invert_motor & (1 << i)) ? -pwm : pwm;
  // Mode encoder 1-kanal: arah hitung mengikuti arah logis roda (pwm), bukan arah fisik (phys)
  motorDrive(ch, phys, (W_ENC_B_PIN[ch] == 255) ? pwm : phys);
}

static void wheelsResetPid()
{
  for (uint8_t i = 0; i < 4; i++)
  {
    g_w[i].integ = 0;
    g_w[i].prev_err = 0;
  }
}

static void wheelsStopAll()
{
  g_tgtVx = g_tgtVy = g_tgtWz = 0;
  g_curVx = g_curVy = g_curWz = 0;
  for (uint8_t i = 0; i < 4; i++)
  {
    g_w[i].target_w = 0;
    g_w[i].pwm = 0;
    g_w[i].no_tick_ms = 0;
  }
  wheelsResetPid();
  for (uint8_t ch = 0; ch < 4; ch++)
    motorRaw(ch, 0);
}

static void wheelsInit()
{
  for (uint8_t ch = 0; ch < 4; ch++)
  {
    g_motor[ch].begin(CYTRON_MODE, W_PWM_PIN[ch], W_DIR_PIN[ch]);
    g_motor[ch].setSpeed(0);
    g_motorSign[ch] = +1;
    pinMode(W_ENC_A_PIN[ch], ENC_INPUT_MODE);
    uint8_t a = digitalRead(W_ENC_A_PIN[ch]) ? 1 : 0;
    uint8_t b = 0;
    if (W_ENC_B_PIN[ch] != 255) {
      pinMode(W_ENC_B_PIN[ch], ENC_INPUT_MODE);
      b = digitalRead(W_ENC_B_PIN[ch]) ? 1 : 0;
    }
    g_encPrev[ch] = (uint8_t)((a << 1) | b);
    g_encCount[ch] = 0;
    attachInterrupt(digitalPinToInterrupt(W_ENC_A_PIN[ch]), ISR_TABLE[ch], CHANGE);
    if (W_ENC_B_PIN[ch] != 255) {
      attachInterrupt(digitalPinToInterrupt(W_ENC_B_PIN[ch]), ISR_TABLE[ch], CHANGE);
    }
  }
  for (uint8_t i = 0; i < 4; i++)
  {
    g_w[i].omega = 0;
    g_w[i].last_ticks = 0;
    g_w[i].no_tick_ms = 0;
    g_w[i].enc_fault = false;
  }
  g_odomX = g_odomY = g_odomTh = 0;
  g_lastVelMs = 0;
  g_testActive = false;
  wheelsStopAll();
}

// Dipanggil setelah konfigurasi (pemetaan/invert) berubah.
static void wheelsOnConfigChanged()
{
  wheelsStopAll();
  g_testActive = false;
  for (uint8_t i = 0; i < 4; i++)
  {
    g_w[i].last_ticks = wheelTicks(i);
    g_w[i].omega = 0;
    g_w[i].no_tick_ms = 0;
    g_w[i].enc_fault = false;
  }
}

static void wheelsSetVelocity(float vx, float vy, float wz)
{
  if (!kFinite(vx) || !kFinite(vy) || !kFinite(wz))
  {
    vx = vy = wz = 0;
  }
  g_tgtVx = kClamp(vx, -g_cfg.max_vx, g_cfg.max_vx);
  g_tgtVy = kClamp(vy, -g_cfg.max_vy, g_cfg.max_vy);
  g_tgtWz = kClamp(wz, -g_cfg.max_wz, g_cfg.max_wz);
  g_lastVelMs = millis();
}

static void wheelsStartTest(uint8_t wheel, int pwm, bool raw)
{
  if (wheel > 3)
    return;
  int lim = g_cfg.test_pwm_max;
  g_testActive = true;
  g_testWheel = wheel;
  g_testPwm = (int16_t)clampI(pwm, -lim, lim);
  g_testRaw = raw;
  g_testDeadline = millis() + TEST_TIMEOUT_MS;
}

// Satu langkah kontrol. dt dalam detik. halted = e-stop aktif.
static void wheelsStep(float dt, bool halted)
{
  const uint32_t now = millis();

  // ---- ukur kecepatan roda ----
  float wm[4];
  int32_t dticks[4];
  for (uint8_t i = 0; i < 4; i++)
  {
    int32_t t = wheelTicks(i);
    int32_t d = t - g_w[i].last_ticks;
    g_w[i].last_ticks = t;
    dticks[i] = d;
    if (d != 0)
    {
      g_w[i].no_tick_ms = 0;
      g_w[i].enc_fault = false;
    }
    float raw = (float)d * (2.0f * K_PI / wheelCpr(i)) / dt;
    g_w[i].omega += OMEGA_ALPHA * (raw - g_w[i].omega);
    wm[i] = g_w[i].omega;
  }
  // ---- odometri ----
  {
    float vx, vy, wz;
    mecanumFK(wm, WHEEL_RADIUS_M, WHEEL_L, &vx, &vy, &wz);
    float c = cosf(g_odomTh), s = sinf(g_odomTh);
    g_odomX += (vx * c - vy * s) * dt;
    g_odomY += (vx * s + vy * c) * dt;
    g_odomTh += wz * dt;
    if (g_odomTh > K_PI)
      g_odomTh -= 2.0f * K_PI;
    if (g_odomTh < -K_PI)
      g_odomTh += 2.0f * K_PI;
  }

  if (halted)
  {
    g_testActive = false;
    wheelsStopAll();
    return;
  }

  // ---- mode tes (open-loop) ----
  if (g_testActive && (int32_t)(now - g_testDeadline) >= 0)
  {
    g_testActive = false;
    wheelsStopAll();
  }
  if (g_testActive)
  {
    for (uint8_t ch = 0; ch < 4; ch++)
      motorRaw(ch, 0);
    for (uint8_t i = 0; i < 4; i++)
      g_w[i].pwm = 0;
    g_tgtVx = g_tgtVy = g_tgtWz = 0;
    g_curVx = g_curVy = g_curWz = 0;
    if (g_testRaw)
      motorRaw(g_testWheel, g_testPwm);
    else
      motorLogical(g_testWheel, g_testPwm);
    wheelsResetPid();
    return;
  }

  // ---- watchdog kecepatan ----
  if ((uint32_t)(now - g_lastVelMs) > WATCHDOG_MS)
  {
    g_tgtVx = g_tgtVy = g_tgtWz = 0;
    g_curVx = g_curVy = g_curWz = 0;
  }

  // ---- ramp percepatan ----
  float sl = g_cfg.accel_lin * dt, sa = g_cfg.accel_ang * dt;
  g_curVx = kRamp(g_curVx, g_tgtVx, sl);
  g_curVy = kRamp(g_curVy, g_tgtVy, sl);
  g_curWz = kRamp(g_curWz, g_tgtWz, sa);

  // ---- kinematika + PID ----
  float tw[4];
  float out[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  mecanumIK(g_curVx, g_curVy, g_curWz, WHEEL_RADIUS_M, WHEEL_L, tw);

  const uint16_t dtMs = (uint16_t)(dt * 1000.0f + 0.5f);
  float ffSum = 0.0f;
  uint8_t ffCnt = 0;

  // Tahap 1: hitung PID untuk roda dengan encoder sehat & deteksi encoder tidak merespons
  for (uint8_t i = 0; i < 4; i++)
  {
    WheelState &w = g_w[i];
    w.target_w = tw[i];
    if (tw[i] == 0.0f)
    {
      w.integ = 0;
      w.prev_err = 0;
      w.no_tick_ms = 0;
      out[i] = 0.0f;
      continue;
    }

    if (fabsf(tw[i]) >= ENC_FAULT_MIN_W)
    {
      if (dticks[i] == 0)
      {
        if (w.no_tick_ms < 60000u - dtMs)
          w.no_tick_ms = (uint16_t)(w.no_tick_ms + dtMs);
        if (w.no_tick_ms >= ENC_FAULT_MS)
          w.enc_fault = true;
      }
    }
    else
    {
      w.no_tick_ms = 0;
    }

    if (w.enc_fault)
    {
      w.integ = 0;
      w.prev_err = 0;
      continue;
    }

    float err = tw[i] - w.omega;
    w.integ += g_cfg.ki * err * dt;
    w.integ = kClamp(w.integ, -0.6f * PWM_LIMIT, 0.6f * PWM_LIMIT);
    float d = (err - w.prev_err) / dt;
    w.prev_err = err;
    float u = WHEEL_FF * tw[i] + g_cfg.kp * err + w.integ + g_cfg.kd * d;

    // Mode encoder 1-kanal: cegah output PID membalik arah melawan target_w agar
    // tanda arah hitung encoder (g_motorSign) tidak terbalik saat roda masih berputar inersia.
    if (W_ENC_B_PIN[g_cfg.map[i]] == 255)
    {
      if (tw[i] > 0.0f && u < 0.0f)
        u = 0.0f;
      else if (tw[i] < 0.0f && u > 0.0f)
        u = 0.0f;
    }

    u = kClamp(u, -(float)PWM_LIMIT, (float)PWM_LIMIT);
    out[i] = u;

    if (fabsf(tw[i]) >= ENC_FAULT_MIN_W && (u * tw[i]) > 0.0f)
    {
      float ratio = kClamp(u / tw[i], 0.15f * WHEEL_FF, 3.0f * WHEEL_FF);
      ffSum += ratio;
      ffCnt++;
    }
  }

  // Tahap 2: fallback feed-forward untuk roda dengan encoder bermasalah,
  // memakai rasio PWM/(rad/s) rata-rata roda sehat agar kecepatan seimbang.
  const float effFf = (ffCnt > 0) ? (ffSum / (float)ffCnt) : WHEEL_FF;
  for (uint8_t i = 0; i < 4; i++)
  {
    if (g_w[i].enc_fault && tw[i] != 0.0f)
    {
      out[i] = kClamp(effFf * tw[i], -(float)PWM_LIMIT, (float)PWM_LIMIT);
    }
    int pwmCmd = (int)(out[i] >= 0.0f ? out[i] + 0.5f : out[i] - 0.5f);
    motorLogical(i, pwmCmd);
  }
}
