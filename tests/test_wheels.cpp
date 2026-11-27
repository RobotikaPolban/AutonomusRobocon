// Tes logika kontrol roda (wheels.h): default map/invert, deteksi encoder mati (anti-runaway),
// pemulihan otomatis saat pulsa kembali, dan kestabilan tanda arah pada encoder 1-kanal.
#include <Arduino.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#include "../firmware/due_robot/config.h"
#include "../firmware/due_robot/protocol.h"
#include "../firmware/due_robot/kinematics.h"
#include "../firmware/due_robot/runtime.h"
#include "../firmware/due_robot/wheels.h"

static uint32_t g_nowMs = 0;
FakeSerial Serial, Serial1, Serial2, Serial3, SerialUSB;
static int g_lastAnalog[64];
static uint8_t g_lastDigital[64];

void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t p, uint8_t v) { if (p < 64) g_lastDigital[p] = v; }
int digitalRead(uint8_t) { return 0; }
void analogWrite(uint8_t p, int v) { if (p < 64) g_lastAnalog[p] = v; }
void attachInterrupt(uint32_t, void (*)(void), int) {}
void noInterrupts() {}
void interrupts() {}
uint32_t millis() { return g_nowMs; }
uint32_t micros() { return g_nowMs * 1000u; }
void delayMicroseconds(unsigned int) {}
void delay(unsigned long ms) { g_nowMs += (uint32_t)ms; }

static void stepPlant(float dt, bool flAlive, float motorGainRadPerPwm)
{
  const float cpr = WHEEL_CPR_SINGLE;
  static float frac[4] = {0, 0, 0, 0};

  // Simulasikan pulsa encoder sesuai arah motor aktual untuk roda yang encodernya aktif
  for (uint8_t i = 0; i < 4; i++)
  {
    if (i == 0 && !flAlive)
      continue;
    uint8_t ch = g_cfg.map[i];
    float omegaActual = (float)g_w[i].pwm * motorGainRadPerPwm;
    float ticksDelta = fabsf(omegaActual) * dt * (cpr / (2.0f * K_PI));
    frac[ch] += ticksDelta;
    int n = (int)frac[ch];
    frac[ch] -= (float)n;
    for (int k = 0; k < n; k++)
      encUpdate(ch);
  }
  g_nowMs += (uint32_t)(dt * 1000.0f + 0.5f);
  wheelsStep(dt, false);
}

int main()
{
  cfgDefaults();
  wheelsInit();

  // 1. Verifikasi default pemetaan kanal & inversi roda belakang
  assert(g_cfg.map[0] == 0 && g_cfg.map[1] == 3 && g_cfg.map[2] == 1 && g_cfg.map[3] == 2);
  assert(g_cfg.invert_motor == 0x0C);
  assert(g_cfg.invert_enc == 0x00);

  // Verifikasi arah fisik (DIR pin): FL(ch0) & FR(ch3) normal (LOW), RL(ch1) & RR(ch2) inversi (HIGH)
  motorLogical(0, 60);
  motorLogical(1, 60);
  motorLogical(2, 60);
  motorLogical(3, 60);
  assert(g_lastAnalog[PIN_M0_PWM] == 60 && g_lastDigital[PIN_M0_DIR] == LOW);
  assert(g_lastAnalog[PIN_M3_PWM] == 60 && g_lastDigital[PIN_M3_DIR] == LOW);
  assert(g_lastAnalog[PIN_M1_PWM] == 60 && g_lastDigital[PIN_M1_DIR] == HIGH);
  assert(g_lastAnalog[PIN_M2_PWM] == 60 && g_lastDigital[PIN_M2_DIR] == HIGH);

  // 2. Simulasi encoder FL mati (0 ticks) saat maju: FL harus masuk fallback dan
  //    kecepatannya seimbang dengan rata-rata 3 roda sehat (bukan melesat ke 255).
  wheelsInit();
  const float dt = 0.01f;
  const float motorGain = 0.14f; // motor lebih kencang dari WHEEL_MAX_OMEGA/255 (~0.078)
  for (int k = 0; k < 120; k++)
  {
    wheelsSetVelocity(0.3f, 0.0f, 0.0f);
    stepPlant(dt, false, motorGain);
  }
  assert(wheelsHasEncFault());
  assert(g_w[0].enc_fault && !g_w[1].enc_fault && !g_w[2].enc_fault && !g_w[3].enc_fault);
  assert(g_w[0].integ == 0.0f);
  int healthyAvg = (g_w[1].pwm + g_w[2].pwm + g_w[3].pwm) / 3;
  assert(abs(g_w[0].pwm - healthyAvg) <= 3);
  assert(g_w[0].pwm < 100); // sebelumnya windup sampai ~255

  // 3. Uji gerak strafe (target FL negatif, FR/RL positif, RR negatif) saat FL masih enc_fault
  for (int k = 0; k < 100; k++)
  {
    wheelsSetVelocity(0.0f, 0.25f, 0.0f);
    stepPlant(dt, false, motorGain);
  }
  assert(g_w[0].enc_fault);
  assert(g_w[0].pwm < 0 && abs(g_w[0].pwm - g_w[3].pwm) <= 4);

  // 4. Saat encoder FL mulai mengirim pulsa kembali, enc_fault otomatis hilang & PID aktif lagi
  for (int k = 0; k < 100; k++)
  {
    wheelsSetVelocity(0.3f, 0.0f, 0.0f);
    stepPlant(dt, true, motorGain);
  }
  assert(!wheelsHasEncFault());
  assert(!g_w[0].enc_fault);
  assert(wheelTicks(0) > 50);

  // 5. Encoder 1-kanal: overshoot kecepatan tidak boleh membalik g_motorSign saat target_w > 0
  wheelsSetVelocity(0.2f, 0.0f, 0.0f);
  g_curVx = 0.2f;
  g_w[1].omega = 50.0f; // overshoot ekstrem
  g_w[1].integ = 0.0f;
  g_motorSign[g_cfg.map[1]] = +1;
  g_nowMs += 10;
  wheelsStep(dt, false);
  assert(g_w[1].pwm >= 0);
  assert(g_motorSign[g_cfg.map[1]] == +1);

  printf("ALL WHEEL CONTROL TESTS PASSED\n");
  return 0;
}
