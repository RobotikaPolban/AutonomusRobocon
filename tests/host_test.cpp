// Tes logika murni firmware di PC: protokol, parser, kinematika mekanum, IK lengan.
// Keluaran baris "GOLDEN <nama> <hex>" dibandingkan dengan encoder Python di tests/test_protocol.py
#include <stdio.h>
#include <assert.h>
#include <math.h>
#include "../firmware/due_robot/protocol.h"
#include "../firmware/due_robot/kinematics.h"

static void printHex(const char* name, const uint8_t* b, size_t n) {
  printf("GOLDEN %s ", name);
  for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
  printf("\n");
}

int main() {
  uint8_t buf[PROTO_MAX_PAYLOAD + 5];

  CmdVel cv = {0.5f, -0.25f, 1.0f};
  size_t n = protoEncode(buf, MSG_CMD_VEL, &cv, sizeof cv);
  printHex("cmd_vel", buf, n);

  WheelTest wt = {2, -60, 1};
  n = protoEncode(buf, MSG_WHEEL_TEST, &wt, sizeof wt);
  printHex("wheel_test", buf, n);

  RuntimeConfig rc;
  memset(&rc, 0, sizeof rc);
  rc.invert_motor = 0x05; rc.invert_enc = 0x0A;
  rc.map[0] = 1; rc.map[1] = 0; rc.map[2] = 3; rc.map[3] = 2;
  rc.kp = 5; rc.ki = 15; rc.kd = 0.5f;
  rc.max_vx = 0.4f; rc.max_vy = 0.4f; rc.max_wz = 1.2f; rc.accel_lin = 1.5f; rc.accel_ang = 3;
  rc.test_pwm_max = 60; rc.arm_speed_pct = 30; rc.arm_torque_pct = 55;
  n = protoEncode(buf, MSG_CONFIG, &rc, sizeof rc);
  printHex("config", buf, n);

  ArmTarget at = {180.0f, 50.0f, -30.0f, 5.0f, -10.0f, 40};
  n = protoEncode(buf, MSG_ARM_TARGET, &at, sizeof at);
  printHex("arm_target", buf, n);

  // ---- parser: noise + 2 frame + frame rusak ----
  FrameParser p;
  uint8_t stream[256]; size_t sl = 0;
  stream[sl++] = 0x00; stream[sl++] = 0xAA; stream[sl++] = 0xAA; stream[sl++] = 0x13;   // noise (AA AA dobel)
  n = protoEncode(buf, MSG_CMD_VEL, &cv, sizeof cv); memcpy(stream + sl, buf, n); sl += n;
  n = protoEncode(buf, MSG_HEARTBEAT, 0, 0);          memcpy(stream + sl, buf, n); sl += n;
  n = protoEncode(buf, MSG_CMD_VEL, &cv, sizeof cv);  buf[6] ^= 0x40; memcpy(stream + sl, buf, n); sl += n; // rusak
  n = protoEncode(buf, MSG_CMD_VEL, &cv, sizeof cv);  memcpy(stream + sl, buf, n); sl += n;
  int ok = 0;
  for (size_t i = 0; i < sl; i++) {
    if (p.feed(stream[i])) {
      ok++;
      if (p.type == MSG_CMD_VEL) { CmdVel r; memcpy(&r, p.payload, sizeof r); assert(r.vx == 0.5f && r.vy == -0.25f && r.wz == 1.0f); }
    }
  }
  assert(ok == 3);
  assert(p.crcErrors == 1);
  printf("parser ok (3 frame valid, 1 CRC error)\n");

  // ---- mekanum: IK -> FK harus kembali ----
  const float r = 0.05f, L = 0.30f;
  float tests[][3] = {{0.3f, 0, 0}, {0, 0.3f, 0}, {0, 0, 1.0f}, {0.2f, -0.1f, 0.5f}};
  for (int t = 0; t < 4; t++) {
    float w[4], vx, vy, wz;
    mecanumIK(tests[t][0], tests[t][1], tests[t][2], r, L, w);
    mecanumFK(w, r, L, &vx, &vy, &wz);
    assert(fabsf(vx - tests[t][0]) < 1e-5f && fabsf(vy - tests[t][1]) < 1e-5f && fabsf(wz - tests[t][2]) < 1e-5f);
  }
  { // maju: semua roda positif sama besar; geser kiri: FL -, FR +, RL +, RR -
    float w[4]; mecanumIK(0.3f, 0, 0, r, L, w);
    assert(w[0] > 0 && w[0] == w[1] && w[1] == w[2] && w[2] == w[3]);
    mecanumIK(0, 0.3f, 0, r, L, w);
    assert(w[0] < 0 && w[1] > 0 && w[2] > 0 && w[3] < 0);
    mecanumIK(0, 0, 1.0f, r, L, w);   // CCW: kiri mundur, kanan maju
    assert(w[0] < 0 && w[2] < 0 && w[1] > 0 && w[3] > 0);
  }
  printf("mecanum ok\n");

  // ---- IK lengan: forward kinematics harus kembali ke target ----
  const float L1 = 150, L2 = 150, L3 = 120;
  float targets[][3] = {{200, 50, 0}, {180, -20, -45}, {150, 100, 30}, {250, 0, -90}, {120, 60, -60}};
  int reach = 0;
  for (int t = 0; t < 5; t++) {
    float th[3];
    bool ok2 = armPlanarIK(targets[t][0], targets[t][1], targets[t][2], L1, L2, L3, true, th);
    if (!ok2) continue;
    reach++;
    float a1 = th[0] * K_DEG2RAD, a2 = (th[0] + th[1]) * K_DEG2RAD, a3 = (th[0] + th[1] + th[2]) * K_DEG2RAD;
    float x = L1 * cosf(a1) + L2 * cosf(a2) + L3 * cosf(a3);
    float z = L1 * sinf(a1) + L2 * sinf(a2) + L3 * sinf(a3);
    assert(fabsf(x - targets[t][0]) < 0.01f && fabsf(z - targets[t][1]) < 0.01f);
    assert(th[1] <= 0.0f);   // elbow up -> theta2 negatif
  }
  assert(reach >= 4);
  { float th[3]; assert(!armPlanarIK(1000, 0, 0, L1, L2, L3, true, th)); }
  { float th[3]; assert(!armPlanarIK(NAN, 0, 0, L1, L2, L3, true, th)); }
  printf("arm IK ok (%d/5 target terjangkau, FK cocok)\n", reach);

  // ---- clamp NaN ----
  assert(kClamp(NAN, -1, 1) == -1);
  assert(!kFinite(INFINITY) && !kFinite(NAN) && kFinite(1.0f));
  printf("ALL HOST TESTS PASSED\n");
  return 0;
}
