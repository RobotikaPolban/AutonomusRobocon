#pragma once
// =====================================================================
//  arm.h - lengan 6 servo Dynamixel AX-18A (IK planar + kontrol goal)
//  Sendi: 0 yaw, 1 bahu, 2 siku, 3 pitch pergelangan, 4 roll pergelangan, 5 gripper
// =====================================================================
#include "config.h"
#include "protocol.h"
#include "kinematics.h"
#include "runtime.h"
#include "dynamixel_ax.h"

static AxBus g_ax;
static uint16_t g_servoPos[ARM_NUM_SERVOS];
static uint16_t g_servoLoad[ARM_NUM_SERVOS];
static uint8_t  g_servoTemp[ARM_NUM_SERVOS];
static bool     g_servoValid[ARM_NUM_SERVOS];
static uint8_t  g_servoCommErr = 0x3F;
static uint8_t  g_servoHwErr = 0;
static uint16_t g_goalRaw[ARM_NUM_SERVOS];
static bool     g_armTorque = false;
static bool     g_ikFail = false;
static uint8_t  g_pollIdx = 0;

static uint16_t degToRaw(float servoDeg) {
  servoDeg = kClamp(servoDeg, 0.0f, 300.0f);
  return (uint16_t)(servoDeg * 1023.0f / 300.0f + 0.5f);
}
static uint16_t speedRaw() {
  // AX: Moving Speed 0 = tanpa batas! pastikan minimal 1.
  uint16_t r = (uint16_t)((uint32_t)g_cfg.arm_speed_pct * 1023u / 100u);
  return r < 1 ? 1 : r;
}
static uint16_t torqueLimitRaw() { return (uint16_t)((uint32_t)g_cfg.arm_torque_pct * 1023u / 100u); }

static void armSendGoals() {
  uint16_t spd[ARM_NUM_SERVOS];
  for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) spd[j] = speedRaw();
  g_ax.syncWritePosSpeed(ARM_SERVO_ID, g_goalRaw, spd, ARM_NUM_SERVOS);
}

static void armPollOne() {
  uint8_t j = g_pollIdx;
  g_pollIdx = (uint8_t)((g_pollIdx + 1) % ARM_NUM_SERVOS);
  uint8_t buf[8], err = 0;
  // Present Position(36,37) Speed(38,39) Load(40,41) Voltage(42) Temp(43)
  if (g_ax.readRegs(ARM_SERVO_ID[j], AX_REG_PRESENT_POS, 8, buf, err)) {
    g_servoPos[j]  = (uint16_t)(buf[0] | (buf[1] << 8));
    g_servoLoad[j] = (uint16_t)(buf[4] | (buf[5] << 8));
    g_servoTemp[j] = buf[7];
    g_servoValid[j] = true;
    g_servoCommErr &= (uint8_t)~(1 << j);
    if (err) g_servoHwErr |= (uint8_t)(1 << j); else g_servoHwErr &= (uint8_t)~(1 << j);
  } else {
    g_servoValid[j] = false;
    g_servoCommErr |= (uint8_t)(1 << j);
  }
}

static void armPollAll() { for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) armPollOne(); }

// Sudut sendi (derajat) -> raw goal servo. Dipotong ke batas sendi.
static void armSetJoints(const float j[5], uint8_t gripPct) {
  for (uint8_t k = 0; k < 5; k++) {
    float jd = kClamp(j[k], ARM_JOINT_MIN_DEG[k], ARM_JOINT_MAX_DEG[k]);
    g_goalRaw[k] = degToRaw(ARM_ZERO_DEG[k] + ARM_SIGN[k] * jd);
  }
  if (gripPct > 100) gripPct = 100;
  float gd = ARM_GRIP_OPEN_DEG + (ARM_GRIP_CLOSE_DEG - ARM_GRIP_OPEN_DEG) * (gripPct / 100.0f);
  g_goalRaw[5] = degToRaw(gd);
  armSendGoals();
}

static bool jointsInLimits(const float j[5]) {
  for (uint8_t k = 0; k < 5; k++)
    if (!(j[k] >= ARM_JOINT_MIN_DEG[k] && j[k] <= ARM_JOINT_MAX_DEG[k])) return false;
  return true;
}

// Target kartesian. Ditolak (tidak bergerak) bila di luar jangkauan atau melanggar batas sendi.
static void armSetCartesian(const ArmTarget& t) {
  float th[3];
  if (!armPlanarIK(t.x_mm, t.z_mm, t.phi_deg, ARM_L1_MM, ARM_L2_MM, ARM_L3_MM, ARM_ELBOW_UP != 0, th)) {
    g_ikFail = true; return;
  }
  float j[5] = {t.yaw_deg, th[0], th[1], th[2], t.roll_deg};
  if (!jointsInLimits(j)) { g_ikFail = true; return; }
  g_ikFail = false;
  armSetJoints(j, t.grip_pct);
}

static void armSetJointsCmd(const ArmJoints& a) {
  float j[5];
  for (uint8_t k = 0; k < 5; k++) j[k] = a.deg10[k] / 10.0f;
  g_ikFail = false;
  armSetJoints(j, a.grip_pct);
}

static void armHome() {
  g_ikFail = false;
  armSetJoints(ARM_HOME_DEG, ARM_HOME_GRIP_PCT);
}

// Tahan posisi sekarang (dipakai saat e-stop)
static void armFreeze() {
  if (!g_armTorque) return;
  for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) if (g_servoValid[j]) g_goalRaw[j] = g_servoPos[j];
  armSendGoals();
}

// Aktifkan torsi dengan aman: goal diset ke posisi saat ini dulu supaya servo tidak melompat.
static bool armSetTorque(bool on) {
  if (on) {
    armPollAll();
    for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) if (!g_servoValid[j]) return false;
    for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) g_goalRaw[j] = g_servoPos[j];
    armSendGoals();
    g_ax.broadcast16(AX_REG_TORQUE_LIMIT, torqueLimitRaw());
    g_ax.broadcast8(AX_REG_TORQUE_ENABLE, 1);
    g_armTorque = true;
  } else {
    g_ax.broadcast8(AX_REG_TORQUE_ENABLE, 0);
    g_armTorque = false;
  }
  return true;
}

static void armOnConfigChanged() {
  if (g_armTorque) {
    g_ax.broadcast16(AX_REG_TORQUE_LIMIT, torqueLimitRaw());
    armSendGoals();    // terapkan kecepatan baru
  }
}

#if DXL_AUTO_EEPROM
// Tulis register EEPROM hanya bila nilainya berbeda (hemat umur EEPROM servo).
static void ensureReg(uint8_t id, uint8_t addr, uint8_t val) {
  uint8_t cur = 0, err = 0;
  if (!g_ax.readRegs(id, addr, 1, &cur, err)) return;
  if (cur != val) g_ax.write8Ack(id, addr, val);
}
#endif

static void armInit() {
  DXL_SERIAL.begin(DXL_BAUD);
  g_ax.begin(&DXL_SERIAL, PIN_DXL_DIR);
  for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) {
    g_servoValid[j] = false; g_servoPos[j] = 0; g_servoLoad[j] = 0; g_servoTemp[j] = 0;
    g_goalRaw[j] = 512;
  }
#if DXL_AUTO_EEPROM
  for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) {
    ensureReg(ARM_SERVO_ID[j], AX_REG_RETURN_DELAY, DXL_RETURN_DELAY);
    ensureReg(ARM_SERVO_ID[j], AX_REG_STATUS_RETURN, 1);   // hanya balas instruksi READ
  }
#endif
  g_ax.broadcast8(AX_REG_TORQUE_ENABLE, 0);   // mulai dengan torsi mati
  armPollAll();
}
