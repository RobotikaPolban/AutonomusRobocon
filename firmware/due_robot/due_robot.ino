// =====================================================================
//  due_robot.ino - Arduino Due: base mekanum 4 roda + lengan 6x Dynamixel AX-18A
//  Semua aktuator ada di sini. Jetson hanya mengirim perintah tingkat tinggi.
//
//  SIAP UPLOAD LANGSUNG (MANDIRI):
//  - Tidak membutuhkan instalasi library eksternal apa pun (driver Cytron &
//    Dynamixel AX-18A sudah terintegrasi langsung di folder sketch ini).
//  - Board: Arduino Due (Programming Port atau Native USB Port)
//  - Komunikasi ke Jetson/PC otomatis mendeteksi Native USB (SerialUSB)
//    maupun Programming Port (Serial).
// =====================================================================
#include "config.h"
#include "protocol.h"
#include "kinematics.h"
#include "runtime.h"
#include "wheels.h"
#include "arm.h"

static FrameParser g_parser;
#if LINK_HAS_ALT_USB
static FrameParser g_parserAlt;
static bool g_useAltSerial = false;   // true bila paket diterima lewat Programming Port (Serial)
#endif
static uint32_t g_lastRxMs = 0, g_lastTelMs = 0, g_lastPollMs = 0, g_lastLedMs = 0, g_lastGoalMs = 0;
static uint32_t g_lastPidUs = 0;
static bool g_estop = false;
static bool g_ledOn = false;
static bool g_startArmed = false, g_stopArmed = false;
static uint32_t g_btnStartHoldUntilMs = 0, g_btnStopHoldUntilMs = 0;

bool physEstop() {
#if ESTOP_ENABLED
  return digitalRead(PIN_ESTOP) == ESTOP_ACTIVE_LEVEL;
#else
  return false;
#endif
}

void pollButtons(uint32_t now) {
  bool startRaw = (digitalRead(PIN_BTN_START) == BTN_ACTIVE_LEVEL);
  bool stopRaw  = (digitalRead(PIN_BTN_STOP)  == BTN_ACTIVE_LEVEL);
  if (!startRaw) g_startArmed = true;
  else if (g_startArmed) g_btnStartHoldUntilMs = now + 250;

  if (!stopRaw) g_stopArmed = true;
  else if (g_stopArmed) {
    g_btnStopHoldUntilMs = now + 250;
    wheelsStopAll();
  }
}

void sendFrame(uint8_t type, const void* payload, uint8_t len) {
  uint8_t buf[PROTO_MAX_PAYLOAD + 5];
  size_t n = protoEncode(buf, type, payload, len);
#if LINK_HAS_ALT_USB
  if (g_useAltSerial) {
    Serial.write(buf, n);
    return;
  }
  if (LINK_SERIAL) {
    LINK_SERIAL.write(buf, n);
  } else {
    Serial.write(buf, n);
  }
#else
  if (LINK_SERIAL) LINK_SERIAL.write(buf, n);
#endif
}

void relaysSet(bool on) {
  uint8_t lvl = on ? RELAY_ON_LEVEL : RELAY_OFF_LEVEL;
  for (uint8_t i = 0; i < NUM_RELAY_PINS; i++) {
    digitalWrite(RELAY_PINS[i], lvl);
  }
}

void relaysInit() {
  for (uint8_t i = 0; i < NUM_RELAY_PINS; i++) {
    pinMode(RELAY_PINS[i], OUTPUT);
    digitalWrite(RELAY_PINS[i], RELAY_ON_LEVEL);
  }
}

void setEstop(bool on) {
  if (on) {
    g_estop = true;
    wheelsStopAll();
    armFreeze();
    relaysSet(false);
  } else if (!physEstop()) {
    g_estop = false;
    relaysSet(true);
  }
}

void applyConfig(const RuntimeConfig& in) {
  RuntimeConfig c = in;
  uint8_t st = cfgSanitize(c);
  if (st != 2) {
    g_cfg = c;
    g_cfgFromJetson = true;
    wheelsOnConfigChanged();
    armOnConfigChanged();
  }
  sendFrame(MSG_CONFIG_ACK, &st, 1);
}

void handleFrame(uint8_t type, const uint8_t* p, uint8_t len) {
  g_lastRxMs = millis();
  switch (type) {
    case MSG_CMD_VEL:
      if (len == sizeof(CmdVel) && !g_estop) {
        CmdVel c; memcpy(&c, p, sizeof c);
        wheelsSetVelocity(c.vx, c.vy, c.wz);
      }
      break;
    case MSG_ARM_TARGET:
      if (len == sizeof(ArmTarget) && !g_estop) {
        ArmTarget t; memcpy(&t, p, sizeof t);
        armSetCartesian(t);
      }
      break;
    case MSG_ARM_JOINTS:
      if (len == sizeof(ArmJoints) && !g_estop) {
        ArmJoints a; memcpy(&a, p, sizeof a);
        armSetJointsCmd(a);
      }
      break;
    case MSG_CONFIG:
      if (len == sizeof(RuntimeConfig)) {
        RuntimeConfig c; memcpy(&c, p, sizeof c);
        applyConfig(c);
      }
      break;
    case MSG_WHEEL_TEST:
      if (len == sizeof(WheelTest) && !g_estop) {
        WheelTest w; memcpy(&w, p, sizeof w);
        wheelsStartTest(w.wheel, w.pwm, w.raw != 0);
      }
      break;
    case MSG_ESTOP:
      if (len == 1) setEstop(p[0] != 0);
      break;
    case MSG_ARM_TORQUE:
      if (len == 1 && !g_estop) armSetTorque(p[0] != 0);
      break;
    case MSG_ARM_HOME:
      if (!g_estop) armHome();
      break;
    case MSG_HEARTBEAT:
    default:
      break;
  }
}

void linkPoll() {
  while (LINK_SERIAL.available()) {
    if (g_parser.feed((uint8_t)LINK_SERIAL.read())) {
#if LINK_HAS_ALT_USB
      g_useAltSerial = false;
#endif
      handleFrame(g_parser.type, g_parser.payload, g_parser.len);
    }
  }
#if LINK_HAS_ALT_USB
  while (Serial.available()) {
    if (g_parserAlt.feed((uint8_t)Serial.read())) {
      g_useAltSerial = true;
      handleFrame(g_parserAlt.type, g_parserAlt.payload, g_parserAlt.len);
    }
  }
#endif
}

uint16_t buildFlags() {
  uint16_t f = 0;
  if (g_estop) f |= FLAG_ESTOP;
  if ((uint32_t)(millis() - g_lastRxMs) > WATCHDOG_MS) f |= FLAG_WATCHDOG;
  if (g_ikFail) f |= FLAG_IK_FAIL;
  if (g_armTorque) f |= FLAG_ARM_TORQUE;
  if (g_testActive) f |= FLAG_TEST_ACTIVE;
  if (physEstop()) f |= FLAG_PHYS_ESTOP;
  if (!g_cfgFromJetson) f |= FLAG_CFG_DEFAULT;
  if (g_servoCommErr != 0x3F) f |= FLAG_ARM_ANY_OK;
  uint32_t now = millis();
  if ((int32_t)(g_btnStartHoldUntilMs - now) > 0) f |= FLAG_BTN_START;
  if ((int32_t)(g_btnStopHoldUntilMs - now) > 0)  f |= FLAG_BTN_STOP;
  if (wheelsHasEncFault()) f |= FLAG_ENC_FAULT;
  return f;
}

void sendTelemetry() {
  Telemetry t;
  memset(&t, 0, sizeof t);
  t.t_ms = millis();
  for (uint8_t i = 0; i < 4; i++) {
    t.ticks[i] = wheelTicks(i);
    t.rpm[i] = g_w[i].omega * 60.0f / (2.0f * K_PI);
  }
  t.odom_x = g_odomX; t.odom_y = g_odomY; t.odom_th = g_odomTh;
  for (uint8_t j = 0; j < ARM_NUM_SERVOS; j++) {
    t.servo_pos[j] = g_servoPos[j];
    t.servo_load[j] = g_servoLoad[j];
    t.servo_temp[j] = g_servoTemp[j];
  }
  t.servo_comm_err = g_servoCommErr;
  t.servo_hw_err = g_servoHwErr;
  t.flags = buildFlags();
  sendFrame(MSG_TELEMETRY, &t, sizeof t);
}

void setup() {
  pinMode(PIN_LED, OUTPUT);
#if ESTOP_ENABLED
  pinMode(PIN_ESTOP, INPUT_PULLUP);
#endif
  pinMode(PIN_BTN_START, INPUT_PULLUP);
  pinMode(PIN_BTN_STOP, INPUT_PULLUP);
  LINK_SERIAL.begin(LINK_BAUD);
#if LINK_HAS_ALT_USB
  Serial.begin(LINK_BAUD);
#endif
  cfgDefaults();
  wheelsInit();
  relaysInit();   // nyalakan semua relay (pin 25..32) setelah PWM motor di-nol-kan
  armInit();
  g_lastPidUs = micros();
  g_lastRxMs = 0;
}

void loop() {
  linkPoll();

  // E-stop fisik: latch, harus dilepas dari Jetson setelah tombol dilepas
  if (physEstop() && !g_estop) setEstop(true);

  // Kontrol roda 100 Hz (dt aktual)
  uint32_t nowUs = micros();
  uint32_t elapsed = nowUs - g_lastPidUs;
  if (elapsed >= PID_PERIOD_US) {
    g_lastPidUs = nowUs;
    float dt = elapsed * 1e-6f;
    if (dt > 0.05f) dt = 0.05f;
    wheelsStep(dt, g_estop);
  }

  uint32_t now = millis();
  pollButtons(now);

  if ((uint32_t)(now - g_lastPollMs) >= ARM_POLL_MS) {
    g_lastPollMs = now;
    armPollOne();
  }
  if (g_armTorque && !g_estop && (uint32_t)(now - g_lastGoalMs) >= ARM_REFRESH_MS) {
    g_lastGoalMs = now;
    armSendGoals();
  }
  if ((uint32_t)(now - g_lastTelMs) >= TELEMETRY_MS) {
    g_lastTelMs = now;
    sendTelemetry();
  }

  // LED: berkedip cepat = e-stop, lambat = tidak ada link, nyala = normal
  uint32_t period = g_estop ? 100 : 500;
  bool linkOk = (uint32_t)(now - g_lastRxMs) <= WATCHDOG_MS;
  if (linkOk && !g_estop) {
    digitalWrite(PIN_LED, HIGH);
  } else if ((uint32_t)(now - g_lastLedMs) >= period) {
    g_lastLedMs = now;
    g_ledOn = !g_ledOn;
    digitalWrite(PIN_LED, g_ledOn ? HIGH : LOW);
  }
}
