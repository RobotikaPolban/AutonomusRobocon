#pragma once
// =====================================================================
//  protocol.h - format paket Jetson <-> Due  (tanpa dependensi Arduino)
//
//  Frame : [0xAA][0x55][LEN][TYPE][PAYLOAD x LEN][CRC8]
//  CRC8  : poly 0x07, init 0, dihitung atas LEN, TYPE, PAYLOAD
//  Semua angka little-endian (Cortex-M3 dan aarch64 sama-sama LE)
// =====================================================================
#include <stdint.h>
#include <string.h>
#include <stddef.h>

#define PROTO_SOF1        0xAA
#define PROTO_SOF2        0x55
#define PROTO_MAX_PAYLOAD 100

// Jetson -> Due
#define MSG_CMD_VEL     0x01   // CmdVel
#define MSG_ARM_TARGET  0x02   // ArmTarget (kartesian, IK di Due)
#define MSG_ARM_JOINTS  0x03   // ArmJoints (sudut sendi langsung)
#define MSG_CONFIG      0x04   // RuntimeConfig
#define MSG_WHEEL_TEST  0x05   // WheelTest
#define MSG_ESTOP       0x06   // uint8: 1 = pasang, 0 = lepas
#define MSG_ARM_TORQUE  0x07   // uint8: 1 = on, 0 = off
#define MSG_ARM_HOME    0x08   // tanpa payload
#define MSG_HEARTBEAT   0x09   // tanpa payload
// Due -> Jetson
#define MSG_TELEMETRY   0x81   // Telemetry
#define MSG_CONFIG_ACK  0x82   // uint8: 0 ok, 1 ok-tapi-dipotong, 2 ditolak

// Bit flags telemetri
#define FLAG_ESTOP        (1u << 0)   // e-stop aktif (latched)
#define FLAG_WATCHDOG     (1u << 1)   // link ke Jetson sunyi > WATCHDOG_MS
#define FLAG_IK_FAIL      (1u << 2)   // target lengan terakhir ditolak (di luar jangkauan/batas)
#define FLAG_ARM_TORQUE   (1u << 3)
#define FLAG_TEST_ACTIVE  (1u << 4)
#define FLAG_PHYS_ESTOP   (1u << 5)   // tombol fisik sedang ditekan
#define FLAG_CFG_DEFAULT  (1u << 6)   // Due masih memakai konfigurasi default (belum dikirimi)
#define FLAG_ARM_ANY_OK   (1u << 7)   // minimal satu servo menjawab
#define FLAG_BTN_START    (1u << 8)   // tombol fisik START (pin 40) ditekan
#define FLAG_BTN_STOP     (1u << 9)   // tombol fisik STOP (pin 41) ditekan
#define FLAG_ENC_FAULT    (1u << 10)  // minimal satu roda tidak mengirim pulsa encoder saat digerakkan

static inline uint8_t crc8_update(uint8_t crc, uint8_t data) {
  crc ^= data;
  for (uint8_t i = 0; i < 8; i++)
    crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
  return crc;
}

#pragma pack(push, 1)
struct CmdVel {            // m/s, m/s, rad/s  (vx maju, vy kiri, wz CCW)
  float vx, vy, wz;
};
struct ArmTarget {         // kerangka bahu: x ke depan, z ke atas (mm); phi = pitch alat (deg, 0 = datar, -90 = ke bawah)
  float x_mm, z_mm, phi_deg, yaw_deg, roll_deg;
  uint8_t grip_pct;        // 0 terbuka .. 100 tertutup
};
struct ArmJoints {         // sudut sendi 0..4 dalam 0.1 derajat
  int16_t deg10[5];
  uint8_t grip_pct;
};
struct RuntimeConfig {
  uint8_t invert_motor;    // bit i = roda logis i
  uint8_t invert_enc;
  uint8_t map[4];          // roda logis (FL FR RL RR) -> kanal fisik
  float kp, ki, kd;
  float max_vx, max_vy, max_wz;
  float accel_lin, accel_ang;
  uint8_t test_pwm_max;
  uint8_t arm_speed_pct;
  uint8_t arm_torque_pct;
};
struct WheelTest {
  uint8_t wheel;           // roda logis 0..3 (atau kanal fisik bila raw = 1)
  int16_t pwm;             // -255..255, dipotong ke batas
  uint8_t raw;             // 1 = abaikan pemetaan & invert
};
struct Telemetry {
  uint32_t t_ms;
  int32_t  ticks[4];       // urutan logis FL FR RL RR (sudah invert encoder)
  float    rpm[4];         // RPM roda (sudah difilter)
  float    odom_x, odom_y, odom_th;   // m, m, rad
  uint16_t servo_pos[6];   // raw 0..1023
  uint16_t servo_load[6];  // raw: bit 0..9 besar, bit 10 arah
  uint8_t  servo_temp[6];  // derajat C
  uint8_t  servo_comm_err; // bit j = servo j tidak menjawab
  uint8_t  servo_hw_err;   // bit j = servo j melaporkan error byte != 0
  uint16_t flags;
};
#pragma pack(pop)

static_assert(sizeof(CmdVel) == 12, "CmdVel size");
static_assert(sizeof(ArmTarget) == 21, "ArmTarget size");
static_assert(sizeof(ArmJoints) == 11, "ArmJoints size");
static_assert(sizeof(RuntimeConfig) == 41, "RuntimeConfig size");
static_assert(sizeof(WheelTest) == 4, "WheelTest size");
static_assert(sizeof(Telemetry) == 82, "Telemetry size");
static_assert(sizeof(Telemetry) <= PROTO_MAX_PAYLOAD, "Telemetry too large");

// Encode satu frame ke 'out' (minimal PROTO_MAX_PAYLOAD + 5 byte). Mengembalikan panjang frame.
static inline size_t protoEncode(uint8_t* out, uint8_t type, const void* payload, uint8_t len) {
  out[0] = PROTO_SOF1; out[1] = PROTO_SOF2; out[2] = len; out[3] = type;
  if (len) memcpy(out + 4, payload, len);
  uint8_t crc = 0;
  for (uint8_t i = 2; i < 4 + len; i++) crc = crc8_update(crc, out[i]);
  out[4 + len] = crc;
  return (size_t)5 + len;
}

// Parser byte-per-byte. feed() mengembalikan true saat satu frame valid selesai.
class FrameParser {
 public:
  uint8_t type;
  uint8_t len;
  uint8_t payload[PROTO_MAX_PAYLOAD];
  uint32_t crcErrors;

  FrameParser() : type(0), len(0), crcErrors(0), st_(ST_S1), idx_(0), crc_(0) {}

  bool feed(uint8_t b) {
    switch (st_) {
      case ST_S1: if (b == PROTO_SOF1) st_ = ST_S2; break;
      case ST_S2:
        if (b == PROTO_SOF2) st_ = ST_LEN;
        else if (b != PROTO_SOF1) st_ = ST_S1;
        break;
      case ST_LEN:
        if (b > PROTO_MAX_PAYLOAD) { st_ = ST_S1; break; }
        len = b; crc_ = crc8_update(0, b); st_ = ST_TYPE; break;
      case ST_TYPE:
        type = b; crc_ = crc8_update(crc_, b); idx_ = 0;
        st_ = len ? ST_PAY : ST_CRC; break;
      case ST_PAY:
        payload[idx_++] = b; crc_ = crc8_update(crc_, b);
        if (idx_ >= len) st_ = ST_CRC;
        break;
      case ST_CRC:
        st_ = ST_S1;
        if (b == crc_) return true;
        crcErrors++;
        break;
    }
    return false;
  }

 private:
  enum State { ST_S1, ST_S2, ST_LEN, ST_TYPE, ST_PAY, ST_CRC };
  State st_;
  uint8_t idx_;
  uint8_t crc_;
};
