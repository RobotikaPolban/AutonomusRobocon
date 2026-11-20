#pragma once
// =====================================================================
//  dynamixel_ax.h - driver minimal Dynamixel protokol 1.0 (AX-18A), half-duplex via pin DIR
// =====================================================================
#include <Arduino.h>
#include "config.h"

#define AX_BROADCAST   0xFE
#define AX_INST_PING   0x01
#define AX_INST_READ   0x02
#define AX_INST_WRITE  0x03
#define AX_INST_SYNC   0x83

#define AX_REG_RETURN_DELAY  5
#define AX_REG_STATUS_RETURN 16
#define AX_REG_TORQUE_ENABLE 24
#define AX_REG_GOAL_POS      30   // 2 byte, disusul Moving Speed (32, 2 byte)
#define AX_REG_TORQUE_LIMIT  34
#define AX_REG_PRESENT_POS   36

#define DXL_RX_LEVEL (DXL_DIR_TX_LEVEL == HIGH ? LOW : HIGH)

class AxBus {
 public:
  void begin(Stream* s, uint8_t dirPin) {
    s_ = s; dir_ = dirPin;
    pinMode(dir_, OUTPUT);
    digitalWrite(dir_, DXL_RX_LEVEL);
  }

  // Baca n byte mulai addr. Mengembalikan true bila balasan valid; err = byte error servo.
  bool readRegs(uint8_t id, uint8_t addr, uint8_t n, uint8_t* out, uint8_t& err) {
    uint8_t p[2] = {addr, n};
    sendPacket(id, AX_INST_READ, p, 2);
    return readStatus(id, out, n, err);
  }

  bool ping(uint8_t id) {
    uint8_t err = 0;
    sendPacket(id, AX_INST_PING, 0, 0);
    return readStatus(id, 0, 0, err);
  }

  // Tulis ke satu servo dan baca balasannya (hanya dipakai saat init, sebelum Status Return Level = 1).
  bool write8Ack(uint8_t id, uint8_t addr, uint8_t val) {
    uint8_t p[2] = {addr, val}, err = 0;
    sendPacket(id, AX_INST_WRITE, p, 2);
    return readStatus(id, 0, 0, err);
  }

  // Tulis broadcast (tanpa balasan)
  void broadcast8(uint8_t addr, uint8_t val) {
    uint8_t p[2] = {addr, val};
    sendPacket(AX_BROADCAST, AX_INST_WRITE, p, 2);
  }
  void broadcast16(uint8_t addr, uint16_t val) {
    uint8_t p[3] = {addr, (uint8_t)(val & 0xFF), (uint8_t)(val >> 8)};
    sendPacket(AX_BROADCAST, AX_INST_WRITE, p, 3);
  }

  // Sync Write: Goal Position + Moving Speed (4 byte per servo)
  void syncWritePosSpeed(const uint8_t* ids, const uint16_t* pos, const uint16_t* spd, uint8_t n) {
    uint8_t p[2 + 5 * 8];
    uint8_t k = 0;
    p[k++] = AX_REG_GOAL_POS;
    p[k++] = 4;
    for (uint8_t i = 0; i < n && i < 8; i++) {
      p[k++] = ids[i];
      p[k++] = (uint8_t)(pos[i] & 0xFF); p[k++] = (uint8_t)(pos[i] >> 8);
      p[k++] = (uint8_t)(spd[i] & 0xFF); p[k++] = (uint8_t)(spd[i] >> 8);
    }
    sendPacket(AX_BROADCAST, AX_INST_SYNC, p, k);
  }

 private:
  Stream* s_;
  uint8_t dir_;

  void drain() { while (s_->available()) s_->read(); }

  void sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, uint8_t n) {
    uint8_t pkt[64];
    uint8_t k = 0;
    pkt[k++] = 0xFF; pkt[k++] = 0xFF;
    pkt[k++] = id;
    pkt[k++] = (uint8_t)(n + 2);
    pkt[k++] = inst;
    uint8_t sum = (uint8_t)(id + n + 2 + inst);
    for (uint8_t i = 0; i < n; i++) { pkt[k++] = params[i]; sum += params[i]; }
    pkt[k++] = (uint8_t)~sum;
    drain();
    digitalWrite(dir_, DXL_DIR_TX_LEVEL);
    s_->write(pkt, k);
    s_->flush();
    digitalWrite(dir_, DXL_RX_LEVEL);
#if DXL_ECHO_DRAIN
    drain();
#endif
  }

  // Status packet: FF FF ID LEN ERR PARAM... CHK  (LEN = jumlah param + 2)
  bool readStatus(uint8_t id, uint8_t* out, uint8_t expect, uint8_t& err) {
    uint32_t t0 = micros();
    uint8_t st = 0, rid = 0, len = 0, e = 0, idx = 0, sum = 0;
    uint8_t buf[16];
    while ((uint32_t)(micros() - t0) < DXL_TIMEOUT_US) {
      if (!s_->available()) continue;
      uint8_t b = (uint8_t)s_->read();
      switch (st) {
        case 0: if (b == 0xFF) st = 1; break;
        case 1: st = (b == 0xFF) ? 2 : 0; break;
        case 2:
          if (b == 0xFF) break;
          rid = b; sum = b; st = 3; break;
        case 3:
          len = b; sum += b;
          if (len < 2 || len > 18) { st = 0; break; }
          st = 4; break;
        case 4:
          e = b; sum += b; idx = 0;
          st = (len == 2) ? 6 : 5; break;
        case 5:
          buf[idx++] = b; sum += b;
          if (idx >= len - 2) st = 6;
          break;
        case 6:
          if ((uint8_t)~sum == b && rid == id && idx == expect) {
            err = e;
            for (uint8_t i = 0; i < idx; i++) if (out) out[i] = buf[i];
            return true;
          }
          st = 0;
          break;
      }
    }
    return false;
  }
};
