"""Format paket Jetson <-> Due. Harus sama dengan firmware/due_robot/protocol.h

Frame : [0xAA][0x55][LEN][TYPE][PAYLOAD x LEN][CRC8]
CRC8  : poly 0x07, init 0, atas LEN, TYPE, PAYLOAD. Semua angka little-endian.
"""
import struct

SOF = b"\xAA\x55"
MAX_PAYLOAD = 100

# Jetson -> Due
MSG_CMD_VEL = 0x01
MSG_ARM_TARGET = 0x02
MSG_ARM_JOINTS = 0x03
MSG_CONFIG = 0x04
MSG_WHEEL_TEST = 0x05
MSG_ESTOP = 0x06
MSG_ARM_TORQUE = 0x07
MSG_ARM_HOME = 0x08
MSG_HEARTBEAT = 0x09
# Due -> Jetson
MSG_TELEMETRY = 0x81
MSG_CONFIG_ACK = 0x82

FLAG_NAMES = {
    0: "estop",
    1: "watchdog",
    2: "ik_fail",
    3: "arm_torque",
    4: "test_active",
    5: "phys_estop",
    6: "cfg_default",
    7: "arm_any_ok",
    8: "btn_start",
    9: "btn_stop",
    10: "enc_fault",
}

CMD_VEL = struct.Struct("<3f")
ARM_TARGET = struct.Struct("<5fB")
ARM_JOINTS = struct.Struct("<5hB")
CONFIG = struct.Struct("<BB4B3f3f2f3B")
WHEEL_TEST = struct.Struct("<BhB")
TELEMETRY = struct.Struct("<I4i4f3f6H6H6BBBH")

assert CMD_VEL.size == 12 and ARM_TARGET.size == 21 and ARM_JOINTS.size == 11
assert CONFIG.size == 41 and WHEEL_TEST.size == 4 and TELEMETRY.size == 82


def crc8(data: bytes, crc: int = 0) -> int:
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x07) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def encode(msg_type: int, payload: bytes = b"") -> bytes:
    if len(payload) > MAX_PAYLOAD:
        raise ValueError("payload terlalu besar")
    body = bytes([len(payload), msg_type]) + payload
    return SOF + body + bytes([crc8(body)])


class FrameParser:
    """Parser aliran byte. feed() mengembalikan daftar (type, payload) yang valid."""

    def __init__(self):
        self._st = 0
        self._len = 0
        self._type = 0
        self._buf = bytearray()
        self._crc = 0
        self.crc_errors = 0

    def feed(self, data: bytes):
        out = []
        for b in data:
            st = self._st
            if st == 0:
                if b == 0xAA:
                    self._st = 1
            elif st == 1:
                if b == 0x55:
                    self._st = 2
                elif b != 0xAA:
                    self._st = 0
            elif st == 2:
                if b > MAX_PAYLOAD:
                    self._st = 0
                else:
                    self._len = b
                    self._crc = crc8(bytes([b]))
                    self._st = 3
            elif st == 3:
                self._type = b
                self._crc = crc8(bytes([b]), self._crc)
                self._buf = bytearray()
                self._st = 4 if self._len else 5
            elif st == 4:
                self._buf.append(b)
                self._crc = crc8(bytes([b]), self._crc)
                if len(self._buf) >= self._len:
                    self._st = 5
            elif st == 5:
                self._st = 0
                if b == self._crc:
                    out.append((self._type, bytes(self._buf)))
                else:
                    self.crc_errors += 1
        return out


# ------------------------------------------------------------------ pack helpers
def pack_cmd_vel(vx, vy, wz):
    return encode(MSG_CMD_VEL, CMD_VEL.pack(vx, vy, wz))


def pack_wheel_test(wheel, pwm, raw=False):
    return encode(MSG_WHEEL_TEST, WHEEL_TEST.pack(int(wheel), int(pwm), 1 if raw else 0))


def pack_estop(on):
    return encode(MSG_ESTOP, bytes([1 if on else 0]))


def pack_arm_torque(on):
    return encode(MSG_ARM_TORQUE, bytes([1 if on else 0]))


def pack_arm_home():
    return encode(MSG_ARM_HOME)


def pack_heartbeat():
    return encode(MSG_HEARTBEAT)


def pack_arm_joints(joints_deg, grip_pct):
    d10 = [max(-32768, min(32767, int(round(j * 10)))) for j in joints_deg]
    return encode(MSG_ARM_JOINTS, ARM_JOINTS.pack(*d10, int(max(0, min(100, grip_pct)))))


def pack_arm_target(x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct):
    return encode(MSG_ARM_TARGET, ARM_TARGET.pack(x_mm, z_mm, phi_deg, yaw_deg, roll_deg,
                                                  int(max(0, min(100, grip_pct)))))


def pack_config(s: dict) -> bytes:
    """Dari dict settings (lihat settings.py) ke paket MSG_CONFIG."""
    w, sp, pid, arm = s["wheels"], s["speed"], s["pid"], s["arm"]
    im = sum(1 << i for i, v in enumerate(w["invert_motor"]) if v)
    ie = sum(1 << i for i, v in enumerate(w["invert_enc"]) if v)
    payload = CONFIG.pack(
        im, ie, *w["map"],
        pid["kp"], pid["ki"], pid["kd"],
        sp["max_vx"], sp["max_vy"], sp["max_wz"],
        sp["accel_lin"], sp["accel_ang"],
        int(sp["test_pwm"]), int(arm["speed_pct"]), int(arm["torque_pct"]),
    )
    return encode(MSG_CONFIG, payload)


# ------------------------------------------------------------------ decode
def servo_raw_to_deg(raw: int) -> float:
    return raw * 300.0 / 1023.0


def decode_telemetry(payload: bytes) -> dict:
    v = TELEMETRY.unpack(payload)
    t_ms = v[0]
    ticks = list(v[1:5])
    rpm = list(v[5:9])
    ox, oy, oth = v[9:12]
    pos = v[12:18]
    load = v[18:24]
    temp = v[24:30]
    comm_err, hw_err, flags = v[30], v[31], v[32]
    servos = []
    for j in range(6):
        mag = load[j] & 0x3FF
        pct = mag * 100.0 / 1023.0
        if load[j] & 0x400:
            pct = -pct
        servos.append({
            "id": j + 1,
            "pos_raw": pos[j],
            "angle_deg": round(servo_raw_to_deg(pos[j]), 1),
            "load_pct": round(pct, 1),
            "temp_c": temp[j],
            "comm_err": bool(comm_err >> j & 1),
            "hw_err": bool(hw_err >> j & 1),
        })
    return {
        "t_ms": t_ms,
        "ticks": ticks,
        "rpm": [round(r, 2) for r in rpm],
        "odom": {"x": round(ox, 3), "y": round(oy, 3), "th_deg": round(oth * 57.29578, 1)},
        "servos": servos,
        "flags_raw": flags,
        "flags": {name: bool(flags >> bit & 1) for bit, name in FLAG_NAMES.items()},
    }
