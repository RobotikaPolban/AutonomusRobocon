"""Arduino Due TIRUAN (software) lewat pseudo-terminal, untuk menguji web/Jetson tanpa hardware.

    python tools/fake_due.py          # mencetak path port, mis. /dev/pts/5
    python -m jetson.app --no-vision --due-port /dev/pts/5

Ini hanya meniru PROTOKOL dan perilaku kasar; bukan pengganti uji firmware asli.
"""
import math
import os
import pty
import struct
import sys
import threading
import time
import tty

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from jetson import protocol as P  # noqa: E402

R, L, CPR = 0.05, 0.30, 11 * 4 * 30.0


class FakeDue:
    def __init__(self):
        self.master, self.slave = pty.openpty()
        tty.setraw(self.master)
        self.slave_name = os.ttyname(self.slave)
        self.parser = P.FrameParser()
        self.cfg = None
        self.vel = (0, 0, 0)
        self.vel_ts = 0
        self.tgt_w = [0.0] * 4
        self.ticks = [0.0] * 4
        self.estop = False
        self.torque = False
        self.test = None   # (wheel, pwm, raw, deadline)
        self.servo = [512] * 6
        self.goal = [512] * 6
        self.rx_ts = 0
        self.log = []
        self.run = True

    def start(self):
        threading.Thread(target=self._rx, daemon=True).start()
        threading.Thread(target=self._sim, daemon=True).start()

    def _rx(self):
        while self.run:
            try:
                data = os.read(self.master, 256)
            except OSError:
                time.sleep(0.01)
                continue
            for t, p in self.parser.feed(data):
                self.rx_ts = time.time()
                self._handle(t, p)

    def _handle(self, t, p):
        self.log.append(t)
        if t == P.MSG_CMD_VEL and not self.estop:
            self.vel = P.CMD_VEL.unpack(p)
            self.vel_ts = time.time()
        elif t == P.MSG_CONFIG:
            v = P.CONFIG.unpack(p)
            self.cfg = {"im": v[0], "ie": v[1], "map": list(v[2:6]), "max_vx": v[9]}
            os.write(self.master, P.encode(P.MSG_CONFIG_ACK, bytes([0])))
        elif t == P.MSG_WHEEL_TEST and not self.estop:
            w, pwm, raw = P.WHEEL_TEST.unpack(p)
            self.test = (w, pwm, raw, time.time() + 0.3)
        elif t == P.MSG_ESTOP:
            self.estop = bool(p[0])
        elif t == P.MSG_ARM_TORQUE:
            self.torque = bool(p[0])
        elif t == P.MSG_ARM_JOINTS and self.torque:
            v = P.ARM_JOINTS.unpack(p)
            self.goal = [int((150 + v[k] / 10.0) * 1023 / 300) for k in range(5)] + [512]

    def _sim(self):
        dt, last_tel = 0.02, 0
        while self.run:
            now = time.time()
            vx, vy, wz = (0, 0, 0) if (now - self.vel_ts > 0.2 or self.estop) else self.vel
            w = [(vx - vy - L * wz) / R, (vx + vy + L * wz) / R, (vx + vy - L * wz) / R, (vx - vy + L * wz) / R]
            if self.test and now < self.test[3] and not self.estop:
                wh, pwm, raw, _ = self.test
                w = [0.0] * 4
                if wh < 4:
                    w[wh] = pwm / 255.0 * 20.0
            for i in range(4):
                self.ticks[i] += w[i] * dt / (2 * math.pi) * CPR
            self.tgt_w = w
            for j in range(6):
                self.servo[j] += max(-20, min(20, self.goal[j] - self.servo[j]))
            if now - last_tel >= 0.05:
                last_tel = now
                flags = 0
                if self.estop: flags |= 1
                if now - self.rx_ts > 0.2: flags |= 2
                if self.torque: flags |= 8
                if self.test and now < self.test[3]: flags |= 16
                if self.cfg is None: flags |= 64
                flags |= 128
                rpm = [x * 60 / (2 * math.pi) for x in self.tgt_w]
                payload = P.TELEMETRY.pack(
                    int(now * 1000) & 0xFFFFFFFF, *[int(t) for t in self.ticks], *rpm,
                    0.0, 0.0, 0.0, *self.servo, *([0] * 6), *([32] * 6), 0, 0, flags)
                try:
                    os.write(self.master, P.encode(P.MSG_TELEMETRY, payload))
                except OSError:
                    pass
            time.sleep(dt)


if __name__ == "__main__":
    d = FakeDue()
    d.start()
    print(d.slave_name, flush=True)
    while True:
        time.sleep(1)
