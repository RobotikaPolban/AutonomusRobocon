"""Koneksi serial ke Arduino Due: kirim perintah, terima telemetri, auto-reconnect.

Jetson tidak menggerakkan aktuator sendiri; semua perintah dikirim ke Due.
Thread TX mengirim CMD_VEL terus-menerus (25 Hz) sehingga watchdog Due (200 ms) terpenuhi.
Bila UI berhenti mengirim kecepatan (> 0.4 s), nilai yang dikirim otomatis nol.
"""
import logging
import threading
import time

import serial

from . import protocol as P

log = logging.getLogger("due_link")

VEL_STALE_S = 0.4
TX_PERIOD_S = 0.04


class DueLink:
    def __init__(self, port: str, baud: int = 115200, config_provider=None):
        self.port = port
        self.baud = baud
        self._config_provider = config_provider    # callable -> dict settings
        self._ser = None
        self._lock = threading.Lock()
        self._run = False
        self._threads = []
        self._parser = P.FrameParser()

        self._vel = (0.0, 0.0, 0.0)
        self._vel_ts = 0.0

        self.connected = False
        self.telemetry = None
        self.telemetry_ts = 0.0
        self.config_ack = None       # 0 ok, 1 dipotong oleh batas mutlak Due, 2 ditolak
        self.rx_frames = 0
        self._last_cfg_sent = 0.0
        self._last_t_ms = 0

    # ------------------------------------------------------------ lifecycle
    def start(self):
        self._run = True
        for fn in (self._rx_loop, self._tx_loop):
            t = threading.Thread(target=fn, daemon=True)
            t.start()
            self._threads.append(t)

    def stop(self):
        self._run = False
        try:
            self.send(P.pack_cmd_vel(0, 0, 0))
        except Exception:
            pass
        for t in self._threads:
            t.join(timeout=1.0)
        self._close()

    # ------------------------------------------------------------ low level
    def _open(self):
        ser = serial.Serial(self.port, self.baud, timeout=0.05, write_timeout=0.2)
        try:
            # Beri jeda 0.3 s agar pulsa DTR auto-reset (Arduino Mega) selesai, lalu
            # buang sisa byte lama sebelum reset agar tidak salah mengira board sudah siap.
            for _ in range(6):
                if not self._run:
                    ser.close()
                    return
                time.sleep(0.05)
            ser.reset_input_buffer()

            # Tunggu tanpa mengirim TX sampai Arduino selesai keluar dari bootloader
            # dan mengirim frame telemetri valid pertama (maksimal 3.0 detik).
            parser = P.FrameParser()
            first_frames = []
            deadline = time.time() + 3.0
            while self._run and time.time() < deadline:
                chunk = ser.read(256)
                if chunk:
                    first_frames = parser.feed(chunk)
                    if first_frames:
                        break
        except Exception:
            try:
                ser.close()
            except Exception:
                pass
            raise
        if not self._run:
            ser.close()
            return
        self._ser = ser
        self._parser = parser
        self.connected = True
        log.info("Terhubung ke Due di %s", self.port)
        self.send_config()
        for mtype, payload in first_frames:
            self.rx_frames += 1
            self._on_frame(mtype, payload)

    def _close(self):
        self.connected = False
        with self._lock:
            if self._ser is not None:
                try:
                    self._ser.close()
                except Exception:
                    pass
                self._ser = None

    def send(self, frame: bytes) -> bool:
        with self._lock:
            ser = self._ser
            if ser is None:
                return False
            try:
                ser.write(frame)
                return True
            except (serial.SerialException, OSError) as e:
                log.warning("Gagal kirim ke Due (%s); menyambung ulang...", e)
                self.connected = False
                try:
                    ser.close()
                except Exception:
                    pass
                self._ser = None
                return False

    def _rx_loop(self):
        while self._run:
            if self._ser is None:
                try:
                    self._open()
                except (serial.SerialException, OSError) as e:
                    self.connected = False
                    log.debug("Gagal membuka %s: %s", self.port, e)
                    time.sleep(1.0)
                    continue
                if self._ser is None:
                    continue
            ser = self._ser
            try:
                data = ser.read(256)
            except (serial.SerialException, OSError, AttributeError, TypeError):
                log.warning("Koneksi ke Due terputus")
                self._close()
                time.sleep(0.5)
                continue
            if not data:
                continue
            for mtype, payload in self._parser.feed(data):
                self.rx_frames += 1
                self._on_frame(mtype, payload)

    def _tx_loop(self):
        while self._run:
            if self.connected:
                vx, vy, wz = self._current_vel()
                self.send(P.pack_cmd_vel(vx, vy, wz))
            time.sleep(TX_PERIOD_S)

    def _on_frame(self, mtype, payload):
        if mtype == P.MSG_TELEMETRY and len(payload) == P.TELEMETRY.size:
            tele = P.decode_telemetry(payload)
            # Due reboot atau masih pakai konfigurasi default -> kirim ulang konfigurasi
            rebooted = tele["t_ms"] + 1000 < self._last_t_ms
            self._last_t_ms = tele["t_ms"]
            self.telemetry = tele
            self.telemetry_ts = time.time()
            if (tele["flags"]["cfg_default"] or rebooted) and time.time() - self._last_cfg_sent > 1.0:
                self.send_config()
        elif mtype == P.MSG_CONFIG_ACK and len(payload) == 1:
            self.config_ack = payload[0]

    # ------------------------------------------------------------ perintah
    def _current_vel(self):
        if time.time() - self._vel_ts > VEL_STALE_S:
            return (0.0, 0.0, 0.0)
        return self._vel

    def set_velocity(self, vx, vy, wz):
        self._vel = (float(vx), float(vy), float(wz))
        self._vel_ts = time.time()

    def stop_motion(self):
        self._vel = (0.0, 0.0, 0.0)
        self._vel_ts = 0.0

    def send_config(self):
        if self._config_provider is None:
            return False
        self._last_cfg_sent = time.time()
        return self.send(P.pack_config(self._config_provider()))

    def wheel_test(self, wheel: int, pwm: int, raw: bool = False):
        return self.send(P.pack_wheel_test(wheel, pwm, raw))

    def estop(self, on: bool):
        if on:
            self.stop_motion()
        return self.send(P.pack_estop(on))

    def arm_torque(self, on: bool):
        return self.send(P.pack_arm_torque(on))

    def arm_home(self):
        return self.send(P.pack_arm_home())

    def arm_joints(self, joints_deg, grip_pct):
        return self.send(P.pack_arm_joints(joints_deg, grip_pct))

    def arm_target(self, x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct):
        return self.send(P.pack_arm_target(x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct))

    # ------------------------------------------------------------ status
    def status(self) -> dict:
        age = time.time() - self.telemetry_ts if self.telemetry_ts else None
        return {
            "connected": self.connected,
            "port": self.port,
            "telemetry_age_s": None if age is None else round(age, 2),
            "rx_frames": self.rx_frames,
            "crc_errors": self._parser.crc_errors,
            "config_ack": self.config_ack,
        }
