"""Kontrol otonom terintegrasi: CARI -> DEKATI -> LURUSKAN -> AMBIL -> ANGKAT -> SELESAI.

Menggabungkan data deteksi kamera (Vision) dan telemetri/kontrol Arduino Due (DueLink).
Mendukung pemicu dari Web UI maupun tombol fisik BUTTON_START (pin 40) & BUTTON_STOP (pin 41) di robot.
"""
import logging
import math
import threading
import time

log = logging.getLogger("autonomy")


def _clamp(v: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, v))


class AutonomyController:
    # Daftar state
    IDLE = "IDLE"
    PREPARE = "PREPARE"
    SEARCH = "SEARCH"
    APPROACH = "APPROACH"
    ALIGN = "ALIGN"
    GRAB_OPEN = "GRAB_OPEN"
    GRAB_REACH = "GRAB_REACH"
    GRAB_CLOSE = "GRAB_CLOSE"
    LIFT = "LIFT"
    DONE = "DONE"
    FAILED = "FAILED"

    ACTIVE_STATES = {PREPARE, SEARCH, APPROACH, ALIGN, GRAB_OPEN, GRAB_REACH, GRAB_CLOSE, LIFT}

    def __init__(self, store, link, vision):
        self.store = store
        self.link = link
        self.vision = vision

        self._lock = threading.Lock()
        self._run = False
        self._thread = None

        self.state = self.IDLE
        self.detail = "Siap (menunggu perintah Start)"
        self.error = None
        self._state_ts = time.time()
        self._start_ts = 0.0
        self._last_seen_ts = 0.0
        self._align_stable_count = 0
        self._last_box = None          # pose kotak terakhir yang valid saat tepat di depan robot
        self.target_arm = None         # dict target lengan terakhir {x_mm, z_mm, yaw_deg, grip_pct}
        self._prev_btn_start = False
        self._prev_btn_stop = False

    def start_worker(self):
        self._run = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def stop_worker(self):
        self._run = False
        self.stop("Server berhenti")
        if self._thread:
            self._thread.join(timeout=1.0)

    # ------------------------------------------------------------ kontrol publik
    def start(self, source: str = "Web UI") -> bool:
        with self._lock:
            if self.link is None or not self.link.connected:
                self.state = self.FAILED
                self.error = "Arduino Due belum terhubung"
                self.detail = self.error
                return False
            tele = self.link.telemetry or {}
            flags = tele.get("flags", {})
            if flags.get("estop") or flags.get("phys_estop"):
                self.state = self.FAILED
                self.error = "E-Stop sedang aktif — lepas E-Stop terlebih dahulu"
                self.detail = self.error
                return False
            if self.vision is None or not self.vision.ready:
                self.state = self.FAILED
                self.error = "Kamera/YOLO belum siap"
                self.detail = self.error
                return False

            now = time.time()
            self._start_ts = now
            self._last_seen_ts = 0.0
            self._align_stable_count = 0
            self._last_box = None
            self.error = None
            self._set_state_locked(self.PREPARE, f"Dimulai dari {source}: menyiapkan lengan")
            log.info("Mode otonom dimulai (%s)", source)
            return True

    def stop(self, reason: str = "Dihentikan pengguna"):
        with self._lock:
            was_active = self.state in self.ACTIVE_STATES
            self._set_state_locked(self.IDLE, reason)
            self.error = None
        if self.link and was_active:
            self.link.stop_motion()
            log.info("Mode otonom dihentikan: %s", reason)

    def is_active(self) -> bool:
        with self._lock:
            return self.state in self.ACTIVE_STATES

    def status(self) -> dict:
        with self._lock:
            now = time.time()
            elapsed = round(now - self._start_ts, 1) if self.state in self.ACTIVE_STATES else 0.0
            return {
                "active": self.state in self.ACTIVE_STATES,
                "state": self.state,
                "detail": self.detail,
                "error": self.error,
                "elapsed_s": elapsed,
                "target_arm": self.target_arm,
            }

    # ------------------------------------------------------------ internal
    def _set_state_locked(self, new_state: str, detail: str):
        self.state = new_state
        self.detail = detail
        self._state_ts = time.time()

    def _fail_locked(self, msg: str):
        self.state = self.FAILED
        self.error = msg
        self.detail = msg
        self._state_ts = time.time()
        if self.link:
            self.link.stop_motion()
        log.warning("Mode otonom gagal: %s", msg)

    def _compute_arm_grasp(self, cfg_auto: dict, extra_reach_mm: float = 0.0):
        box = self._last_box or {"distance_m": cfg_auto["target_dist_m"], "x_m": 0.0}
        dist_mm = float(box.get("distance_m", cfg_auto["target_dist_m"])) * 1000.0
        lat_mm = -float(box.get("x_m", 0.0)) * 1000.0 + float(cfg_auto["cam_to_arm_y_mm"])
        x_mm = _clamp(dist_mm + float(cfg_auto["cam_to_arm_x_mm"]) + extra_reach_mm, 120.0, 370.0)
        yaw_deg = _clamp(math.degrees(math.atan2(lat_mm, max(x_mm, 100.0))), -45.0, 45.0)
        return x_mm, yaw_deg

    def _send_arm(self, x_mm: float, z_mm: float, phi_deg: float, yaw_deg: float, grip_pct: int):
        self.target_arm = {
            "x_mm": round(x_mm, 1),
            "z_mm": round(z_mm, 1),
            "phi_deg": round(phi_deg, 1),
            "yaw_deg": round(yaw_deg, 1),
            "grip_pct": int(grip_pct),
        }
        if self.link:
            self.link.arm_target(x_mm, z_mm, phi_deg, yaw_deg, 0.0, int(grip_pct))

    def _loop(self):
        period = 0.05  # 20 Hz
        while self._run:
            t0 = time.time()
            try:
                self._step()
            except Exception as e:  # noqa: BLE001
                log.exception("Error di loop otonom: %s", e)
            dt = time.time() - t0
            if dt < period:
                time.sleep(period - dt)

    def _step(self):
        tele = self.link.telemetry if (self.link and self.link.connected) else None
        flags = tele.get("flags", {}) if tele else {}

        # Cek tombol fisik START (pin 40) & STOP (pin 41) dari Arduino Due
        btn_start = bool(flags.get("btn_start"))
        btn_stop = bool(flags.get("btn_stop"))

        if btn_stop and not self._prev_btn_stop:
            self.stop("Dihentikan oleh tombol fisik STOP (pin 41)")
        elif btn_start and not self._prev_btn_start:
            if not self.is_active():
                self.start(source="Tombol Fisik START")

        self._prev_btn_start = btn_start
        self._prev_btn_stop = btn_stop

        with self._lock:
            if self.state not in self.ACTIVE_STATES:
                return

            now = time.time()
            in_state_s = now - self._state_ts

            # Pengaman: E-Stop atau koneksi Due putus
            if self.link is None or not self.link.connected:
                self._fail_locked("Koneksi ke Arduino Due terputus")
                return
            if flags.get("estop") or flags.get("phys_estop"):
                self._fail_locked("Dihentikan karena E-Stop aktif")
                return

            s = self.store.get()
            sp = s["speed"]
            au = s["autonomy"]
            vinfo = self.vision.info() if self.vision else {"ready": False, "detected": False}

            detected = bool(vinfo.get("detected") and ("distance_m" in vinfo) and ("x_m" in vinfo))
            if detected:
                self._last_seen_ts = now
                self._last_box = {
                    "distance_m": float(vinfo["distance_m"]),
                    "x_m": float(vinfo["x_m"]),
                    "yaw_deg": vinfo.get("yaw_deg"),
                }

            # -------------------- 1. PREPARE --------------------
            if self.state == self.PREPARE:
                self.link.stop_motion()
                if in_state_s < 0.15:
                    self.link.arm_torque(True)
                elif in_state_s < 0.35:
                    # Posisikan lengan siap di atas dengan gripper terbuka supaya tidak menghalangi kamera
                    self._send_arm(180.0, max(float(au["lift_z_mm"]), 60.0), float(au["grab_phi_deg"]),
                                   0.0, int(au["grip_open_pct"]))
                else:
                    self._set_state_locked(self.SEARCH, "Mencari BoxRobocon...")
                return

            # -------------------- 2. SEARCH --------------------
            if self.state == self.SEARCH:
                if detected:
                    self.link.stop_motion()
                    self._set_state_locked(
                        self.APPROACH,
                        f"Kotak ditemukan ({vinfo['distance_m']:.2f} m) — mendekati kotak",
                    )
                    return
                if in_state_s > float(au["search_timeout_s"]):
                    self._fail_locked("Waktu habis: BoxRobocon tidak ditemukan")
                    return
                wz = _clamp(float(au["search_wz"]), -float(sp["max_wz"]), float(sp["max_wz"]))
                self.link.set_velocity(0.0, 0.0, wz)
                self.detail = f"Mencari BoxRobocon... ({in_state_s:.1f}s / {au['search_timeout_s']:.0f}s)"
                return

            # -------------------- 3. APPROACH --------------------
            if self.state == self.APPROACH:
                if not detected:
                    self.link.stop_motion()
                    if now - self._last_seen_ts > 1.5:
                        self._set_state_locked(self.SEARCH, "Kotak hilang dari pandangan — kembali mencari")
                    else:
                        self.detail = "Menunggu deteksi kotak kembali..."
                    return

                dist = float(vinfo["distance_m"])
                x_lat = float(vinfo["x_m"])
                target_d = float(au["target_dist_m"])

                # Jika sudah cukup dekat, pindah ke tahap pelurusan presisi (ALIGN)
                if dist <= target_d + 0.12 and abs(x_lat) <= 0.12:
                    self._align_stable_count = 0
                    self._set_state_locked(self.ALIGN, "Meluruskan posisi & sudut di depan kotak")
                    return

                err_d = dist - (target_d + 0.05)
                vx = _clamp(float(au["kp_vx"]) * err_d, -0.5 * sp["max_vx"], sp["max_vx"])
                vy = _clamp(-float(au["kp_vy"]) * x_lat, -sp["max_vy"], sp["max_vy"])
                wz = _clamp(-1.0 * x_lat, -0.6 * sp["max_wz"], 0.6 * sp["max_wz"])
                self.link.set_velocity(vx, vy, wz)
                self.detail = f"Mendekati: jarak {dist:.2f} m (target {target_d:.2f} m), offset X {x_lat:+.2f} m"
                return

            # -------------------- 4. ALIGN --------------------
            if self.state == self.ALIGN:
                if not detected:
                    self.link.stop_motion()
                    if now - self._last_seen_ts > 1.5:
                        self._set_state_locked(self.SEARCH, "Kotak hilang saat meluruskan — kembali mencari")
                    return

                dist = float(vinfo["distance_m"])
                x_lat = float(vinfo["x_m"])
                yaw = vinfo.get("yaw_deg")
                target_d = float(au["target_dist_m"])

                # Bila kotak terlalu jauh lagi, kembali ke APPROACH
                if dist > target_d + 0.25:
                    self._set_state_locked(self.APPROACH, "Kotak menjauh — kembali mendekati")
                    return

                err_d = dist - target_d
                scale = float(sp["approach_scale"])
                max_vx = max(0.05, float(sp["max_vx"]) * scale)
                max_vy = max(0.05, float(sp["max_vy"]) * scale)
                max_wz = max(0.10, float(sp["max_wz"]) * scale)

                vx = _clamp(float(au["kp_vx"]) * err_d, -max_vx, max_vx)
                vy = _clamp(-float(au["kp_vy"]) * x_lat, -max_vy, max_vy)
                if yaw is not None:
                    wz = _clamp(float(au["kp_wz"]) * float(yaw), -max_wz, max_wz)
                else:
                    wz = _clamp(-0.8 * x_lat, -max_wz, max_wz)

                dist_ok = abs(err_d) <= float(au["dist_tol_m"])
                lat_ok = abs(x_lat) <= float(au["lat_tol_m"])
                yaw_ok = (yaw is None) or (abs(float(yaw)) <= float(au["yaw_tol_deg"]))

                if dist_ok:
                    vx = 0.0
                if lat_ok:
                    vy = 0.0
                if yaw_ok:
                    wz = 0.0

                if dist_ok and lat_ok and yaw_ok:
                    self.link.stop_motion()
                    self._align_stable_count += 1
                    if self._align_stable_count >= 5:
                        self._set_state_locked(self.GRAB_OPEN, "Posisi terkunci — mengarahkan lengan ke kotak")
                        return
                else:
                    self._align_stable_count = 0
                    self.link.set_velocity(vx, vy, wz)

                yaw_str = "--" if yaw is None else f"{yaw:+.1f}°"
                self.detail = f"Meluruskan: d={dist:.2f}m, x={x_lat:+.3f}m, yaw={yaw_str}"
                return

            # -------------------- 5. GRAB_OPEN --------------------
            if self.state == self.GRAB_OPEN:
                self.link.stop_motion()
                x_mm, yaw_deg = self._compute_arm_grasp(au, extra_reach_mm=0.0)
                self._send_arm(x_mm, float(au["grab_z_mm"]), float(au["grab_phi_deg"]),
                               yaw_deg, int(au["grip_open_pct"]))
                if in_state_s >= 1.2:
                    self._set_state_locked(self.GRAB_REACH, "Menjangkau masuk ke posisi jepit kotak")
                return

            # -------------------- 6. GRAB_REACH --------------------
            if self.state == self.GRAB_REACH:
                self.link.stop_motion()
                x_mm, yaw_deg = self._compute_arm_grasp(au, extra_reach_mm=float(au["grab_reach_extra_mm"]))
                self._send_arm(x_mm, float(au["grab_z_mm"]), float(au["grab_phi_deg"]),
                               yaw_deg, int(au["grip_open_pct"]))
                if in_state_s >= 1.0:
                    self._set_state_locked(self.GRAB_CLOSE, "Menutup gripper — menjepit BoxRobocon")
                return

            # -------------------- 7. GRAB_CLOSE --------------------
            if self.state == self.GRAB_CLOSE:
                self.link.stop_motion()
                x_mm, yaw_deg = self._compute_arm_grasp(au, extra_reach_mm=float(au["grab_reach_extra_mm"]))
                self._send_arm(x_mm, float(au["grab_z_mm"]), float(au["grab_phi_deg"]),
                               yaw_deg, int(au["grip_close_pct"]))
                if in_state_s >= 1.0:
                    self._set_state_locked(self.LIFT, "Mengangkat BoxRobocon")
                return

            # -------------------- 8. LIFT --------------------
            if self.state == self.LIFT:
                self.link.stop_motion()
                x_mm, yaw_deg = self._compute_arm_grasp(au, extra_reach_mm=0.0)
                lift_x = _clamp(x_mm - 20.0, 140.0, 320.0)
                self._send_arm(lift_x, float(au["lift_z_mm"]), float(au["grab_phi_deg"]),
                               0.0, int(au["grip_close_pct"]))
                if in_state_s >= 1.2:
                    self._set_state_locked(self.DONE, "Selesai — BoxRobocon berhasil diambil!")
                    log.info("Urutan otonom selesai dengan sukses.")
                return
