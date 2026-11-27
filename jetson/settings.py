"""Penyimpanan & validasi pengaturan (JSON di Jetson). Dikirim ke Due tiap terhubung."""
import copy
import json
import os
import threading

DEFAULTS = {
    "wheels": {
        # indeks = roda logis: 0 FL, 1 FR, 2 RL, 3 RR
        "invert_motor": [0, 0, 1, 1],
        "invert_enc": [0, 0, 0, 0],
        "map": [0, 3, 1, 2],           # roda logis -> kanal fisik
    },
    "speed": {
        "max_vx": 0.3,                 # m/s
        "max_vy": 0.3,                 # m/s
        "max_wz": 1.0,                 # rad/s
        "accel_lin": 1.0,              # m/s^2
        "accel_ang": 3.0,              # rad/s^2
        "approach_scale": 0.5,         # skala kecepatan mode dekati/luruskan (dipakai tahap otomatis)
        "test_pwm": 50,                # PWM tes roda
    },
    "pid": {"kp": 5.0, "ki": 15.0, "kd": 0.0},
    "arm": {"speed_pct": 20, "torque_pct": 50},
    "autonomy": {
        "target_dist_m": 0.38,         # jarak kamera ke muka kotak saat siap ambil (m)
        "dist_tol_m": 0.03,            # toleransi jarak maju/mundur (m)
        "lat_tol_m": 0.025,            # toleransi geser kiri/kanan (m)
        "yaw_tol_deg": 6.0,            # toleransi sudut hadap muka kotak (derajat)
        "search_wz": 0.35,             # kecepatan putar saat mencari kotak (rad/s, + CCW / - CW)
        "search_timeout_s": 25.0,      # batas waktu mencari kotak (detik)
        "kp_vx": 0.8,                  # gain proporsional maju/mundur
        "kp_vy": 1.2,                  # gain proporsional geser kiri/kanan
        "kp_wz": 0.035,                # gain proporsional luruskan sudut hadap
        "cam_to_arm_x_mm": -80.0,      # offset kamera ke bahu lengan arah maju (mm): arm_x = dist*1000 + offset
        "cam_to_arm_y_mm": 0.0,        # offset lateral kamera terhadap tengah lengan (mm)
        "grab_z_mm": -20.0,            # tinggi Z ujung gripper saat menjepit kotak (mm relatif bahu)
        "lift_z_mm": 90.0,             # tinggi Z ujung gripper saat mengangkat kotak (mm relatif bahu)
        "grab_phi_deg": 0.0,           # sudut pitch gripper saat menjepit dari depan (0 = lurus datar)
        "grab_reach_extra_mm": 35.0,   # dorongan tambahan maju saat menjepit kotak (mm)
        "grip_open_pct": 10,           # % gripper terbuka sebelum menjepit
        "grip_close_pct": 85,          # % gripper tertutup saat menjepit kotak
    },
}

# (min, max) untuk validasi di sisi Jetson. Batas mutlak sesungguhnya ada di firmware Due (config.h).
LIMITS = {
    "speed": {
        "max_vx": (0.0, 2.0), "max_vy": (0.0, 2.0), "max_wz": (0.0, 6.0),
        "accel_lin": (0.05, 6.0), "accel_ang": (0.05, 12.0),
        "approach_scale": (0.05, 1.0), "test_pwm": (0, 255),
    },
    "pid": {"kp": (0.0, 200.0), "ki": (0.0, 500.0), "kd": (0.0, 50.0)},
    "arm": {"speed_pct": (1, 100), "torque_pct": (0, 100)},
    "autonomy": {
        "target_dist_m": (0.15, 1.50),
        "dist_tol_m": (0.005, 0.20),
        "lat_tol_m": (0.005, 0.20),
        "yaw_tol_deg": (1.0, 30.0),
        "search_wz": (-2.0, 2.0),
        "search_timeout_s": (2.0, 120.0),
        "kp_vx": (0.05, 5.0),
        "kp_vy": (0.05, 5.0),
        "kp_wz": (0.005, 1.0),
        "cam_to_arm_x_mm": (-500.0, 500.0),
        "cam_to_arm_y_mm": (-300.0, 300.0),
        "grab_z_mm": (-250.0, 250.0),
        "lift_z_mm": (-200.0, 300.0),
        "grab_phi_deg": (-90.0, 90.0),
        "grab_reach_extra_mm": (0.0, 150.0),
        "grip_open_pct": (0, 100),
        "grip_close_pct": (0, 100),
    },
}


class SettingsError(ValueError):
    pass


def _merge(base: dict, new: dict) -> dict:
    out = copy.deepcopy(base)
    for k, v in new.items():
        if k in out and isinstance(out[k], dict) and isinstance(v, dict):
            out[k] = _merge(out[k], v)
        elif k in out:
            out[k] = v
    return out


def validate(s: dict) -> dict:
    """Validasi + normalisasi. Melempar SettingsError bila tidak valid."""
    w = s["wheels"]
    for key in ("invert_motor", "invert_enc"):
        if not (isinstance(w[key], list) and len(w[key]) == 4):
            raise SettingsError(f"wheels.{key} harus berisi 4 nilai")
        w[key] = [1 if v else 0 for v in w[key]]
    m = w["map"]
    if not (isinstance(m, list) and len(m) == 4 and sorted(int(x) for x in m) == [0, 1, 2, 3]):
        raise SettingsError("wheels.map harus permutasi dari 0,1,2,3 (tiap kanal dipakai tepat satu kali)")
    w["map"] = [int(x) for x in m]
    for group, items in LIMITS.items():
        for key, (lo, hi) in items.items():
            try:
                val = float(s[group][key])
            except (TypeError, ValueError):
                raise SettingsError(f"{group}.{key} harus berupa angka")
            if not (val == val) or val < lo or val > hi:
                raise SettingsError(f"{group}.{key} harus di antara {lo} dan {hi}")
            s[group][key] = int(val) if isinstance(DEFAULTS[group][key], int) else val
    return s


class SettingsStore:
    def __init__(self, path: str):
        self.path = path
        self._lock = threading.Lock()
        self._data = copy.deepcopy(DEFAULTS)
        self.load()

    def load(self):
        try:
            with open(self.path, "r", encoding="utf-8") as f:
                raw = json.load(f)
            self._data = validate(_merge(DEFAULTS, raw))
        except FileNotFoundError:
            pass
        except (ValueError, KeyError, TypeError) as e:
            print(f"[settings] {self.path} tidak valid ({e}); pakai default")
            self._data = copy.deepcopy(DEFAULTS)

    def get(self) -> dict:
        with self._lock:
            return copy.deepcopy(self._data)

    def update(self, new: dict) -> dict:
        with self._lock:
            merged = validate(_merge(self._data, new))
            self._data = merged
            self._save_locked()
            return copy.deepcopy(self._data)

    def reset(self) -> dict:
        with self._lock:
            self._data = copy.deepcopy(DEFAULTS)
            self._save_locked()
            return copy.deepcopy(self._data)

    def _save_locked(self):
        tmp = self.path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as f:
            json.dump(self._data, f, indent=2)
        os.replace(tmp, self.path)
