"""Tes Python: protokol (cocok dengan firmware C++), settings, geometri, dan end-to-end dengan Due tiruan."""
import json
import math
import os
import subprocess
import sys
import time
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

import numpy as np  # noqa: E402

from jetson import protocol as P  # noqa: E402
from jetson.autonomy import AutonomyController  # noqa: E402
from jetson.geometry import estimate_box_pose  # noqa: E402
from jetson.settings import DEFAULTS, SettingsError, SettingsStore, validate  # noqa: E402
import copy  # noqa: E402


def golden_from_cpp():
    exe = os.path.join(ROOT, "build", "host_test")
    out = subprocess.run([exe], capture_output=True, text=True, check=True).stdout
    return {l.split()[1]: l.split()[2] for l in out.splitlines() if l.startswith("GOLDEN")}


class TestProtocol(unittest.TestCase):
    def test_matches_cpp_firmware(self):
        g = golden_from_cpp()
        self.assertEqual(P.pack_cmd_vel(0.5, -0.25, 1.0).hex(), g["cmd_vel"])
        self.assertEqual(P.pack_wheel_test(2, -60, True).hex(), g["wheel_test"])
        self.assertEqual(P.pack_arm_target(180, 50, -30, 5, -10, 40).hex(), g["arm_target"])
        s = copy.deepcopy(DEFAULTS)
        s["wheels"].update(invert_motor=[1, 0, 1, 0], invert_enc=[0, 1, 0, 1], map=[1, 0, 3, 2])
        s["pid"].update(kp=5, ki=15, kd=0.5)
        s["speed"].update(max_vx=0.4, max_vy=0.4, max_wz=1.2, accel_lin=1.5, accel_ang=3, test_pwm=60)
        s["arm"].update(speed_pct=30, torque_pct=55)
        self.assertEqual(P.pack_config(s).hex(), g["config"])

    def test_parser_noise_and_crc(self):
        good = P.pack_cmd_vel(1, 2, 3)
        bad = bytearray(P.pack_cmd_vel(1, 2, 3)); bad[6] ^= 0x10
        p = P.FrameParser()
        out = p.feed(b"\x00\xAA\xAA\x01" + good + bytes(bad) + good)
        self.assertEqual(len(out), 2)
        self.assertEqual(p.crc_errors, 1)
        self.assertEqual(P.CMD_VEL.unpack(out[0][1]), (1.0, 2.0, 3.0))

    def test_telemetry_decode(self):
        pl = P.TELEMETRY.pack(1234, 1, -2, 3, -4, 10.0, 0, 0, 0, 0.1, 0.2, 0.5,
                              512, 0, 1023, 0, 0, 0, 100, 0, 0x400 | 512, 0, 0, 0,
                              30, 0, 0, 0, 0, 0, 0b000010, 0b000100, 0x0409)
        t = P.decode_telemetry(pl)
        self.assertEqual(t["ticks"], [1, -2, 3, -4])
        self.assertAlmostEqual(t["servos"][0]["angle_deg"], 150.0, delta=0.2)
        self.assertTrue(t["servos"][1]["comm_err"])
        self.assertTrue(t["servos"][2]["hw_err"])
        self.assertLess(t["servos"][2]["load_pct"], 0)   # bit arah
        self.assertTrue(t["flags"]["estop"] and t["flags"]["arm_torque"] and t["flags"]["enc_fault"])


class TestSettings(unittest.TestCase):
    def test_validation(self):
        s = copy.deepcopy(DEFAULTS)
        s["wheels"]["map"] = [0, 0, 1, 2]
        with self.assertRaises(SettingsError):
            validate(s)
        s = copy.deepcopy(DEFAULTS)
        s["speed"]["max_vx"] = 99
        with self.assertRaises(SettingsError):
            validate(s)
        s = copy.deepcopy(DEFAULTS)
        s["pid"]["kp"] = float("nan")
        with self.assertRaises(SettingsError):
            validate(s)

    def test_store_roundtrip(self):
        path = os.path.join(ROOT, "build", "settings_test.json")
        if os.path.exists(path):
            os.remove(path)
        st = SettingsStore(path)
        st.update({"wheels": {"invert_motor": [1, 0, 0, 1]}, "speed": {"max_vx": 0.7}})
        st2 = SettingsStore(path)
        self.assertEqual(st2.get()["wheels"]["invert_motor"], [1, 0, 0, 1])
        self.assertEqual(st2.get()["speed"]["max_vx"], 0.7)
        with self.assertRaises(SettingsError):
            st.update({"wheels": {"map": [0, 1, 1, 3]}})
        self.assertEqual(st.get()["wheels"]["map"], DEFAULTS["wheels"]["map"])   # tidak berubah setelah ditolak
        self.assertEqual(DEFAULTS["wheels"]["map"], [0, 3, 1, 2])
        self.assertEqual(DEFAULTS["wheels"]["invert_motor"], [0, 0, 1, 1])


class TestGeometry(unittest.TestCase):
    FX = FY = 600.0
    PPX, PPY = 320.0, 240.0

    def _plane(self, yaw_deg, dist=1.0):
        h, w = 480, 640
        u = np.arange(w)[None, :].repeat(h, 0)
        a = math.tan(math.radians(yaw_deg))
        # z = dist + a * X,  X = (u-ppx)/fx*z  ->  z = dist / (1 - a*(u-ppx)/fx)
        z = dist / (1 - a * (u - self.PPX) / self.FX)
        return z.astype(np.float32)

    def test_yaw_recovered(self):
        for yaw in (-15, 0, 8, 20):
            d = self._plane(yaw)
            pose = estimate_box_pose(d, (250, 180, 390, 300), self.FX, self.FY, self.PPX, self.PPY)
            self.assertIsNotNone(pose)
            self.assertAlmostEqual(pose["yaw_deg"], yaw, delta=0.7, msg=f"yaw {yaw}")
            self.assertAlmostEqual(pose["distance_m"], 1.0, delta=0.08)

    def test_offset_and_invalid_depth(self):
        d = np.full((480, 640), 2.0, dtype=np.float32)
        pose = estimate_box_pose(d, (400, 200, 500, 300), self.FX, self.FY, self.PPX, self.PPY)
        self.assertGreater(pose["x_m"], 0)           # kotak di kanan sumbu optik
        self.assertAlmostEqual(pose["yaw_deg"], 0.0, delta=0.2)
        self.assertIsNone(estimate_box_pose(np.zeros((480, 640), np.float32), (400, 200, 500, 300),
                                            self.FX, self.FY, self.PPX, self.PPY))


class TestEndToEnd(unittest.TestCase):
    """Server web + Due tiruan lewat pty + klien WebSocket."""

    @classmethod
    def setUpClass(cls):
        cls.fake = subprocess.Popen([sys.executable, os.path.join(ROOT, "tools", "fake_due.py")],
                                    stdout=subprocess.PIPE, text=True)
        cls.port_name = cls.fake.stdout.readline().strip()
        sp = os.path.join(ROOT, "build", "e2e_settings.json")
        if os.path.exists(sp):
            os.remove(sp)
        cls.app = subprocess.Popen([sys.executable, "-m", "jetson.app", "--no-vision", "--due-port", cls.port_name,
                                    "--port", "8765", "--host", "127.0.0.1", "--settings", sp], cwd=ROOT)
        import urllib.request
        for _ in range(50):
            try:
                urllib.request.urlopen("http://127.0.0.1:8765/api/state", timeout=0.5)
                break
            except Exception:
                time.sleep(0.2)

    @classmethod
    def tearDownClass(cls):
        cls.app.terminate(); cls.fake.terminate()
        cls.app.wait(5); cls.fake.wait(5)

    def _state(self):
        import urllib.request
        return json.load(urllib.request.urlopen("http://127.0.0.1:8765/api/state", timeout=2))

    def _wait(self, cond, timeout=5):
        t0 = time.time()
        while time.time() - t0 < timeout:
            s = self._state()
            if cond(s):
                return s
            time.sleep(0.1)
        self.fail(f"timeout; state={json.dumps(self._state())[:400]}")

    def test_1_connect_and_config(self):
        s = self._wait(lambda s: s["link"]["connected"] and s["tele"] and not s["tele"]["flags"]["cfg_default"])
        self.assertEqual(s["link"]["config_ack"], 0)

    def test_2_drive_and_watchdog(self):
        import asyncio, websockets

        async def go():
            async with websockets.connect("ws://127.0.0.1:8765/ws") as ws:
                for _ in range(15):
                    await ws.send(json.dumps({"t": "vel", "vx": 1, "vy": 0, "wz": 0, "scale": 1.0}))
                    await asyncio.sleep(0.05)
                m = json.loads(await ws.recv())
                return m
        asyncio.run(go())
        # klien putus -> robot harus berhenti (rpm ~0) dan ticks berhenti bertambah
        time.sleep(0.8)
        a = self._state()["tele"]["ticks"][0]
        time.sleep(0.5)
        b = self._state()["tele"]["ticks"][0]
        self.assertGreater(a, 50, "roda harus sudah berputar maju selama perintah vel")
        self.assertEqual(a, b, "setelah klien putus roda harus berhenti")

    def test_3_wheel_test_and_estop(self):
        import asyncio, websockets

        async def go():
            async with websockets.connect("ws://127.0.0.1:8765/ws") as ws:
                before = self._state()["tele"]["ticks"][2]
                for _ in range(10):
                    await ws.send(json.dumps({"t": "test", "wheel": 2, "dir": 1, "raw": False}))
                    await asyncio.sleep(0.05)
                await asyncio.sleep(0.2)
                after = self._state()["tele"]["ticks"]
                await ws.send(json.dumps({"t": "estop", "v": 1}))
                await asyncio.sleep(0.3)
                s = self._state()
                await ws.send(json.dumps({"t": "estop", "v": 0}))
                await asyncio.sleep(0.3)
                return before, after, s, self._state()
        before, after, s_est, s_clr = asyncio.run(go())
        self.assertGreater(after[2], before)
        self.assertTrue(s_est["tele"]["flags"]["estop"])
        self.assertFalse(s_clr["tele"]["flags"]["estop"])

    def test_4_settings_roundtrip_and_validation(self):
        import urllib.request, urllib.error

        def post(body):
            req = urllib.request.Request("http://127.0.0.1:8765/api/settings", json.dumps(body).encode(),
                                         {"Content-Type": "application/json"})
            return urllib.request.urlopen(req, timeout=2)
        r = json.load(post({"wheels": {"invert_motor": [1, 0, 0, 1], "map": [1, 0, 2, 3]}, "speed": {"max_vx": 0.55}}))
        self.assertEqual(r["wheels"]["map"], [1, 0, 2, 3])
        with self.assertRaises(urllib.error.HTTPError) as cm:
            post({"wheels": {"map": [0, 0, 1, 2]}})
        self.assertEqual(cm.exception.code, 400)
        s = self._wait(lambda s: s["link"]["config_ack"] == 0)
        self.assertEqual(s["link"]["config_ack"], 0)

    def test_5_arm(self):
        import asyncio, websockets

        async def go():
            async with websockets.connect("ws://127.0.0.1:8765/ws") as ws:
                await ws.send(json.dumps({"t": "arm_torque", "v": 1}))
                await asyncio.sleep(0.2)
                await ws.send(json.dumps({"t": "arm_joints", "j": [30, 0, 0, 0, 0], "grip": 20}))
                await asyncio.sleep(1.0)
        asyncio.run(go())
        s = self._state()
        self.assertTrue(s["tele"]["flags"]["arm_torque"])
        self.assertAlmostEqual(s["tele"]["servos"][0]["angle_deg"], 180.0, delta=1.0)


class TestAutonomy(unittest.TestCase):
    class DummyLink:
        def __init__(self):
            self.connected = True
            self.telemetry = {"flags": {"estop": False, "phys_estop": False, "btn_start": False, "btn_stop": False}}
            self.vel = (0.0, 0.0, 0.0)
            self.torque = False
            self.arm_targets = []

        def stop_motion(self):
            self.vel = (0.0, 0.0, 0.0)

        def set_velocity(self, vx, vy, wz):
            self.vel = (vx, vy, wz)

        def arm_torque(self, on):
            self.torque = bool(on)

        def arm_target(self, x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct):
            self.arm_targets.append((x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct))

    class DummyVision:
        def __init__(self):
            self.ready = True
            self.data = {"ready": True, "detected": False}

        def info(self):
            return self.data

    def test_full_autonomous_cycle_and_buttons(self):
        path = os.path.join(ROOT, "build", "auto_settings_test.json")
        if os.path.exists(path):
            os.remove(path)
        store = SettingsStore(path)
        link = self.DummyLink()
        vis = self.DummyVision()
        auto = AutonomyController(store, link, vis)

        # 1. Pemicu lewat tombol fisik START (pin 40)
        link.telemetry["flags"]["btn_start"] = True
        auto._step()
        link.telemetry["flags"]["btn_start"] = False
        self.assertEqual(auto.state, AutonomyController.PREPARE)

        # 2. PREPARE -> SEARCH
        auto._state_ts -= 0.5
        auto._step()
        self.assertEqual(auto.state, AutonomyController.SEARCH)
        auto._step()
        self.assertNotEqual(link.vel[2], 0.0)  # berputar mencari kotak

        # 3. SEARCH -> APPROACH saat kotak terlihat jauh (0.80 m)
        vis.data = {"ready": True, "detected": True, "distance_m": 0.80, "x_m": 0.15, "yaw_deg": 10.0}
        auto._step()
        self.assertEqual(auto.state, AutonomyController.APPROACH)
        auto._step()
        self.assertGreater(link.vel[0], 0.0)   # maju
        self.assertLess(link.vel[1], 0.0)      # geser kanan (karena x_m > 0 di kanan)

        # 4. APPROACH -> ALIGN saat kotak sudah dekat
        vis.data = {"ready": True, "detected": True, "distance_m": 0.38, "x_m": 0.0, "yaw_deg": 0.0}
        auto._step()
        self.assertEqual(auto.state, AutonomyController.ALIGN)
        for _ in range(5):
            auto._step()
        self.assertEqual(auto.state, AutonomyController.GRAB_OPEN)

        # 5. GRAB_OPEN -> GRAB_REACH -> GRAB_CLOSE -> LIFT -> DONE
        for expected in (AutonomyController.GRAB_REACH, AutonomyController.GRAB_CLOSE,
                         AutonomyController.LIFT, AutonomyController.DONE):
            auto._state_ts -= 1.5
            auto._step()
            self.assertEqual(auto.state, expected)

        self.assertEqual(link.vel, (0.0, 0.0, 0.0))
        self.assertGreaterEqual(len(link.arm_targets), 4)

        # 6. Uji tombol fisik STOP (pin 41) menghentikan mode otonom
        auto.start("Test")
        link.telemetry["flags"]["btn_stop"] = True
        auto._step()
        self.assertEqual(auto.state, AutonomyController.IDLE)


if __name__ == "__main__":
    unittest.main(verbosity=2)
