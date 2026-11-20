"""Server web robot: stream kamera, kontrol, konfigurasi roda, pengaturan kecepatan, lengan.

Jalankan:  python -m jetson.app --due-port /dev/ttyACM0 --model model/best.pt
Buka dari laptop: http://<ip-jetson>:8000
"""
import argparse
import asyncio
import json
import logging
import os
import threading
from contextlib import asynccontextmanager

import uvicorn
from fastapi import Body, FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse, JSONResponse, StreamingResponse

from .autonomy import AutonomyController
from .due_link import DueLink
from .settings import SettingsError, SettingsStore

log = logging.getLogger("app")
HERE = os.path.dirname(os.path.abspath(__file__))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def create_app(store: SettingsStore, link, vision, auto: AutonomyController = None,
               stop_event: threading.Event = None) -> FastAPI:
    if stop_event is None:
        stop_event = threading.Event()
    if auto is None:
        auto = AutonomyController(store, link, vision)
        auto.start_worker()

    @asynccontextmanager
    async def lifespan(_app):
        yield
        stop_event.set()
        auto.stop_worker()
        if link:
            link.stop()
        if vision:
            vision.stop()
            vision.join(timeout=2.0)

    app = FastAPI(title="Robot Robocon", lifespan=lifespan)

    def snapshot():
        return {
            "link": link.status() if link else {"connected": False, "port": None},
            "tele": link.telemetry if link else None,
            "vision": vision.info() if vision else {"ready": False, "error": "kamera dimatikan"},
            "auto": auto.status(),
        }

    def push_config():
        if link:
            link.send_config()

    # ------------------------------------------------------------ halaman & video
    @app.get("/")
    def index():
        return FileResponse(os.path.join(HERE, "static", "index.html"))

    @app.get("/video")
    def video():
        if vision is None:
            raise HTTPException(404, "kamera dimatikan")

        def gen():
            seq = 0
            while not (stop_event.is_set() or vision.stopped()):
                seq, jpg = vision.wait_frame(seq, timeout=0.5)
                if jpg is None:
                    continue
                yield (b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                       + str(len(jpg)).encode() + b"\r\n\r\n" + jpg + b"\r\n")

        return StreamingResponse(gen(), media_type="multipart/x-mixed-replace; boundary=frame")

    # ------------------------------------------------------------ REST
    @app.get("/api/state")
    def api_state():
        return snapshot()

    @app.get("/api/settings")
    def get_settings():
        return store.get()

    @app.post("/api/settings")
    def post_settings(body: dict = Body(...)):
        try:
            data = store.update(body)
        except SettingsError as e:
            return JSONResponse({"error": str(e)}, status_code=400)
        push_config()
        return data

    @app.post("/api/settings/reset")
    def reset_settings():
        data = store.reset()
        push_config()
        return data

    # ------------------------------------------------------------ WebSocket kontrol
    def handle(msg: dict):
        t = msg.get("t")
        s = store.get()
        if t == "auto_start":
            auto.start("Web UI")
            return
        if t == "auto_stop":
            auto.stop("Dihentikan dari Web UI")
            return
        if t == "vel":
            if auto.is_active():
                auto.stop("Diambil alih kontrol manual")
            if link is None:
                return
            scale = clamp(float(msg.get("scale", 1.0)), 0.0, 1.0)
            vx = clamp(float(msg.get("vx", 0)), -1, 1) * s["speed"]["max_vx"] * scale
            vy = clamp(float(msg.get("vy", 0)), -1, 1) * s["speed"]["max_vy"] * scale
            wz = clamp(float(msg.get("wz", 0)), -1, 1) * s["speed"]["max_wz"] * scale
            link.set_velocity(vx, vy, wz)
        elif t == "stop":
            if not auto.is_active():
                link and link.stop_motion()
        elif t == "estop":
            if bool(msg.get("v")):
                auto.stop("E-Stop ditekan")
            link and link.estop(bool(msg.get("v")))
        elif t == "test":
            if auto.is_active():
                auto.stop("Mode tes roda dimulai")
            if link is None:
                return
            d = clamp(int(msg.get("dir", 0)), -1, 1)
            pwm = d * int(s["speed"]["test_pwm"])
            link.wheel_test(int(clamp(int(msg.get("wheel", 0)), 0, 3)), pwm, bool(msg.get("raw")))
        elif t == "arm_torque":
            link and link.arm_torque(bool(msg.get("v")))
        elif t == "arm_home":
            link and link.arm_home()
        elif t == "arm_joints":
            j = [clamp(float(v), -180, 180) for v in msg.get("j", [0] * 5)][:5]
            link and link.arm_joints(j, int(clamp(float(msg.get("grip", 0)), 0, 100)))
        elif t == "arm_target":
            link and link.arm_target(
                float(msg.get("x", 0)), float(msg.get("z", 0)), float(msg.get("phi", 0)),
                float(msg.get("yaw", 0)), float(msg.get("roll", 0)),
                int(clamp(float(msg.get("grip", 0)), 0, 100)))

    @app.websocket("/ws")
    async def ws_endpoint(ws: WebSocket):
        await ws.accept()

        async def sender():
            while not stop_event.is_set():
                await ws.send_text(json.dumps(snapshot()))
                await asyncio.sleep(0.1)
            try:
                await ws.close()
            except Exception:
                pass

        task = asyncio.create_task(sender())
        try:
            while True:
                raw = await ws.receive_text()
                try:
                    handle(json.loads(raw))
                except (ValueError, TypeError, KeyError) as e:
                    log.warning("pesan WS tidak valid: %s (%s)", raw[:100], e)
        except WebSocketDisconnect:
            pass
        finally:
            task.cancel()
            if link and not auto.is_active():
                link.stop_motion()      # klien putus -> robot berhenti (bila tidak sedang otonom)

    return app


def main():
    ap = argparse.ArgumentParser(description="Server web robot Robocon")
    ap.add_argument("--due-port", default="/dev/ttyACM0")
    ap.add_argument("--no-due", action="store_true", help="jalan tanpa Arduino Due (hanya kamera/UI)")
    ap.add_argument("--model", default=os.path.abspath(os.path.join(HERE, "..", "model", "best.pt")))
    ap.add_argument("--target-class", default="BoxRobocon")
    ap.add_argument("--conf", type=float, default=0.5)
    ap.add_argument("--no-vision", action="store_true", help="jalan tanpa kamera/YOLO")
    ap.add_argument("--settings", default=os.path.join(HERE, "..", "settings.json"))
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8000)
    args = ap.parse_args()

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s")
    store = SettingsStore(os.path.abspath(args.settings))

    link = None
    if not args.no_due:
        link = DueLink(args.due_port, config_provider=store.get)
        link.start()

    vision = None
    if not args.no_vision:
        from .vision import Vision
        vision = Vision(args.model, args.target_class, args.conf)
        vision.start()

    stop_event = threading.Event()
    app = create_app(store, link, vision, stop_event=stop_event)
    cfg = uvicorn.Config(app, host=args.host, port=args.port, log_level="warning",
                         timeout_graceful_shutdown=2)
    srv = uvicorn.Server(cfg)
    orig_exit = srv.handle_exit

    def _on_exit(sig, frame):
        stop_event.set()
        if vision:
            vision.stop()
        orig_exit(sig, frame)

    srv.handle_exit = _on_exit
    try:
        srv.run()
    finally:
        stop_event.set()
        if link:
            link.stop()
        if vision:
            vision.stop()
            vision.join(timeout=2.0)


if __name__ == "__main__":
    main()
