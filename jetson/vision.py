"""RealSense D435 + YOLO (best.pt): deteksi BoxRobocon, jarak, offset, yaw; hasil dalam JPEG untuk web."""
import logging
import threading
import time

import cv2
import numpy as np

from .geometry import estimate_box_pose

log = logging.getLogger("vision")


class Vision(threading.Thread):
    def __init__(self, model_path, target_class="BoxRobocon", conf=0.5, imgsz=640, jpeg_quality=70):
        super().__init__(daemon=True)
        self.model_path = model_path
        self.target_class = target_class
        self.conf = conf
        self.imgsz = imgsz
        self.jpeg_quality = jpeg_quality

        self._halt = threading.Event()
        self._cond = threading.Condition()
        self._jpeg = None
        self._seq = 0
        self.detection = {"detected": False}
        self.fps = 0.0
        self.error = None
        self.ready = False

    def stop(self):
        with self._cond:
            self._halt.set()
            self._cond.notify_all()

    def stopped(self) -> bool:
        return self._halt.is_set()

    # ------------------------------------------------------------ akses frame
    def wait_frame(self, last_seq=0, timeout=1.0):
        """Tunggu frame JPEG baru. Mengembalikan (seq, bytes) atau (last_seq, None)."""
        with self._cond:
            self._cond.wait_for(lambda: self._seq != last_seq or self._halt.is_set(), timeout)
            if self._halt.is_set() or self._seq == last_seq:
                return last_seq, None
            return self._seq, self._jpeg

    def info(self):
        return {"ready": self.ready, "error": self.error, "fps": round(self.fps, 1), **self.detection}

    # ------------------------------------------------------------ loop utama
    def run(self):
        try:
            import pyrealsense2 as rs
            from ultralytics import YOLO

            log.info("Memuat model YOLO %s ...", self.model_path)
            model = YOLO(self.model_path)
            log.info("Kelas model: %s", model.names)

            pipeline = rs.pipeline()
            cfg = rs.config()
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            profile = pipeline.start(cfg)
            depth_scale = profile.get_device().first_depth_sensor().get_depth_scale()
            align = rs.align(rs.stream.color)
            self.ready = True
            log.info("RealSense siap.")
        except Exception as e:  # noqa: BLE001
            self.error = f"{type(e).__name__}: {e}"
            log.error("Vision gagal start: %s", self.error)
            return

        t_prev = time.time()
        try:
            while not self._halt.is_set():
                frames = align.process(pipeline.wait_for_frames(5000))
                color = frames.get_color_frame()
                depth = frames.get_depth_frame()
                if not color:
                    continue
                img = np.asanyarray(color.get_data())
                depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * depth_scale if depth else None

                res = model.predict(img, conf=self.conf, imgsz=self.imgsz, verbose=False)[0]

                best = None
                for b in res.boxes:
                    if model.names[int(b.cls[0])] == self.target_class:
                        c = float(b.conf[0])
                        if best is None or c > best[0]:
                            best = (c, b.xyxy[0].tolist())

                det = {"detected": best is not None}
                if best is not None:
                    det["conf"] = round(best[0], 2)
                    det["bbox"] = [round(v) for v in best[1]]
                    if depth_m is not None:
                        intr = color.profile.as_video_stream_profile().intrinsics
                        pose = estimate_box_pose(depth_m, best[1], intr.fx, intr.fy, intr.ppx, intr.ppy)
                        if pose:
                            det.update(pose)
                self.detection = det

                out = res.plot()
                self._draw_status(out, det)
                ok, enc = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    with self._cond:
                        self._jpeg = enc.tobytes()
                        self._seq += 1
                        self._cond.notify_all()

                now = time.time()
                self.fps = 0.9 * self.fps + 0.1 * (1.0 / max(now - t_prev, 1e-3))
                t_prev = now
        except Exception as e:  # noqa: BLE001
            self.error = f"{type(e).__name__}: {e}"
            log.exception("Loop vision berhenti")
        finally:
            self.ready = False
            try:
                pipeline.stop()
            except Exception:
                pass

    def _draw_status(self, img, det):
        ok = det.get("detected")
        color = (0, 220, 0) if ok else (0, 0, 255)
        cv2.putText(img, "TERDETEKSI" if ok else "TIDAK TERDETEKSI", (14, 34),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.9, color, 2, cv2.LINE_AA)
        if ok and "distance_m" in det:
            yaw = det.get("yaw_deg")
            txt = f"jarak {det['distance_m']:.2f} m   x {det['x_m']:+.2f} m   yaw " + \
                  ("--" if yaw is None else f"{yaw:+.1f} deg")
            cv2.putText(img, txt, (14, 64), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
