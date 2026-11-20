"""Geometri kotak dari depth: jarak, offset lateral, dan sudut yaw bidang muka kotak.

Kerangka kamera RealSense: X kanan, Y bawah, Z maju.
yaw_deg > 0  : sisi KANAN muka kotak lebih jauh dari kamera (kotak miring ke kanan).
yaw_deg = 0  : muka kotak sejajar bidang kamera (robot lurus menghadap kotak).
"""
import math

import numpy as np


def estimate_box_pose(depth_m: np.ndarray, bbox, fx, fy, ppx, ppy):
    """depth_m: array HxW (meter, 0 = tak valid) yang sudah di-align ke gambar warna.
    bbox: (x1, y1, x2, y2) piksel. Mengembalikan dict atau None bila depth tak cukup."""
    h_img, w_img = depth_m.shape[:2]
    x1, y1, x2, y2 = [int(round(v)) for v in bbox]
    x1, x2 = max(0, x1), min(w_img - 1, x2)
    y1, y2 = max(0, y1), min(h_img - 1, y2)
    bw, bh = x2 - x1, y2 - y1
    if bw < 10 or bh < 10:
        return None

    # --- jarak: median patch di tengah bbox ---
    cx0, cx1 = x1 + int(0.4 * bw), x1 + int(0.6 * bw) + 1
    cy0, cy1 = y1 + int(0.4 * bh), y1 + int(0.6 * bh) + 1
    patch = depth_m[cy0:cy1, cx0:cx1]
    valid = patch[patch > 0]
    if valid.size < 20:
        return None
    z = float(np.median(valid))

    u_c = (x1 + x2) / 2.0
    v_c = (y1 + y2) / 2.0
    x_lat = (u_c - ppx) / fx * z
    y_lat = (v_c - ppy) / fy * z

    # --- yaw: irisan horizontal di tengah tinggi bbox, tiap kolom median depth ---
    r0, r1 = y1 + int(0.40 * bh), y1 + int(0.60 * bh) + 1
    cols = np.arange(x1 + int(0.10 * bw), x2 - int(0.10 * bw) + 1, 2)
    us, zs = [], []
    for c in cols:
        band = depth_m[r0:r1, c]
        band = band[band > 0]
        if band.size >= 3:
            zc = float(np.median(band))
            if abs(zc - z) < 0.15:          # buang kolom tepi/latar belakang
                us.append(c)
                zs.append(zc)
    yaw = None
    if len(us) >= 8:
        us = np.asarray(us, dtype=np.float64)
        zs = np.asarray(zs, dtype=np.float64)
        xs = (us - ppx) / fx * zs
        if np.ptp(xs) > 0.02:
            a, _ = np.polyfit(xs, zs, 1)     # z = a*x + b
            yaw = math.degrees(math.atan(a))

    return {
        "distance_m": round(z, 3),
        "x_m": round(x_lat, 3),
        "y_m": round(y_lat, 3),
        "yaw_deg": None if yaw is None else round(yaw, 1),
    }
