# Dokumentasi Referensi Fungsi — Robot Robocon

Dokumentasi ini merinci **setiap fungsi, metode kelas, endpoint HTTP/WebSocket, dan event handler** di seluruh basis kode Robot Robocon (Arduino Due + Jetson Orin Nano + Web UI + Simulator & Pengujian).

## Daftar Dokumen

| Dokumen | Cakupan |
| :--- | :--- |
| [firmware.md](./firmware.md) | Seluruh fungsi, kelas, dan struktur data firmware Arduino Due (`firmware/due_robot/`: `config.h`, `protocol.h`, `kinematics.h`, `runtime.h`, `wheels.h`, `dynamixel_ax.h`, `arm.h`, `due_robot.ino`) |
| [jetson.md](./jetson.md) | Seluruh fungsi, kelas, dan endpoint server pada program Jetson (`jetson/`: `protocol.py`, `settings.py`, `due_link.py`, `geometry.py`, `vision.py`, `autonomy.py`, `app.py`) |
| [web_ui.md](./web_ui.md) | Seluruh fungsi JavaScript, event handler, serta format pesan WebSocket/REST pada antarmuka web (`jetson/static/index.html`) |
| [tools_and_tests.md](./tools_and_tests.md) | Simulator Arduino Due tiruan (`tools/fake_due.py`), pengujian C++ & Python (`tests/host_test.cpp`, `tests/test_python.py`), dan stub kompilasi (`tests/stubs/`) |

---

## Arsitektur Sistem & Alur Data

Semua aktuator (4 motor mekanum Cytron, 4 encoder, 6 servo Dynamixel AX-18A, 8 relay daya, tombol fisik, dan E-Stop) dikendalikan secara real-time oleh **Arduino Due**. **Jetson Orin Nano** menjalankan visi komputer (RealSense D435 + YOLO), logika otonom tingkat tinggi, penyimpanan konfigurasi JSON, serta server web FastAPI.

```mermaid
flowchart LR
    UI["Web UI (index.html)<br/>Kontrol, Otonom, Kalibrasi"] <-->|"REST /api/* & WS /ws (10 Hz)<br/>MJPEG /video"| APP["jetson/app.py<br/>FastAPI Server"]
    APP <--> SETTINGS["jetson/settings.py<br/>SettingsStore (JSON)"]
    APP <--> AUTO["jetson/autonomy.py<br/>AutonomyController (20 Hz)"]
    VISION["jetson/vision.py + geometry.py<br/>RealSense D435 + YOLO"] -->|"Deteksi & Pose 3D"| AUTO
    VISION -->|"Frame JPEG + Info"| APP
    APP -->|"Perintah Manual / Config"| LINK["jetson/due_link.py<br/>DueLink (TX 25 Hz / RX)"]
    AUTO -->|"CMD_VEL & ARM_TARGET"| LINK
    LINK <-->|"Serial Biner + CRC8<br/>(protocol.py ↔ protocol.h)"| DUE["firmware/due_robot/due_robot.ino<br/>Loop Utama Due"]
    DUE --> WHEELS["wheels.h + kinematics.h<br/>PID 100 Hz, Encoder ISR, Odometri"]
    DUE --> ARM["arm.h + dynamixel_ax.h<br/>IK Planar 3-Link + AX-18A Bus"]
    DUE --> IO["Relay (pin 25–32),<br/>Tombol START/STOP (40/41),<br/>E-Stop (42), LED (13)"]
```

---

## Ringkasan Subsistem & Frekuensi Kerja

| Subsistem | Lokasi | Laju / Perioda | Tanggung Jawab Utama |
| :--- | :--- | :--- | :--- |
| Kontrol Roda & Odometri | `firmware/due_robot/wheels.h` | `100 Hz` (`PID_PERIOD_US = 10000`) | Baca encoder via ISR, filter kecepatan sudut, odometri mekanum, ramp percepatan, PID + feed-forward |
| Polling Servo Lengan | `firmware/due_robot/arm.h` | 1 servo / `5 ms` (~`30 ms` per siklus) | Baca posisi, beban, suhu, dan error 6 servo AX-18A secara bergilir |
| Refresh Goal Servo | `firmware/due_robot/arm.h` | `1 Hz` (`ARM_REFRESH_MS = 1000`) | Mengirim ulang target posisi & kecepatan servo saat torsi aktif dan tidak E-Stop |
| Telemetri Due → Jetson | `firmware/due_robot/due_robot.ino` | `20 Hz` (`TELEMETRY_MS = 50`) | Mengirim ticks, RPM, odometri, status 6 servo, dan bitmask flags |
| Watchdog Roda Due | `firmware/due_robot/wheels.h` | Timeout `200 ms` (`WATCHDOG_MS`) | Menghentikan roda otomatis jika tidak ada `MSG_CMD_VEL` baru |
| TX Serial Jetson → Due | `jetson/due_link.py` | `25 Hz` (`TX_PERIOD_S = 0.04`) | Mengirim `MSG_CMD_VEL` kontinu; otomatis `0` jika perintah mandek `> 0.4 s` |
| State Machine Otonom | `jetson/autonomy.py` | `20 Hz` (`period = 0.05`) | Menjalankan alur `PREPARE → SEARCH → APPROACH → ALIGN → GRAB_* → LIFT → DONE` |
| Pipeline Visi | `jetson/vision.py` | Hingga `30 FPS` (RealSense) | Inferensi YOLO, estimasi pose kotak (`distance_m`, `x_m`, `y_m`, `yaw_deg`), encoding JPEG |
| Push Status WebSocket | `jetson/app.py` | `10 Hz` (`asyncio.sleep(0.1)`) | Mengirim snapshot status link, telemetri, visi, dan otonom ke klien Web UI |
| Tick Kontrol Manual UI | `jetson/static/index.html` | `20 Hz` (`setInterval(50)`) | Mengirim vektor kecepatan keyboard/tombol selama ditahan |

---

## Konvensi Sistem Koordinat

| Domain | Konvensi Sumbu & Arah Positif |
| :--- | :--- |
| **Base Mekanum** (`kinematics.h`, `wheels.h`, `autonomy.py`) | Roda logis: `0=FL`, `1=FR`, `2=RL`, `3=RR`. `vx > 0` maju, `vy > 0` geser kiri, `wz > 0` putar berlawanan arah jarum jam (CCW). |
| **Kamera RealSense** (`geometry.py`, `vision.py`) | `X` ke kanan, `Y` ke bawah, `Z` (`distance_m`) maju ke depan. `yaw_deg > 0` berarti sisi kanan muka kotak lebih jauh dari kamera; `yaw_deg = 0` berarti robot menghadap tegak lurus muka kotak. |
| **Lengan 6-Servo** (`config.h`, `kinematics.h`, `arm.h`) | Kerangka bahu (mm): `x` ke depan, `z` ke atas. `phi_deg`: pitch ujung gripper dari horizontal (`0°` mendatar, `-90°` ke bawah). Sendi `0..5`: `0=yaw dasar`, `1=bahu (θ₁ absolut dari horizontal)`, `2=siku (θ₂ relatif)`, `3=pitch pergelangan (θ₃ relatif)`, `4=roll pergelangan`, `5=gripper (0% terbuka .. 100% tertutup)`. |
