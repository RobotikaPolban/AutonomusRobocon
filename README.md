# Robot Robocon — Arduino Due + Jetson Orin Nano

```
firmware/due_robot/   Sketch Arduino Due (buka due_robot.ino)
  config.h            SEMUA pin, geometri, batas mutlak  <-- edit di sini
  protocol.h          format paket (sama dgn jetson/protocol.py)
  kinematics.h        mekanum + IK planar lengan
  runtime.h           konfigurasi dari UI + pemotongan ke batas mutlak
  wheels.h            Cytron + encoder quadrature + PID + odometri
  dynamixel_ax.h      driver AX-18A (protokol 1.0, half-duplex)
  arm.h               lengan 6 servo
jetson/               Program Jetson
  app.py              server web (FastAPI), WebSocket kontrol, stream MJPEG
  due_link.py         serial ke Due (auto-reconnect, kirim ulang config)
  vision.py/geometry.py   RealSense + YOLO + jarak/offset/yaw kotak
  settings.py         pengaturan JSON (settings.json)
  static/index.html   UI
model/                Tempat simpan file model YOLO (default: best.pt, di-ignore Git)
tools/fake_due.py     Due tiruan (pty) untuk uji UI tanpa hardware
```

## Firmware
1. Arduino IDE: install board *Arduino SAM Boards (32-bits ARM Cortex-M3) → Arduino Due*. **Tidak perlu install library tambahan** (driver Cytron & Dynamixel AX-18A sudah bawaan di dalam sketch).
2. Buka `firmware/due_robot/due_robot.ino` di Arduino IDE. Edit `config.h` bila perlu: pin, `WHEEL_*`, `ENC_PPR`, `GEAR_RATIO`, `ARM_*` (batas sendi, panjang link, pose home), batas mutlak `HARD_*`.
3. Pilih board **Arduino Due (Programming Port)** (atau Native USB Port), pilih Port COM yang sesuai, lalu klik **Upload**. Link komunikasi ke Jetson/PC mendukung **Native USB Port** maupun **Programming Port** secara otomatis.

## Jetson
Simpan file model YOLO Anda di folder `model/` dengan nama `best.pt` (`model/best.pt`) — isi folder ini di-ignore oleh Git, jadi salin manual ke Jetson (mis. via `scp`).
```
pip install -r requirements.txt
python -m jetson.app --due-port /dev/ttyACM0
# (default model: model/best.pt — gunakan --model <path> bila lokasi berbeda)
# buka http://<ip-jetson>:8000 dari laptop
```
Opsi: `--no-vision` (tanpa kamera), `--no-due` (tanpa Due), `--target-class`, `--conf`.
Uji UI tanpa hardware: `python tools/fake_due.py` lalu `python -m jetson.app --no-vision --due-port <path yang dicetak>`.

## Urutan bring-up (aman)
1. Roda diangkat. Tab **Roda** → tes tiap roda (Maju): atur *Kanal fisik*, *Inv. motor*, *Inv. encoder* sampai roda berputar maju dan ticks bertambah → Simpan.
2. Tab **Kontrol** dengan skala rendah: maju/geser/putar harus sesuai arah. Bila geser/putar salah padahal maju benar, cek pemetaan roda (FL/FR/RL/RR).
3. Tab **Kecepatan**: tuning Kp/Ki dari kecil; naikkan kecepatan maks bertahap. Cek `WHEEL_MAX_OMEGA` di config.h.
4. Lengan: isi `ARM_ZERO_DEG`, `ARM_SIGN`, batas sendi dulu. Torsi ON (goal otomatis = posisi sekarang, tidak melompat) → gerakkan slider kecil → uji target kartesian.

## Keselamatan yang sudah ada
- Watchdog Due 200 ms: tanpa CMD_VEL roda berhenti. UI putus / tombol dilepas → Jetson mengirim nol.
- E-stop: tombol UI, spasi, dan pin fisik (latched; dilepas dari UI setelah tombol fisik dilepas). Lengan menahan posisi, roda berhenti.
- Semua nilai dari UI dipotong ke `HARD_*` di Due; target lengan di luar batas sendi/jangkauan ditolak (flag `ik_fail`).
- Tes roda otomatis berhenti 300 ms setelah tombol dilepas dan dibatasi `HARD_MAX_TEST_PWM`.
- Web UI tidak memakai login: jalankan hanya di jaringan tertutup robot.

## Mode Otonom Terintegrasi (`jetson/autonomy.py`)
Alur otomatis penuh sudah terintegrasi di tab **Otonom** pada Web UI maupun melalui tombol fisik di robot:
1. **`PREPARE`**: Menyalakan torsi lengan dan memposisikan lengan di atas dengan gripper terbuka agar tidak menghalangi kamera.
2. **`SEARCH`**: Berputar perlahan mencari `BoxRobocon` hingga terdeteksi kamera RealSense + YOLO.
3. **`APPROACH`**: Mendekati kotak secara holonomik (`vx`, `vy`, `wz`) sambil menjaga kotak di tengah pandangan kamera.
4. **`ALIGN`**: Meluruskan posisi (`distance_m`, `x_m`) dan sudut hadap (`yaw_deg`) tepat tegak lurus di depan kotak.
5. **`GRAB_OPEN` → `GRAB_REACH` → `GRAB_CLOSE` → `LIFT` → `DONE`**: Menghitung koordinat kartesian kotak terhadap bahu lengan, menjulurkan gripper dari depan, menjepit kotak, mengangkatnya, lalu berhenti dengan aman.
- **Cara mulai/berhenti**: Klik **MULAI OTONOM / HENTIKAN OTONOM** di tab **Otonom** Web UI, atau tekan tombol fisik **`BUTTON_START` (pin 40)** / **`BUTTON_STOP` (pin 41)** di robot. Semua parameter jarak dan offset kamera↔bahu lengan dapat diatur langsung dari tab **Otonom**.

## Tes tanpa hardware
`./run_all_tests.sh` — logika firmware di PC, cek kompilasi sketch dengan stub, tes protokol C++ ↔ Python, geometri depth, dan end-to-end web ↔ Due tiruan.

## Dokumentasi Fungsi
Referensi lengkap setiap fungsi, kelas, endpoint, dan event handler tersedia di folder `docs/`:
- [docs/README.md](docs/README.md) — Arsitektur sistem, frekuensi kerja, konvensi koordinat, dan indeks dokumentasi
- [docs/firmware.md](docs/firmware.md) — Seluruh fungsi firmware Arduino Due (`firmware/due_robot/`)
- [docs/jetson.md](docs/jetson.md) — Seluruh fungsi & endpoint program Jetson (`jetson/`)
- [docs/web_ui.md](docs/web_ui.md) — Seluruh fungsi JavaScript & event handler Web UI (`jetson/static/index.html`)
- [docs/tools_and_tests.md](docs/tools_and_tests.md) — Simulator `fake_due.py`, suite uji C++/Python, dan stub kompilasi
