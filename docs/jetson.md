# Dokumentasi Fungsi — Program Jetson (`jetson/`)

Dokumen ini mendokumentasikan setiap fungsi, metode kelas, endpoint HTTP, dan handler WebSocket pada paket Python [`jetson/`](../jetson/).

## Daftar Isi

1. [`jetson/protocol.py`](#1-jetsonprotocolpy--encoder-decoder--parser-paket-serial)
2. [`jetson/settings.py`](#2-jetsonsettingspy--validasi--penyimpanan-pengaturan-json)
3. [`jetson/due_link.py`](#3-jetsondue_linkpy--manajemen-koneksi-serial-ke-arduino-due)
4. [`jetson/geometry.py`](#4-jetsongeometrypy--estimasi-pose-3d-kotak-dari-depth)
5. [`jetson/vision.py`](#5-jetsonvisionpy--pipeline-realsense-d435--yolo)
6. [`jetson/autonomy.py`](#6-jetsonautonomypy--state-machine-otonom-terintegrasi)
7. [`jetson/app.py`](#7-jetsonapppy--server-web-fastapi-websocket--cli)

---

## 1. `jetson/protocol.py` — Encoder, Decoder & Parser Paket Serial

Berkas [`jetson/protocol.py`](../jetson/protocol.py) adalah implementasi sisi Python untuk protokol biner yang sama persis dengan [`firmware/due_robot/protocol.h`](../firmware/due_robot/protocol.h) (`[0xAA][0x55][LEN][TYPE][PAYLOAD][CRC8]`, little-endian). Berkas ini juga mendefinisikan `struct.Struct` untuk `CMD_VEL` (12 B), `ARM_TARGET` (21 B), `ARM_JOINTS` (11 B), `CONFIG` (41 B), `WHEEL_TEST` (4 B), `TELEMETRY` (82 B), dan pemetaan bit flag `FLAG_NAMES`.

### `crc8`

- **Lokasi:** [`protocol.py#L49-L54`](../jetson/protocol.py#L49-L54)
- **Tanda tangan:** `crc8(data: bytes, crc: int = 0) -> int`
- **Deskripsi:** Menghitung checksum CRC-8 (polinomial `0x07`) atas urutan byte `data`, melanjutkan dari nilai awal `crc`.
- **Parameter:** `data` (`bytes`), `crc` (nilai awal, default `0`).
- **Nilai kembali:** Integer 8-bit (`0..255`).

### `encode`

- **Lokasi:** [`protocol.py#L57-L61`](../jetson/protocol.py#L57-L61)
- **Tanda tangan:** `encode(msg_type: int, payload: bytes = b"") -> bytes`
- **Deskripsi:** Membungkus `msg_type` dan `payload` ke dalam frame protokol lengkap dengan header `0xAA 0x55`, panjang payload, dan 1 byte CRC-8. Melempar `ValueError` jika `len(payload) > MAX_PAYLOAD` (100 byte).
- **Parameter:** `msg_type` (`MSG_*`), `payload` (`bytes`, default kosong).
- **Nilai kembali:** Frame siap kirim (`bytes`).

### Kelas `FrameParser`

#### `FrameParser.__init__`

- **Lokasi:** [`protocol.py#L67-L73`](../jetson/protocol.py#L67-L73)
- **Tanda tangan:** `__init__(self)`
- **Deskripsi:** Menginisialisasi mesin keadaan parser (`_st = 0`), buffer payload `_buf`, CRC berjalan `_crc`, dan penghitung kesalahan `crc_errors = 0`.

#### `FrameParser.feed`

- **Lokasi:** [`protocol.py#L75-L110`](../jetson/protocol.py#L75-L110)
- **Tanda tangan:** `feed(self, data: bytes) -> list[tuple[int, bytes]]`
- **Deskripsi:** Memproses potongan byte dari aliran serial (tahan terhadap frame terpotong maupun byte *noise* di antara frame). Setiap frame yang lulus pemeriksaan CRC-8 ditambahkan ke daftar keluaran; bila CRC gagal, `self.crc_errors` bertambah 1.
- **Parameter:** `data`: Potongan byte dari serial.
- **Nilai kembali:** Daftar tuple `(msg_type, payload_bytes)` untuk setiap frame valid yang selesai di potongan tersebut.

### Fungsi Helper Pengemasan (`pack_*`)

| Fungsi | Lokasi | Tanda Tangan | Keterangan |
| :--- | :--- | :--- | :--- |
| `pack_cmd_vel` | [`protocol.py#L114-L115`](../jetson/protocol.py#L114-L115) | `pack_cmd_vel(vx, vy, wz) -> bytes` | Mengemas `MSG_CMD_VEL` (`vx, vy` m/s, `wz` rad/s sebagai 3 float). |
| `pack_wheel_test` | [`protocol.py#L118-L119`](../jetson/protocol.py#L118-L119) | `pack_wheel_test(wheel, pwm, raw=False) -> bytes` | Mengemas `MSG_WHEEL_TEST` (`wheel` 0..3, `pwm` int16, `raw` 0/1). |
| `pack_estop` | [`protocol.py#L122-L123`](../jetson/protocol.py#L122-L123) | `pack_estop(on) -> bytes` | Mengemas `MSG_ESTOP` (payload 1 byte: `1` pasang, `0` lepas). |
| `pack_arm_torque` | [`protocol.py#L126-L127`](../jetson/protocol.py#L126-L127) | `pack_arm_torque(on) -> bytes` | Mengemas `MSG_ARM_TORQUE` (payload 1 byte: `1` ON, `0` OFF). |
| `pack_arm_home` | [`protocol.py#L130-L131`](../jetson/protocol.py#L130-L131) | `pack_arm_home() -> bytes` | Mengemas `MSG_ARM_HOME` tanpa payload. |
| `pack_heartbeat` | [`protocol.py#L134-L135`](../jetson/protocol.py#L134-L135) | `pack_heartbeat() -> bytes` | Mengemas `MSG_HEARTBEAT` tanpa payload. |
| `pack_arm_joints` | [`protocol.py#L138-L140`](../jetson/protocol.py#L138-L140) | `pack_arm_joints(joints_deg, grip_pct) -> bytes` | Mengemas `MSG_ARM_JOINTS`: mengonversi 5 sudut derajat ke `int16` satuan `0.1°` (di-clamp ke `[-32768, 32767]`) dan `grip_pct` ke `0..100`. |
| `pack_arm_target` | [`protocol.py#L143-L145`](../jetson/protocol.py#L143-L145) | `pack_arm_target(x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct) -> bytes` | Mengemas `MSG_ARM_TARGET` (5 float + 1 byte `grip_pct` di-clamp `0..100`). |
| `pack_config` | [`protocol.py#L148-L160`](../jetson/protocol.py#L148-L160) | `pack_config(s: dict) -> bytes` | Mengonversi dict pengaturan dari `settings.py` (memaketkan daftar bit `invert_motor` & `invert_enc` menjadi bitmask, plus `map`, PID, kecepatan, akselerasi, `test_pwm`, dan parameter lengan) menjadi paket `MSG_CONFIG` 41 byte. |

### Fungsi Dekode

#### `servo_raw_to_deg`

- **Lokasi:** [`protocol.py#L164-L165`](../jetson/protocol.py#L164-L165)
- **Tanda tangan:** `servo_raw_to_deg(raw: int) -> float`
- **Deskripsi:** Mengonversi nilai posisi raw Dynamixel AX-18A (`0..1023`) menjadi derajat (`0.0..300.0°`).

#### `decode_telemetry`

- **Lokasi:** [`protocol.py#L168-L201`](../jetson/protocol.py#L168-L201)
- **Tanda tangan:** `decode_telemetry(payload: bytes) -> dict`
- **Deskripsi:** Membongkar payload 82 byte `MSG_TELEMETRY` menjadi dictionary Python siap JSON:
  - `t_ms`: timestamp millis Due.
  - `ticks`: list 4 integer tick encoder (FL, FR, RL, RR).
  - `rpm`: list 4 float RPM (dibulatkan 2 desimal).
  - `odom`: `{"x", "y", "th_deg"}` (radian dikonversi ke derajat).
  - `servos`: list 6 dict (`id`, `pos_raw`, `angle_deg`, `load_pct` dengan bit 10 sebagai tanda arah negatif, `temp_c`, `comm_err`, `hw_err`).
  - `flags_raw` (`int`) & `flags` (dict boolean per nama di `FLAG_NAMES`).

---

## 2. `jetson/settings.py` — Validasi & Penyimpanan Pengaturan JSON

Berkas [`jetson/settings.py`](../jetson/settings.py) menyimpan konstanta `DEFAULTS`, batas validasi Jetson `LIMITS`, exception `SettingsError(ValueError)`, dan penyimpanan aman-thread `SettingsStore`.

### `_merge`

- **Lokasi:** [`settings.py#L81-L88`](../jetson/settings.py#L81-L88)
- **Tanda tangan:** `_merge(base: dict, new: dict) -> dict`
- **Deskripsi:** Melakukan penggabungan (*deep merge*) rekursif dari `new` ke salinan `base`. Hanya kunci yang sudah dikenal di `base` yang disalin (kunci asing diabaikan).
- **Nilai kembali:** Dictionary baru hasil gabungan.

### `validate`

- **Lokasi:** [`settings.py#L91-L111`](../jetson/settings.py#L91-L111)
- **Tanda tangan:** `validate(s: dict) -> dict`
- **Deskripsi:** Memvalidasi dan menormalisasi seluruh struktur pengaturan:
  - Memastikan `wheels.invert_motor` dan `wheels.invert_enc` adalah list berisi 4 elemen lalu menormalisasi ke `0`/`1`.
  - Memastikan `wheels.map` adalah permutasi persis dari `[0, 1, 2, 3]`.
  - Memeriksa semua parameter numerik pada `speed`, `pid`, `arm`, dan `autonomy` terhadap `LIMITS` (menolak non-angka, `NaN`, atau nilai di luar `[lo, hi]`) serta mempertahankan tipe `int` atau `float` sesuai `DEFAULTS`.
- **Error:** Melempar `SettingsError` dengan pesan deskriptif bila tidak valid.
- **Nilai kembali:** Dictionary `s` yang telah dinormalisasi.

### Kelas `SettingsStore`

Penyimpanan pengaturan thread-safe berbasis file JSON (default `settings.json`).

#### `SettingsStore.__init__`

- **Lokasi:** [`settings.py#L115-L119`](../jetson/settings.py#L115-L119)
- **Tanda tangan:** `__init__(self, path: str)`
- **Deskripsi:** Menyimpan path file JSON, membuat `threading.Lock`, menginisialisasi data dari `DEFAULTS`, lalu memanggil `self.load()`.

#### `SettingsStore.load`

- **Lokasi:** [`settings.py#L121-L130`](../jetson/settings.py#L121-L130)
- **Tanda tangan:** `load(self)`
- **Deskripsi:** Membaca file JSON dari `self.path`, menggabungkannya dengan `DEFAULTS`, dan memvalidasinya. Jika file belum ada, memakai `DEFAULTS` tanpa error. Jika isi file korup/tidak valid, mencetak peringatan dan kembali ke `DEFAULTS`.

#### `SettingsStore.get`

- **Lokasi:** [`settings.py#L132-L134`](../jetson/settings.py#L132-L134)
- **Tanda tangan:** `get(self) -> dict`
- **Deskripsi:** Mengembalikan *deep copy* pengaturan saat ini di bawah `self._lock` agar pemanggil tidak dapat memodifikasi state internal.

#### `SettingsStore.update`

- **Lokasi:** [`settings.py#L136-L141`](../jetson/settings.py#L136-L141)
- **Tanda tangan:** `update(self, new: dict) -> dict`
- **Deskripsi:** Menggabungkan perubahan parsial `new` dengan pengaturan saat ini, memvalidasi (jika gagal, melempar `SettingsError` tanpa mengubah state maupun file), menyimpan ke disk via `_save_locked()`, lalu mengembalikan salinan terbaru.

#### `SettingsStore.reset`

- **Lokasi:** [`settings.py#L143-L147`](../jetson/settings.py#L143-L147)
- **Tanda tangan:** `reset(self) -> dict`
- **Deskripsi:** Mengembalikan seluruh pengaturan ke `DEFAULTS`, menyimpannya ke disk, dan mengembalikan salinannya.

#### `SettingsStore._save_locked` *(internal)*

- **Lokasi:** [`settings.py#L149-L153`](../jetson/settings.py#L149-L153)
- **Tanda tangan:** `_save_locked(self)`
- **Deskripsi:** Menulis JSON secara atomik ke `<path>.tmp` lalu mengganti file target dengan `os.replace()` agar file pengaturan tidak korup bila daya terputus saat penyimpanan. Harus dipanggil saat `self._lock` sedang dipegang.

---

## 3. `jetson/due_link.py` — Manajemen Koneksi Serial ke Arduino Due

Berkas [`jetson/due_link.py`](../jetson/due_link.py) mendefinisikan kelas `DueLink` yang menjaga koneksi serial dua arah ke Arduino Due dengan auto-reconnect, pengiriman `CMD_VEL` berkala 25 Hz (`TX_PERIOD_S = 0.04`), dan auto-stop bila perintah kecepatan kedaluwarsa (`VEL_STALE_S = 0.4 s`).

### `DueLink.__init__`

- **Lokasi:** [`due_link.py#L22-L41`](../jetson/due_link.py#L22-L41)
- **Tanda tangan:** `__init__(self, port: str, baud: int = 115200, config_provider=None)`
- **Deskripsi:** Menyiapkan parameter port serial, callback `config_provider` (fungsi tanpa argumen yang mengembalikan dict pengaturan), lock TX, `FrameParser`, buffer kecepatan, dan state telemetri (`connected`, `telemetry`, `telemetry_ts`, `config_ack`, `rx_frames`).

### `DueLink.start`

- **Lokasi:** [`due_link.py#L44-L49`](../jetson/due_link.py#L44-L49)
- **Tanda tangan:** `start(self)`
- **Deskripsi:** Menyalakan flag `_run` serta menjalankan dua thread daemon: `_rx_loop` (buka port, baca serial, parsing frame) dan `_tx_loop` (kirim `CMD_VEL` 25 Hz).

### `DueLink.stop`

- **Lokasi:** [`due_link.py#L51-L59`](../jetson/due_link.py#L51-L59)
- **Tanda tangan:** `stop(self)`
- **Deskripsi:** Menghentikan loop TX/RX, berusaha mengirim satu paket `CMD_VEL(0, 0, 0)` terakhir untuk keselamatan, menunggu thread selesai (`timeout=1.0`), lalu menutup port serial via `_close()`.

### `DueLink._open` *(internal)*

- **Lokasi:** [`due_link.py#L62-L67`](../jetson/due_link.py#L62-L67)
- **Tanda tangan:** `_open(self)`
- **Deskripsi:** Membuka `serial.Serial` (`timeout=0.05`, `write_timeout=0.2`), mereset `FrameParser`, menandai `connected = True`, dan langsung mengirim konfigurasi terbaru via `send_config()`.

### `DueLink._close` *(internal)*

- **Lokasi:** [`due_link.py#L69-L77`](../jetson/due_link.py#L69-L77)
- **Tanda tangan:** `_close(self)`
- **Deskripsi:** Menandai `connected = False` dan menutup handle `_ser` secara aman di bawah `self._lock`.

### `DueLink.send`

- **Lokasi:** [`due_link.py#L79-L89`](../jetson/due_link.py#L79-L89)
- **Tanda tangan:** `send(self, frame: bytes) -> bool`
- **Deskripsi:** Menulis frame biner mentah ke port serial secara thread-safe. Bila terjadi `SerialException` atau `OSError`, menandai `connected = False` dan mengembalikan `False`.
- **Nilai kembali:** `True` jika penulisan berhasil, `False` jika tidak terhubung atau gagal kirim.

### `DueLink._rx_loop` *(internal, thread daemon)*

- **Lokasi:** [`due_link.py#L91-L112`](../jetson/due_link.py#L91-L112)
- **Tanda tangan:** `_rx_loop(self)`
- **Deskripsi:** Loop latar belakang yang otomatis mencoba membuka koneksi ulang tiap 1 detik bila terputus, membaca hingga 256 byte dari serial, mem-parsing frame melalui `self._parser.feed()`, menambah `rx_frames`, dan meneruskan setiap frame valid ke `_on_frame()`.

### `DueLink._tx_loop` *(internal, thread daemon)*

- **Lokasi:** [`due_link.py#L114-L119`](../jetson/due_link.py#L114-L119)
- **Tanda tangan:** `_tx_loop(self)`
- **Deskripsi:** Loop 25 Hz yang selalu mengirim `pack_cmd_vel(*self._current_vel())` selama `self.connected` bernilai `True` agar watchdog 200 ms di Arduino Due tetap terpenuhi.

### `DueLink._on_frame` *(internal)*

- **Lokasi:** [`due_link.py#L121-L132`](../jetson/due_link.py#L121-L132)
- **Tanda tangan:** `_on_frame(self, mtype, payload)`
- **Deskripsi:** Memproses frame masuk dari Due:
  - `MSG_TELEMETRY` (82 byte): mendekode telemetri via `decode_telemetry()`, mendeteksi reboot Due (`t_ms + 1000 < _last_t_ms`) atau flag `cfg_default`, dan mengirim ulang konfigurasi otomatis (dibatasi maksimal 1× per detik).
  - `MSG_CONFIG_ACK` (1 byte): menyimpan status ACK (`0`, `1`, atau `2`) ke `self.config_ack`.

### `DueLink._current_vel` *(internal)*

- **Lokasi:** [`due_link.py#L135-L138`](../jetson/due_link.py#L135-L138)
- **Tanda tangan:** `_current_vel(self) -> tuple[float, float, float]`
- **Deskripsi:** Mengembalikan `(0.0, 0.0, 0.0)` jika perintah kecepatan terakhir berumur lebih dari `VEL_STALE_S` (0.4 detik); jika masih segar, mengembalikan `self._vel`.

### Perintah Tingkat Tinggi `DueLink`

| Metode | Lokasi | Tanda Tangan | Keterangan |
| :--- | :--- | :--- | :--- |
| `set_velocity` | [`due_link.py#L140-L142`](../jetson/due_link.py#L140-L142) | `set_velocity(self, vx, vy, wz)` | Memperbarui target kecepatan `_vel` dan stempel waktu `_vel_ts` (dikirim oleh `_tx_loop`). |
| `stop_motion` | [`due_link.py#L144-L146`](../jetson/due_link.py#L144-L146) | `stop_motion(self)` | Menolkan `_vel` dan `_vel_ts = 0.0` agar roda segera berhenti. |
| `send_config` | [`due_link.py#L148-L152`](../jetson/due_link.py#L148-L152) | `send_config(self) -> bool` | Mengambil dict dari `_config_provider()` dan mengirimnya sebagai `MSG_CONFIG` (kembali `False` jika tanpa provider). |
| `wheel_test` | [`due_link.py#L154-L155`](../jetson/due_link.py#L154-L155) | `wheel_test(self, wheel: int, pwm: int, raw: bool = False) -> bool` | Mengirim paket uji roda open-loop `MSG_WHEEL_TEST`. |
| `estop` | [`due_link.py#L157-L160`](../jetson/due_link.py#L157-L160) | `estop(self, on: bool) -> bool` | Jika `on == True`, langsung memanggil `stop_motion()` sebelum mengirim `MSG_ESTOP`. |
| `arm_torque` | [`due_link.py#L162-L163`](../jetson/due_link.py#L162-L163) | `arm_torque(self, on: bool) -> bool` | Mengirim perintah aktif/nonaktif torsi servo lengan (`MSG_ARM_TORQUE`). |
| `arm_home` | [`due_link.py#L165-L166`](../jetson/due_link.py#L165-L166) | `arm_home(self) -> bool` | Mengirim perintah pose home lengan (`MSG_ARM_HOME`). |
| `arm_joints` | [`due_link.py#L168-L169`](../jetson/due_link.py#L168-L169) | `arm_joints(self, joints_deg, grip_pct) -> bool` | Mengirim target 5 sudut sendi + persentase gripper (`MSG_ARM_JOINTS`). |
| `arm_target` | [`due_link.py#L171-L172`](../jetson/due_link.py#L171-L172) | `arm_target(self, x_mm, z_mm, phi_deg, yaw_deg, roll_deg, grip_pct) -> bool` | Mengirim target kartesian lengan untuk dihitung IK-nya di Due (`MSG_ARM_TARGET`). |
| `status` | [`due_link.py#L175-L184`](../jetson/due_link.py#L175-L184) | `status(self) -> dict` | Mengembalikan ringkasan status koneksi: `connected`, `port`, `telemetry_age_s`, `rx_frames`, `crc_errors`, dan `config_ack`. |

---

## 4. `jetson/geometry.py` — Estimasi Pose 3D Kotak dari Depth

Berkas [`jetson/geometry.py`](../jetson/geometry.py) mengekstrak jarak, posisi lateral/vertikal, dan sudut hadap (*yaw*) bidang muka kotak dari citra depth RealSense yang telah di-align ke citra warna.

### `estimate_box_pose`

- **Lokasi:** [`geometry.py#L12-L63`](../jetson/geometry.py#L12-L63)
- **Tanda tangan:** `estimate_box_pose(depth_m: np.ndarray, bbox, fx, fy, ppx, ppy) -> dict | None`
- **Deskripsi:**
  1. Memotong `bbox = (x1, y1, x2, y2)` ke ukuran citra; mengembalikan `None` jika lebar atau tinggi `< 10` piksel.
  2. **Jarak (`distance_m`):** Mengambil patch tengah `40%..60%` lebar & tinggi bbox, memfilter piksel depth `> 0`, dan menghitung median `z` (mengembalikan `None` jika `< 20` piksel valid).
  3. **Offset (`x_m`, `y_m`):** Memproyeksikan titik tengah bbox `(u_c, v_c)` ke koordinat kamera 3D menggunakan model pinhole (`(u_c - ppx) / fx * z` dan `(v_c - ppy) / fy * z`).
  4. **Sudut Yaw (`yaw_deg`):** Mengambil irisan horizontal tengah (`40%..60%` tinggi, kolom `10%..90%` dengan langkah 2 piksel), menghitung median per kolom (minimal 3 piksel valid) dan membuang outlier latar belakang yang berselisih `>= 0.15 m` dari `z`. Jika tersisa `>= 8` kolom dengan rentang horizontal `np.ptp(xs) > 0.02 m`, melakukan regresi linear `z = a*x + b` (`np.polyfit`) sehingga `yaw = degrees(atan(a))`. Jika data tidak cukup, `yaw_deg` bernilai `None`.
- **Parameter:**
  - `depth_m`: Array NumPy 2D (`HxW`, satuan meter, `0` = tidak valid).
  - `bbox`: Tuple/list `(x1, y1, x2, y2)` piksel hasil YOLO.
  - `fx`, `fy`, `ppx`, `ppy`: Parameter intrinsik kamera warna RealSense.
- **Nilai kembali:** Dict `{"distance_m", "x_m", "y_m", "yaw_deg"}` atau `None` jika data depth tidak memadai.

---

## 5. `jetson/vision.py` — Pipeline RealSense D435 + YOLO

Berkas [`jetson/vision.py`](../jetson/vision.py) mendefinisikan kelas `Vision(threading.Thread)` yang menjalankan kamera Intel RealSense D435 dan model deteksi Ultralytics YOLO pada thread daemon terpisah, lalu menyajikan hasil deteksi dan frame JPEG ke web/otonom.

### `Vision.__init__`

- **Lokasi:** [`vision.py#L15-L30`](../jetson/vision.py#L15-L30)
- **Tanda tangan:** `__init__(self, model_path, target_class="BoxRobocon", conf=0.5, imgsz=640, jpeg_quality=70)`
- **Deskripsi:** Menyimpan konfigurasi model YOLO dan encoding JPEG, menyiapkan sinkronisasi `_halt` (`threading.Event`) dan `_cond` (`threading.Condition`), serta state awal `detection`, `fps`, `error`, dan `ready`.

### `Vision.stop`

- **Lokasi:** [`vision.py#L32-L35`](../jetson/vision.py#L32-L35)
- **Tanda tangan:** `stop(self)`
- **Deskripsi:** Menyalakan sinyal berhenti `_halt` dan membangunkan seluruh konsumen MJPEG yang sedang menunggu di `wait_frame()` melalui `_cond.notify_all()`.

### `Vision.stopped`

- **Lokasi:** [`vision.py#L37-L38`](../jetson/vision.py#L37-L38)
- **Tanda tangan:** `stopped(self) -> bool`
- **Deskripsi:** Mengembalikan `True` jika `stop()` telah dipanggil.

### `Vision.wait_frame`

- **Lokasi:** [`vision.py#L41-L47`](../jetson/vision.py#L41-L47)
- **Tanda tangan:** `wait_frame(self, last_seq=0, timeout=1.0) -> tuple[int, bytes | None]`
- **Deskripsi:** Memblokir hingga tersedia frame JPEG dengan nomor urut `_seq != last_seq`, hingga `stop()` dipanggil, atau hingga `timeout` habis.
- **Parameter:** `last_seq` (nomor frame terakhir yang sudah diterima pemanggil), `timeout` (detik).
- **Nilai kembali:** `(new_seq, jpeg_bytes)` bila ada frame baru, atau `(last_seq, None)` bila timeout atau thread dihentikan.

### `Vision.info`

- **Lokasi:** [`vision.py#L49-L50`](../jetson/vision.py#L49-L50)
- **Tanda tangan:** `info(self) -> dict`
- **Deskripsi:** Mengembalikan dictionary gabungan status kamera (`ready`, `error`, `fps`) dan hasil deteksi terbaru (`detected`, serta `conf`, `bbox`, `distance_m`, `x_m`, `y_m`, `yaw_deg` jika objek terdeteksi).

### `Vision.run`

- **Lokasi:** [`vision.py#L53-L127`](../jetson/vision.py#L53-L127)
- **Tanda tangan:** `run(self)`
- **Deskripsi:** Metode utama thread `Vision`:
  1. Mengimpor `pyrealsense2` dan `ultralytics.YOLO`, memuat bobot `model_path`, lalu memulai stream warna (`640x480 BGR8 @ 30 FPS`) dan depth (`640x480 Z16 @ 30 FPS`) dengan alignment ke stream warna.
  2. Pada tiap iterasi selama `_halt` belum aktif: mengambil frame aligned, mengonversi depth ke meter (`* depth_scale`), menjalankan `model.predict()`, memilih bounding box kelas `target_class` dengan *confidence* tertinggi, lalu memanggil `estimate_box_pose()` menggunakan intrinsik kamera warna.
  3. Merender anotasi YOLO (`res.plot()`) ditambah teks status via `_draw_status()`, meng-encode ke JPEG, memperbarui `_jpeg`/`_seq` serta memanggil `_cond.notify_all()`, dan menghitung EMA `self.fps`.
  4. Menangkap error ke `self.error` dan selalu menghentikan `pipeline` pada blok `finally`.

### `Vision._draw_status` *(internal)*

- **Lokasi:** [`vision.py#L129-L138`](../jetson/vision.py#L129-L138)
- **Tanda tangan:** `_draw_status(self, img, det)`
- **Deskripsi:** Menggambar overlay teks langsung ke citra `img`: label `"TERDETEKSI"` (hijau) atau `"TIDAK TERDETEKSI"` (merah), serta baris metrik `jarak`, `x`, dan `yaw` saat pose depth tersedia.

---

## 6. `jetson/autonomy.py` — State Machine Otonom Terintegrasi

Berkas [`jetson/autonomy.py`](../jetson/autonomy.py) mengendalikan urutan penuh pengambilan `BoxRobocon` pada 20 Hz dengan menggabungkan umpan balik `Vision` dan kontrol `DueLink`.

```mermaid
stateDiagram-v2
    [*] --> IDLE
    IDLE --> PREPARE: start() / BUTTON_START
    PREPARE --> SEARCH: ≥ 0.35 s (torsi ON & lengan di atas)
    SEARCH --> APPROACH: kotak terdeteksi
    SEARCH --> FAILED: > search_timeout_s
    APPROACH --> SEARCH: hilang > 1.5 s
    APPROACH --> ALIGN: dist ≤ target_d+0.12 & |x| ≤ 0.12
    ALIGN --> SEARCH: hilang > 1.5 s
    ALIGN --> APPROACH: dist > target_d+0.25
    ALIGN --> GRAB_OPEN: 5 siklus stabil dalam toleransi
    GRAB_OPEN --> GRAB_REACH: ≥ 1.2 s
    GRAB_REACH --> GRAB_CLOSE: ≥ 1.0 s
    GRAB_CLOSE --> LIFT: ≥ 1.0 s
    LIFT --> DONE: ≥ 1.2 s
    PREPARE --> FAILED: Due putus / E-Stop
    SEARCH --> FAILED: Due putus / E-Stop
    APPROACH --> FAILED: Due putus / E-Stop
    ALIGN --> FAILED: Due putus / E-Stop
```

### `_clamp`

- **Lokasi:** [`autonomy.py#L14-L15`](../jetson/autonomy.py#L14-L15)
- **Tanda tangan:** `_clamp(v: float, lo: float, hi: float) -> float`
- **Deskripsi:** Membatasi `v` ke rentang `[lo, hi]`.

### Kelas `AutonomyController`

Konstanta state: `IDLE`, `PREPARE`, `SEARCH`, `APPROACH`, `ALIGN`, `GRAB_OPEN`, `GRAB_REACH`, `GRAB_CLOSE`, `LIFT`, `DONE`, `FAILED`, serta himpunan `ACTIVE_STATES`.

#### `AutonomyController.__init__`

- **Lokasi:** [`autonomy.py#L34-L53`](../jetson/autonomy.py#L34-L53)
- **Tanda tangan:** `__init__(self, store, link, vision)`
- **Deskripsi:** Menyimpan referensi `SettingsStore`, `DueLink`, dan `Vision`; menginisialisasi lock, state awal `IDLE`, penghitung kestabilan `_align_stable_count`, pose kotak terakhir `_last_box`, target lengan terakhir `target_arm`, dan state edge-detector tombol fisik (`_prev_btn_start`, `_prev_btn_stop`).

#### `AutonomyController.start_worker`

- **Lokasi:** [`autonomy.py#L55-L58`](../jetson/autonomy.py#L55-L58)
- **Tanda tangan:** `start_worker(self)`
- **Deskripsi:** Menjalankan thread daemon latar belakang `_loop()` (20 Hz).

#### `AutonomyController.stop_worker`

- **Lokasi:** [`autonomy.py#L60-L64`](../jetson/autonomy.py#L60-L64)
- **Tanda tangan:** `stop_worker(self)`
- **Deskripsi:** Menghentikan worker, memanggil `stop("Server berhenti")`, dan menunggu thread selesai (`timeout=1.0`).

#### `AutonomyController.start`

- **Lokasi:** [`autonomy.py#L67-L95`](../jetson/autonomy.py#L67-L95)
- **Tanda tangan:** `start(self, source: str = "Web UI") -> bool`
- **Deskripsi:** Memulai siklus otonom setelah memeriksa 3 prasyarat keselamatan:
  1. `link` ada dan terhubung (`link.connected`).
  2. Flag `estop` dan `phys_estop` tidak aktif.
  3. `vision` ada dan siap (`vision.ready`).
  Jika salah satu gagal, state berpindah ke `FAILED` dengan pesan error dan mengembalikan `False`. Jika lolos, mereset penghitung internal dan masuk ke state `PREPARE`.
- **Parameter:** `source`: Sumber pemicu (mis. `"Web UI"` atau `"Tombol Fisik START"`).
- **Nilai kembali:** `True` jika berhasil dimulai, `False` jika ditolak.

#### `AutonomyController.stop`

- **Lokasi:** [`autonomy.py#L97-L104`](../jetson/autonomy.py#L97-L104)
- **Tanda tangan:** `stop(self, reason: str = "Dihentikan pengguna")`
- **Deskripsi:** Mengembalikan state ke `IDLE` dengan keterangan `reason` dan menghapus `error`. Jika sebelumnya berada di salah satu `ACTIVE_STATES`, langsung memerintahkan `link.stop_motion()`.

#### `AutonomyController.is_active`

- **Lokasi:** [`autonomy.py#L106-L108`](../jetson/autonomy.py#L106-L108)
- **Tanda tangan:** `is_active(self) -> bool`
- **Deskripsi:** Mengembalikan `True` (thread-safe) apabila state saat ini termasuk dalam `ACTIVE_STATES`.

#### `AutonomyController.status`

- **Lokasi:** [`autonomy.py#L110-L121`](../jetson/autonomy.py#L110-L121)
- **Tanda tangan:** `status(self) -> dict`
- **Deskripsi:** Mengembalikan snapshot thread-safe untuk UI/REST: `active`, `state`, `detail`, `error`, `elapsed_s` (waktu berjalan sejak `start()` jika aktif, atau `0.0`), dan `target_arm`.

#### `AutonomyController._set_state_locked` *(internal)*

- **Lokasi:** [`autonomy.py#L124-L127`](../jetson/autonomy.py#L124-L127)
- **Tanda tangan:** `_set_state_locked(self, new_state: str, detail: str)`
- **Deskripsi:** Mengubah `self.state`, `self.detail`, dan mereset stempel waktu masuk state `self._state_ts = time.time()`. Dipanggil saat `self._lock` dipegang.

#### `AutonomyController._fail_locked` *(internal)*

- **Lokasi:** [`autonomy.py#L129-L136`](../jetson/autonomy.py#L129-L136)
- **Tanda tangan:** `_fail_locked(self, msg: str)`
- **Deskripsi:** Memindahkan state ke `FAILED`, mencatat `msg` pada `error` & `detail`, menghentikan gerak roda (`link.stop_motion()`), dan menulis log peringatan.

#### `AutonomyController._compute_arm_grasp` *(internal)*

- **Lokasi:** [`autonomy.py#L138-L144`](../jetson/autonomy.py#L138-L144)
- **Tanda tangan:** `_compute_arm_grasp(self, cfg_auto: dict, extra_reach_mm: float = 0.0) -> tuple[float, float]`
- **Deskripsi:** Mengonversi pose kotak terakhir (`_last_box`, atau fallback `target_dist_m`) dari kerangka kamera ke target jangkauan & yaw bahu lengan:
  - `x_mm = clamp(distance_m * 1000 + cam_to_arm_x_mm + extra_reach_mm, 120.0, 370.0)`
  - `lat_mm = -x_m * 1000 + cam_to_arm_y_mm` (tanda minus membalik arah X kanan kamera ke arah kiri/CCW lengan)
  - `yaw_deg = clamp(degrees(atan2(lat_mm, max(x_mm, 100.0))), -45.0, 45.0)`
- **Nilai kembali:** Tuple `(x_mm, yaw_deg)`.

#### `AutonomyController._send_arm` *(internal)*

- **Lokasi:** [`autonomy.py#L146-L155`](../jetson/autonomy.py#L146-L155)
- **Tanda tangan:** `_send_arm(self, x_mm: float, z_mm: float, phi_deg: float, yaw_deg: float, grip_pct: int)`
- **Deskripsi:** Menyimpan target terakhir ke `self.target_arm` (untuk tampilan UI) dan mengirim perintah kartesian ke Due via `self.link.arm_target(..., roll_deg=0.0, grip_pct=...)`.

#### `AutonomyController._loop` *(internal, thread daemon)*

- **Lokasi:** [`autonomy.py#L157-L167`](../jetson/autonomy.py#L157-L167)
- **Tanda tangan:** `_loop(self)`
- **Deskripsi:** Memanggil `self._step()` secara periodik pada `20 Hz` (`period = 0.05 s`) sambil menangkap pengecualian tak terduga agar thread tidak mati.

#### `AutonomyController._step` *(internal)*

- **Lokasi:** [`autonomy.py#L169-L369`](../jetson/autonomy.py#L169-L369)
- **Tanda tangan:** `_step(self)`
- **Deskripsi:** Menjalankan satu langkah evaluasi mesin keadaan:
  - **Deteksi Tombol Fisik (rising-edge):** Selalu memeriksa flag `btn_stop` (menghentikan otonom) dan `btn_start` (memulai otonom jika belum aktif), bahkan saat `IDLE`.
  - **Pengaman Aktif:** Bila berada di `ACTIVE_STATES`, otomatis memanggil `_fail_locked()` jika koneksi Due terputus atau E-Stop aktif.
  - **Eksekusi Tahap:**
    1. `PREPARE`: Menghentikan roda, menyalakan torsi lengan (`< 0.15 s`), mengangkat lengan ke atas dengan gripper terbuka (`< 0.35 s`), lalu masuk ke `SEARCH`.
    2. `SEARCH`: Berputar di tempat dengan kecepatan `search_wz` hingga kotak terdeteksi (`APPROACH`) atau melewati `search_timeout_s` (`FAILED`).
    3. `APPROACH`: Mendekati kotak secara holonomik (`vx`, `vy`, `wz`) berdasarkan gain `kp_vx`, `kp_vy`. Kembali ke `SEARCH` jika kotak hilang `> 1.5 s`; pindah ke `ALIGN` jika `dist <= target_d + 0.12` dan `|x_lat| <= 0.12`.
    4. `ALIGN`: Pelurusan presisi dengan batas kecepatan diskalakan `approach_scale`, meluruskan `yaw_deg` (menggunakan `kp_wz`, atau fallback `-0.8 * x_lat` bila yaw `None`). Kembali ke `APPROACH` jika menjauh `> target_d + 0.25`. Bila `dist`, `x_lat`, dan `yaw` serentak dalam toleransi selama 5 siklus berturut-turut, masuk `GRAB_OPEN`.
    5. `GRAB_OPEN` (1.2 s): Mengarahkan lengan ke depan kotak pada `grab_z_mm` dengan gripper terbuka (`grip_open_pct`).
    6. `GRAB_REACH` (1.0 s): Mendorong ujung gripper maju sejauh `grab_reach_extra_mm` dengan gripper masih terbuka.
    7. `GRAB_CLOSE` (1.0 s): Menutup gripper ke `grip_close_pct` untuk menjepit kotak.
    8. `LIFT` (1.2 s): Menarik mundur 20 mm (`clamp(x_mm - 20, 140, 320)`), mengangkat ke `lift_z_mm`, meluruskan yaw ke `0°`, lalu menandai `DONE`.

---

## 7. `jetson/app.py` — Server Web FastAPI, WebSocket & CLI

Berkas [`jetson/app.py`](../jetson/app.py) menyediakan server web FastAPI, streaming video MJPEG, API REST pengaturan, kanal WebSocket kontrol real-time, serta entry point CLI (`python -m jetson.app`).

### `clamp`

- **Lokasi:** [`app.py#L26-L27`](../jetson/app.py#L26-L27)
- **Tanda tangan:** `clamp(v, lo, hi)`
- **Deskripsi:** Membatasi nilai `v` ke rentang `[lo, hi]`.

### `create_app`

- **Lokasi:** [`app.py#L30-L184`](../jetson/app.py#L30-L184)
- **Tanda tangan:** `create_app(store: SettingsStore, link, vision, auto: AutonomyController = None, stop_event: threading.Event = None) -> FastAPI`
- **Deskripsi:** Factory yang merakit aplikasi `FastAPI` lengkap beserta seluruh route, WebSocket, dan lifecycle shutdown. Bila `auto` tidak diberikan, otomatis membuat dan memulai `AutonomyController`.
- **Fungsi & Endpoint di Dalam `create_app`:**

| Fungsi / Endpoint | Lokasi | Route / Peran | Deskripsi |
| :--- | :--- | :--- | :--- |
| `lifespan(_app)` | [`app.py#L38-L47`](../jetson/app.py#L38-L47) | Context manager FastAPI | Saat server mati, menyalakan `stop_event`, menghentikan `auto.stop_worker()`, `link.stop()`, dan `vision.stop()` + `join(2.0)`. |
| `snapshot()` | [`app.py#L51-L57`](../jetson/app.py#L51-L57) | Helper internal | Merakit dict status global `{link, tele, vision, auto}` untuk endpoint `/api/state` dan push WebSocket. |
| `push_config()` | [`app.py#L59-L61`](../jetson/app.py#L59-L61) | Helper internal | Mendorong pengaturan terbaru ke Due melalui `link.send_config()` bila `link` aktif. |
| `index()` | [`app.py#L64-L66`](../jetson/app.py#L64-L66) | `GET /` | Menyajikan file antarmuka web [`jetson/static/index.html`](../jetson/static/index.html). |
| `video()` & `gen()` | [`app.py#L68-L82`](../jetson/app.py#L68-L82) | `GET /video` | Mengalirkan video MJPEG (`multipart/x-mixed-replace; boundary=frame`) menggunakan generator `gen()` yang menunggu frame baru lewat `vision.wait_frame(seq, timeout=0.5)`. Mengembalikan HTTP `404` jika `vision is None`. |
| `api_state()` | [`app.py#L85-L87`](../jetson/app.py#L85-L87) | `GET /api/state` | Mengembalikan hasil `snapshot()` dalam format JSON. |
| `get_settings()` | [`app.py#L89-L91`](../jetson/app.py#L89-L91) | `GET /api/settings` | Mengembalikan seluruh pengaturan saat ini dari `store.get()`. |
| `post_settings(body)` | [`app.py#L93-L100`](../jetson/app.py#L93-L100) | `POST /api/settings` | Memperbarui pengaturan melalui `store.update(body)` dan memanggil `push_config()`. Jika validasi gagal (`SettingsError`), mengembalikan HTTP `400` dengan `{"error": ...}`. |
| `reset_settings()` | [`app.py#L102-L106`](../jetson/app.py#L102-L106) | `POST /api/settings/reset` | Mereset pengaturan ke default (`store.reset()`) lalu memanggil `push_config()`. |
| `handle(msg: dict)` | [`app.py#L109-L154`](../jetson/app.py#L109-L154) | Dispatcher pesan WS | Menangani perintah JSON dari klien berdasarkan kunci `"t"`: `auto_start`, `auto_stop`, `vel` (menghentikan otonom bila aktif, men-clamp & menskalakan terhadap `max_vx/vy/wz`), `stop` (hanya bila tidak otonom), `estop` (menghentikan otonom saat aktif), `test` (menghentikan otonom, mengirim `wheel_test`), `arm_torque`, `arm_home`, `arm_joints`, dan `arm_target`. |
| `ws_endpoint(ws)` & `sender()` | [`app.py#L156-L182`](../jetson/app.py#L156-L182) | `WS /ws` | Menerima koneksi WebSocket, menjalankan task async `sender()` yang mengirim `snapshot()` tiap `0.1 s` (10 Hz), sambil menerima dan memproses pesan JSON klien lewat `handle()`. Saat klien terputus (`finally`), membatalkan `sender()` dan memanggil `link.stop_motion()` apabila robot **tidak** sedang dalam mode otonom. |

### `main` (beserta `_on_exit`)

- **Lokasi:** [`app.py#L187-L237`](../jetson/app.py#L187-L237)
- **Tanda tangan:** `main()`
- **Deskripsi:** Entry point CLI saat dijalankan via `python -m jetson.app`:
  - Mem-parsing argumen `--due-port`, `--no-due`, `--model`, `--target-class`, `--conf`, `--no-vision`, `--settings`, `--host`, `--port`.
  - Menginisialisasi logging, `SettingsStore`, `DueLink` (kecuali `--no-due`), `Vision` (kecuali `--no-vision`), dan aplikasi FastAPI (`create_app`).
  - Menjalankan server `uvicorn.Server` dengan `timeout_graceful_shutdown=2` serta membungkus `srv.handle_exit` melalui fungsi internal `_on_exit(sig, frame)` ([`app.py#L221-L225`](../jetson/app.py#L221-L225)) agar sinyal keluar langsung menyalakan `stop_event` dan menghentikan `vision` sehingga stream MJPEG & WebSocket segera tertutup bersih.
