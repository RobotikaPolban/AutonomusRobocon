# Dokumentasi Fungsi — Simulator & Suite Pengujian (`tools/` & `tests/`)

Dokumen ini mendokumentasikan seluruh fungsi pada simulator Arduino Due tiruan, pengujian unit/integrasi C++ & Python, serta berkas stub kompilasi firmware tanpa perangkat keras.

## Daftar Isi

1. [`tools/fake_due.py`](#1-toolsfake_duepy--simulator-arduino-due-via-pty)
2. [`tests/host_test.cpp`](#2-testshost_testcpp--uji-logika-firmware-c-di-pc)
3. [`tests/test_python.py`](#3-teststest_pythonpy--suite-uji-protokol-geometri-e2e--otonom)
4. [`tests/stubs/`](#4-testsstubs--stub-kompilasi--smoke-test-firmware)
5. [`run_all_tests.sh`](#5-run_all_testssh--orkestrator-pengujian-tanpa-hardware)

---

## 1. `tools/fake_due.py` — Simulator Arduino Due via PTY

Berkas [`tools/fake_due.py`](../tools/fake_due.py) menyediakan kelas `FakeDue` yang membuka pasangan *pseudo-terminal* (`pty.openpty()`) di Linux/macOS agar server Jetson dan Web UI dapat diuji tanpa papan Arduino Due fisik. Konstanta kinematika simulasi: `R = 0.05`, `L = 0.30`, `CPR = 11 * 4 * 30.0`.

### `FakeDue.__init__`

- **Lokasi:** [`fake_due.py#L24-L41`](../tools/fake_due.py#L24-L41)
- **Tanda tangan:** `__init__(self)`
- **Deskripsi:** Membuka pasangan PTY dalam mode raw (`tty.setraw`), menyimpan nama port slave pada `self.slave_name` (mis. `/dev/pts/5`), dan menginisialisasi `FrameParser`, state kecepatan, ticks 4 roda, status E-Stop/torsi/uji roda, posisi & goal 6 servo (awal `512`), dan log tipe pesan masuk.

### `FakeDue.start`

- **Lokasi:** [`fake_due.py#L43-L45`](../tools/fake_due.py#L43-L45)
- **Tanda tangan:** `start(self)`
- **Deskripsi:** Menjalankan dua thread daemon: `_rx` (membaca paket dari Jetson) dan `_sim` (simulasi fisika sederhana + kirim telemetri 20 Hz).

### `FakeDue._rx` *(internal)*

- **Lokasi:** [`fake_due.py#L47-L56`](../tools/fake_due.py#L47-L56)
- **Tanda tangan:** `_rx(self)`
- **Deskripsi:** Membaca hingga 256 byte dari descriptor `self.master`, mem-parsing frame melalui `self.parser.feed()`, mencatat `self.rx_ts`, dan memanggil `self._handle(t, p)`.

### `FakeDue._handle` *(internal)*

- **Lokasi:** [`fake_due.py#L58-L76`](../tools/fake_due.py#L58-L76)
- **Tanda tangan:** `_handle(self, t, p)`
- **Deskripsi:** Meniru penanganan paket firmware untuk pesan dari Jetson:
  - `MSG_CMD_VEL` (saat tidak E-Stop): memperbarui `self.vel` dan `self.vel_ts`.
  - `MSG_CONFIG`: membongkar konfigurasi dasar dan langsung membalas `MSG_CONFIG_ACK` dengan kode `0`.
  - `MSG_WHEEL_TEST` (saat tidak E-Stop): mengaktifkan uji roda selama `0.3 s`.
  - `MSG_ESTOP` & `MSG_ARM_TORQUE`: mengubah flag `self.estop` / `self.torque`.
  - `MSG_ARM_JOINTS` (saat `self.torque` aktif): menghitung target posisi servo `self.goal` dari 5 sudut sendi.

### `FakeDue._sim` *(internal)*

- **Lokasi:** [`fake_due.py#L78-L111`](../tools/fake_due.py#L78-L111)
- **Tanda tangan:** `_sim(self)`
- **Deskripsi:** Berjalan dengan langkah `dt = 0.02 s` (50 Hz):
  - Menerapkan watchdog kecepatan `0.2 s` dan E-Stop, menghitung kinematika balik mekanum atau kecepatan uji roda open-loop, lalu mengintegrasikan `self.ticks[0..3]`.
  - Menggerakkan tiap servo menuju `self.goal` maksimal `±20` langkah raw per siklus.
  - Setiap `0.05 s` (20 Hz), menyusun bitmask `flags` dan mengirim frame `MSG_TELEMETRY` ke `self.master`.

---

## 2. `tests/host_test.cpp` — Uji Logika Firmware C++ di PC

Berkas [`tests/host_test.cpp`](../tests/host_test.cpp) menguji langsung `protocol.h` dan `kinematics.h` tanpa Arduino.

### `printHex`

- **Lokasi:** [`host_test.cpp#L9-L13`](../tests/host_test.cpp#L9-L13)
- **Tanda tangan:** `static void printHex(const char* name, const uint8_t* b, size_t n)`
- **Deskripsi:** Mencetak baris berformat `GOLDEN <name> <hex>` ke stdout agar dapat dibandingkan byte-demi-byte oleh `tests/test_python.py` terhadap encoder Python.

### `main`

- **Lokasi:** [`host_test.cpp#L15-L103`](../tests/host_test.cpp#L15-L103)
- **Tanda tangan:** `int main()`
- **Deskripsi:** Menjalankan 5 kelompok verifikasi:
  1. **Golden Vectors:** Meng-encode dan mencetak hex paket `cmd_vel`, `wheel_test`, `config`, dan `arm_target`.
  2. **FrameParser:** Menguji aliran berisi *noise* (`0xAA 0xAA`), frame valid, heartbeat kosong, frame dengan bit rusak (harus terdeteksi sebagai 1 CRC error), dan pemulihan frame berikutnya.
  3. **Kinematika Mekanum:** Memverifikasi round-trip `mecanumIK → mecanumFK` (toleransi `1e-5`) serta tanda arah gerak maju, geser kiri, dan putar CCW.
  4. **IK Planar Lengan:** Memverifikasi `armPlanarIK()` dengan menghitung ulang *forward kinematics* (galat `< 0.01 mm`), konfigurasi *elbow-up* (`theta2 <= 0`), serta penolakan target di luar jangkauan (`x=1000`) dan `NAN`.
  5. **Penanganan NaN/Inf:** Memverifikasi `kClamp(NAN, -1, 1) == -1` dan `kFinite()`.

---

## 3. `tests/test_python.py` — Suite Uji Protokol, Geometri, E2E & Otonom

Berkas [`tests/test_python.py`](../tests/test_python.py) menggunakan modul standar `unittest` untuk memverifikasi seluruh komponen Python dan integrasinya.

### `golden_from_cpp`

- **Lokasi:** [`test_python.py#L22-L25`](../tests/test_python.py#L22-L25)
- **Tanda tangan:** `golden_from_cpp() -> dict[str, str]`
- **Deskripsi:** Menjalankan biner `build/host_test` dan mem-parsing semua baris `GOLDEN <nama> <hex>` menjadi dictionary untuk memastikan kesesuaian biner antara C++ dan Python.

### Kelas `TestProtocol`

| Metode | Lokasi | Cakupan Pengujian |
| :--- | :--- | :--- |
| `test_matches_cpp_firmware` | [`test_python.py#L29-L39`](../tests/test_python.py#L29-L39) | Membandingkan hasil hex `pack_cmd_vel`, `pack_wheel_test`, `pack_arm_target`, dan `pack_config` terhadap golden vector dari firmware C++. |
| `test_parser_noise_and_crc` | [`test_python.py#L41-L48`](../tests/test_python.py#L41-L48) | Menguji `FrameParser.feed()` terhadap *noise* awalan, 1 frame rusak CRC, dan 2 frame valid. |
| `test_telemetry_decode` | [`test_python.py#L50-L60`](../tests/test_python.py#L50-L60) | Menguji `decode_telemetry()` untuk ticks, sudut servo, bit arah beban negatif (`0x400`), bit `comm_err`/`hw_err`, dan bitmask `flags`. |

### Kelas `TestSettings`

| Metode | Lokasi | Cakupan Pengujian |
| :--- | :--- | :--- |
| `test_validation` | [`test_python.py#L64-L76`](../tests/test_python.py#L64-L76) | Memastikan `validate()` melempar `SettingsError` untuk `map` duplikat, nilai di luar `LIMITS`, dan `NaN`. |
| `test_store_roundtrip` | [`test_python.py#L78-L89`](../tests/test_python.py#L78-L89) | Menguji persistensi `SettingsStore` ke file JSON serta menjamin state tidak berubah ketika `update()` ditolak. |

### Kelas `TestGeometry`

| Metode | Lokasi | Cakupan Pengujian |
| :--- | :--- | :--- |
| `_plane(yaw_deg, dist=1.0)` | [`test_python.py#L96-L102`](../tests/test_python.py#L96-L102) | Helper pembuat citra depth sintetis `480x640` dari bidang miring bersudut `yaw_deg` pada jarak `dist` meter. |
| `test_yaw_recovered` | [`test_python.py#L104-L110`](../tests/test_python.py#L104-L110) | Memverifikasi `estimate_box_pose()` mampu memulihkan `yaw_deg` (`-15°, 0°, 8°, 20°`, galat `< 0.7°`) dan `distance_m`. |
| `test_offset_and_invalid_depth` | [`test_python.py#L112-L118`](../tests/test_python.py#L112-L118) | Memverifikasi tanda `x_m > 0` untuk kotak di sisi kanan sumbu optik dan hasil `None` untuk citra depth bernilai nol semua. |

### Kelas `TestEndToEnd`

Menguji server web asli (`jetson.app`) yang terhubung ke `tools/fake_due.py` lewat PTY serta klien HTTP & WebSocket.

| Metode | Lokasi | Deskripsi |
| :--- | :--- | :--- |
| `setUpClass` | [`test_python.py#L125-L140`](../tests/test_python.py#L125-L140) | Menjalankan proses `fake_due.py` dan `python -m jetson.app --no-vision` pada `127.0.0.1:8765`, lalu menunggu endpoint `/api/state` siap. |
| `tearDownClass` | [`test_python.py#L143-L145`](../tests/test_python.py#L143-L145) | Menghentikan dan menunggu kedua subproses uji selesai. |
| `_state` | [`test_python.py#L147-L149`](../tests/test_python.py#L147-L149) | Helper mengambil JSON dari `GET /api/state`. |
| `_wait(cond, timeout=5)` | [`test_python.py#L151-L158`](../tests/test_python.py#L151-L158) | Helper polling `_state()` tiap `0.1 s` hingga predikat `cond(state)` terpenuhi atau gagal timeout. |
| `test_1_connect_and_config` | [`test_python.py#L160-L162`](../tests/test_python.py#L160-L162) | Memverifikasi koneksi serial otomatis, pengiriman konfigurasi awal (`cfg_default == False`), dan `config_ack == 0`. |
| `test_2_drive_and_watchdog` | [`test_python.py#L164-L181`](../tests/test_python.py#L164-L181) | Mengirim perintah `vel` lewat WebSocket, memverifikasi roda bergerak (`ticks > 50`), lalu memverifikasi roda berhenti otomatis setelah klien WebSocket terputus. |
| `test_3_wheel_test_and_estop` | [`test_python.py#L183-L203`](../tests/test_python.py#L183-L203) | Menguji mode tes roda open-loop (`ticks[2]` bertambah) serta pasang/lepas E-Stop via WebSocket. |
| `test_4_settings_roundtrip_and_validation` | [`test_python.py#L205-L218`](../tests/test_python.py#L205-L218) | Menguji `POST /api/settings` valid (mendapat `config_ack == 0`) dan payload tak valid (mendapat HTTP `400`). |
| `test_5_arm` | [`test_python.py#L220-L232`](../tests/test_python.py#L220-L232) | Menguji aktifkan torsi (`arm_torque`) dan gerakan sendi (`arm_joints`) hingga sudut servo 0 mencapai `~180°`. |

### Kelas `TestAutonomy`

Menguji seluruh transisi state machine `AutonomyController` secara deterministik memakai mock `DummyLink` dan `DummyVision`.

- **`TestAutonomy.DummyLink`** ([`test_python.py#L236-L254`](../tests/test_python.py#L236-L254)): Tiruan ringan `DueLink` dengan metode `__init__`, `stop_motion`, `set_velocity`, `arm_torque`, dan `arm_target` yang merekam perintah terakhir tanpa serial.
- **`TestAutonomy.DummyVision`** ([`test_python.py#L256-L262`](../tests/test_python.py#L256-L262)): Tiruan ringan `Vision` dengan `__init__` dan `info()` yang mengembalikan `self.data`.
- **`test_full_autonomous_cycle_and_buttons`** ([`test_python.py#L264-L316`](../tests/test_python.py#L264-L316)): Menguji alur penuh pemicu tombol fisik `btn_start` → `PREPARE` → `SEARCH` → `APPROACH` → `ALIGN` (5 siklus stabil) → `GRAB_OPEN` → `GRAB_REACH` → `GRAB_CLOSE` → `LIFT` → `DONE`, serta penghentian seketika oleh tombol fisik `btn_stop`.

---

## 4. `tests/stubs/` — Stub Kompilasi & Smoke Test Firmware

Berkas-berkas stub di [`tests/stubs/`](../tests/stubs/) **hanya digunakan untuk memverifikasi kompilasi dan smoke-test `due_robot.ino` di PC** (bukan untuk di-upload ke Arduino Due):

| Berkas | Fungsi / Kelas yang Disediakan | Keterangan |
| :--- | :--- | :--- |
| [`Arduino.h`](../tests/stubs/Arduino.h) | Deklarasi `pinMode`, `digitalWrite`, `digitalRead`, `analogWrite`, `attachInterrupt`, `millis`, `micros`, `delayMicroseconds`, `delay`; kelas abstrak `Stream` (`available`, `read`, `write`, `flush`); kelas `FakeSerial` (`begin`, `available`, `read`, `write`, `operator bool`) dan instance eksternal `Serial..Serial3`, `SerialUSB`. | Menyediakan header pengganti core Arduino untuk `g++`. |
| [`CytronMotorDriver.h`](../tests/stubs/CytronMotorDriver.h) | `enum MODE`, kelas stub `CytronMD` (`CytronMD(MODE, uint8_t, uint8_t)`, `setSpeed(int)`). | Stub opsional kompatibilitas library Cytron (catatan: `wheels.h` kini sudah memiliki implementasi `CytronMD` bawaan dengan guard `#ifndef CYTRON_MOTOR_DRIVER_H`). |
| [`stub_impl.cpp`](../tests/stubs/stub_impl.cpp) | Implementasi no-op seluruh fungsi GPIO/delay Arduino dan simulasi jam `micros()` (bertambah `50 µs` per panggilan) serta `millis()` (`g_t / 1000`). | Memungkinkan `due_robot.ino` di-link dan dijalankan pada PC dengan waktu yang maju secara deterministik. |
| [`smoke_main.cpp`](../tests/stubs/smoke_main.cpp) | `int main()` | Memanggil `setup()` sekali lalu `loop()` sebanyak `20.000` iterasi untuk memastikan tidak ada crash atau *undefined behavior*. |

---

## 5. `run_all_tests.sh` — Orkestrator Pengujian Tanpa Hardware

Skrip [`run_all_tests.sh`](../run_all_tests.sh) menjalankan seluruh rangkaian uji secara berurutan (berhenti segera bila ada kegagalan via `set -e`):
1. Mengompilasi dan menjalankan `tests/host_test.cpp` → `build/host_test`.
2. Mengompilasi `firmware/due_robot/due_robot.ino` bersama `tests/stubs/stub_impl.cpp` dan `tests/stubs/smoke_main.cpp` → `build/smoke`, lalu menjalankannya.
3. Menjalankan `python3 tests/test_python.py`.
