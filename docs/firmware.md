# Dokumentasi Fungsi — Firmware Arduino Due (`firmware/due_robot/`)

Dokumen ini mendokumentasikan seluruh fungsi, metode kelas, dan tipe data pada firmware Arduino Due di folder [`firmware/due_robot/`](../firmware/due_robot/).

## Daftar Isi

1. [`config.h`](#1-configh--konstanta--konfigurasi-keras)
2. [`protocol.h`](#2-protocolh--protokol-paket-serial--parser)
3. [`kinematics.h`](#3-kinematicsh--kinematika-mekanum--ik-planar-lengan)
4. [`runtime.h`](#4-runtimeh--konfigurasi-runtime--sanitasi-batas-mutlak)
5. [`wheels.h`](#5-wheelsh--driver-cytron-encoder-pid--odometri)
6. [`dynamixel_ax.h`](#6-dynamixel_axh--driver-bus-dynamixel-ax-18a)
7. [`arm.h`](#7-armh--kontrol-lengan-6-servo)
8. [`due_robot.ino`](#8-due_robotino--orkestrasi-utama-link-tombol-relay--loop)

---

## 1. `config.h` — Konstanta & Konfigurasi Keras

Berkas [`firmware/due_robot/config.h`](../firmware/due_robot/config.h) tidak mendefinisikan fungsi, melainkan menjadi pusat seluruh konfigurasi kompilasi yang dirujuk oleh semua modul firmware:

- **Link Serial & Timeout:** `LINK_SERIAL` (`SerialUSB` di Due, fallback `Serial`), `LINK_HAS_ALT_USB`, `LINK_BAUD` (`115200`), `WATCHDOG_MS` (`200`), `TEST_TIMEOUT_MS` (`300`).
- **Pin Roda & Encoder (Kanal Fisik 0..3 / M1..M4):** `PIN_M0_*` s.d. `PIN_M3_*`, `CYTRON_MODE` (`PWM_DIR`), `ENC_INPUT_MODE` (`INPUT_PULLUP`). Nilai `ENC_B = 255` mengaktifkan mode encoder *single-channel*.
- **Pin Tombol, Stepper, LED, & Relay:** `PIN_LED` (13), `ESTOP_ENABLED` (0/1), `PIN_ESTOP` (42), `PIN_BTN_START` (40), `PIN_BTN_STOP` (41), `PIN_STEP_STEP` (39), `PIN_STEP_DIR` (38), serta 8 pin relay (`RELAY_PINS[8]`: pin 25–32) dan `RELAY_ON_LEVEL` / `RELAY_OFF_LEVEL`.
- **Dynamixel AX-18A & Geometri Lengan:** `DXL_SERIAL` (`Serial2`), `DXL_BAUD` (`1000000`), `PIN_DXL_DIR` (22), `DXL_DIR_TX_LEVEL`, `DXL_ECHO_DRAIN`, `DXL_TIMEOUT_US`, `DXL_AUTO_EEPROM`, `DXL_RETURN_DELAY`, `ARM_SERVO_ID[6]`, `ARM_ZERO_DEG[6]`, `ARM_SIGN[6]`, `ARM_JOINT_MIN_DEG[5]`, `ARM_JOINT_MAX_DEG[5]`, `ARM_GRIP_OPEN_DEG`, `ARM_GRIP_CLOSE_DEG`, `ARM_HOME_DEG[5]`, `ARM_HOME_GRIP_PCT`, `ARM_L1_MM`, `ARM_L2_MM`, `ARM_L3_MM`, `ARM_ELBOW_UP`.
- **Geometri Roda:** `WHEEL_RADIUS_M`, `WHEEL_LX_M`, `WHEEL_LY_M`, `ENC_PPR`, `GEAR_RATIO`, `WHEEL_MAX_OMEGA`, `PWM_LIMIT`.
- **Batas Mutlak (`HARD_*`):** `HARD_MAX_VX`, `HARD_MAX_VY`, `HARD_MAX_WZ`, `HARD_MAX_ACCEL_LIN`, `HARD_MAX_ACCEL_ANG`, `HARD_MAX_TEST_PWM`, `HARD_MAX_ARM_SPEED_PCT`, `HARD_MAX_ARM_TORQUE_PCT`.
- **Nilai Default (`DEFAULT_*`) & Penjadwalan:** `PID_PERIOD_US` (`10000`), `TELEMETRY_MS` (`50`), `ARM_POLL_MS` (`5`), `ARM_REFRESH_MS` (`1000`).

---

## 2. `protocol.h` — Protokol Paket Serial & Parser

Berkas [`firmware/due_robot/protocol.h`](../firmware/due_robot/protocol.h) mendefinisikan format frame biner `[0xAA][0x55][LEN][TYPE][PAYLOAD x LEN][CRC8]` (little-endian, bebas dependensi Arduino) yang harus identik dengan [`jetson/protocol.py`](../jetson/protocol.py).

### Struktur Payload (`#pragma pack(push, 1)`)

| Struct | Ukuran | Keterangan |
| :--- | :---: | :--- |
| `CmdVel` | 12 B | Target kecepatan `vx`, `vy` (m/s), `wz` (rad/s) |
| `ArmTarget` | 21 B | Target kartesian `x_mm`, `z_mm`, `phi_deg`, `yaw_deg`, `roll_deg`, `grip_pct` (`0..100`) |
| `ArmJoints` | 11 B | Sudut sendi langsung `deg10[5]` (satuan `0.1°`) dan `grip_pct` |
| `RuntimeConfig` | 41 B | Masker invert motor/encoder, `map[4]`, PID (`kp, ki, kd`), batas kecepatan/akselerasi, `test_pwm_max`, `arm_speed_pct`, `arm_torque_pct` |
| `WheelTest` | 4 B | Uji roda open-loop: indeks `wheel`, `pwm` (`-255..255`), flag `raw` (`1` = abaikan mapping & invert) |
| `Telemetry` | 82 B | Timestamp `t_ms`, `ticks[4]`, `rpm[4]`, odometri (`odom_x, odom_y, odom_th`), data 6 servo (`servo_pos`, `servo_load`, `servo_temp`), bitmask `servo_comm_err`, `servo_hw_err`, `flags` |

### `crc8_update`

- **Lokasi:** [`protocol.h#L43-L48`](../firmware/due_robot/protocol.h#L43-L48)
- **Tanda tangan:** `static inline uint8_t crc8_update(uint8_t crc, uint8_t data)`
- **Deskripsi:** Memperbarui nilai checksum CRC-8 (polinomial `0x07`, nilai awal `0x00`) untuk satu byte data.
- **Parameter:**
  - `crc`: Nilai CRC sementara saat ini.
  - `data`: Satu byte masukan berikutnya.
- **Nilai kembali:** Nilai CRC-8 hasil pembaruan (`uint8_t`).

### `protoEncode`

- **Lokasi:** [`protocol.h#L101-L108`](../firmware/due_robot/protocol.h#L101-L108)
- **Tanda tangan:** `static inline size_t protoEncode(uint8_t* out, uint8_t type, const void* payload, uint8_t len)`
- **Deskripsi:** Menyusun satu frame protokol lengkap ke buffer `out` dengan header `0xAA 0x55`, panjang `len`, tipe pesan `type`, salinan `payload`, dan checksum CRC-8 atas byte `[LEN, TYPE, PAYLOAD...]`.
- **Parameter:**
  - `out`: Buffer tujuan (minimal berukuran `PROTO_MAX_PAYLOAD + 5` byte).
  - `type`: Kode tipe pesan (`MSG_*`).
  - `payload`: Pointer ke data payload (boleh `nullptr` jika `len == 0`).
  - `len`: Panjang payload dalam byte.
- **Nilai kembali:** Total panjang frame hasil encode (`5 + len` byte).

### Kelas `FrameParser`

Parser mesin keadaan (*state machine*) byte-per-byte untuk mengekstrak frame valid dari aliran serial yang dapat mengandung *noise*.

#### `FrameParser::FrameParser`

- **Lokasi:** [`protocol.h#L118`](../firmware/due_robot/protocol.h#L118)
- **Tanda tangan:** `FrameParser()`
- **Deskripsi:** Menginisialisasi seluruh field publik (`type`, `len`, `crcErrors`) dan state internal parser (`ST_S1`, indeks `0`, CRC `0`).

#### `FrameParser::feed`

- **Lokasi:** [`protocol.h#L120-L144`](../firmware/due_robot/protocol.h#L120-L144)
- **Tanda tangan:** `bool feed(uint8_t b)`
- **Deskripsi:** Memproses satu byte masuk melalui state `ST_S1 → ST_S2 → ST_LEN → ST_TYPE → ST_PAY → ST_CRC`. Menangani kemunculan byte `0xAA` beruntun, menolak `len > PROTO_MAX_PAYLOAD`, serta memverifikasi CRC-8 di akhir frame.
- **Parameter:**
  - `b`: Satu byte yang diterima dari serial.
- **Nilai kembali:** `true` tepat ketika satu frame valid selesai diterima (data siap dibaca pada anggota `type`, `len`, dan `payload[]`); `false` bila belum selesai atau gagal CRC (jika gagal CRC, `crcErrors` ditambah 1).

---

## 3. `kinematics.h` — Kinematika Mekanum & IK Planar Lengan

Berkas [`firmware/due_robot/kinematics.h`](../firmware/due_robot/kinematics.h) berisi fungsi matematika murni (tanpa dependensi Arduino) agar dapat diuji langsung di PC.

### `kClamp`

- **Lokasi:** [`kinematics.h#L11-L15`](../firmware/due_robot/kinematics.h#L11-L15)
- **Tanda tangan:** `static inline float kClamp(float v, float lo, float hi)`
- **Deskripsi:** Membatasi nilai `v` agar berada pada rentang `[lo, hi]`. Dirancang aman terhadap `NaN`: ekspresi `!(v >= lo)` bernilai benar untuk `NaN` sehingga mengembalikan `lo`.
- **Parameter:** `v` (nilai masukan), `lo` (batas bawah), `hi` (batas atas).
- **Nilai kembali:** Nilai yang telah dibatasi (`float`).

### `kFinite`

- **Lokasi:** [`kinematics.h#L17`](../firmware/due_robot/kinematics.h#L17)
- **Tanda tangan:** `static inline bool kFinite(float v)`
- **Deskripsi:** Memeriksa apakah bilangan floating-point `v` bernilai berhingga (bukan `NaN` maupun `±Inf`) dengan cara portabel `(v == v) && ((v - v) == 0.0f)`.
- **Parameter:** `v`: Nilai float yang diperiksa.
- **Nilai kembali:** `true` jika berhingga, `false` jika `NaN` atau tak hingga.

### `mecanumIK`

- **Lokasi:** [`kinematics.h#L21-L26`](../firmware/due_robot/kinematics.h#L21-L26)
- **Tanda tangan:** `static inline void mecanumIK(float vx, float vy, float wz, float r, float L, float w[4])`
- **Deskripsi:** Menghitung kinematika balik (*inverse kinematics*) 4 roda mekanum dari kecepatan bodi robot ke kecepatan sudut tiap roda logis (`0=FL, 1=FR, 2=RL, 3=RR`).
  - `w[0] = (vx - vy - L * wz) / r`
  - `w[1] = (vx + vy + L * wz) / r`
  - `w[2] = (vx + vy - L * wz) / r`
  - `w[3] = (vx - vy + L * wz) / r`
- **Parameter:**
  - `vx`, `vy`: Kecepatan linear maju & geser kiri (m/s).
  - `wz`: Kecepatan sudut putar CCW (rad/s).
  - `r`: Jari-jari roda (m).
  - `L`: Jumlah setengah jarak sumbu roda `lx + ly` (m).
  - `w[4]`: Array keluaran kecepatan sudut masing-masing roda (rad/s).

### `mecanumFK`

- **Lokasi:** [`kinematics.h#L28-L32`](../firmware/due_robot/kinematics.h#L28-L32)
- **Tanda tangan:** `static inline void mecanumFK(const float w[4], float r, float L, float* vx, float* vy, float* wz)`
- **Deskripsi:** Menghitung kinematika maju (*forward kinematics*) dari kecepatan sudut 4 roda logis menjadi kecepatan bodi robot untuk perhitungan odometri.
- **Parameter:**
  - `w[4]`: Array kecepatan sudut 4 roda logis (rad/s).
  - `r`: Jari-jari roda (m).
  - `L`: `lx + ly` (m).
  - `vx`, `vy`, `wz`: Pointer keluaran kecepatan linear (m/s) dan sudut (rad/s).

### `kRamp`

- **Lokasi:** [`kinematics.h#L34-L39`](../firmware/due_robot/kinematics.h#L34-L39)
- **Tanda tangan:** `static inline float kRamp(float cur, float target, float maxStep)`
- **Deskripsi:** Menggerakkan nilai `cur` menuju `target` dengan perubahan maksimum sebesar `±maxStep` per langkah (digunakan untuk pembatasan percepatan / *slew-rate limiter*).
- **Parameter:** `cur` (nilai saat ini), `target` (nilai tujuan), `maxStep` (langkah maksimum positif).
- **Nilai kembali:** Nilai baru setelah dibatasi laju perubahannya.

### `kWrap180`

- **Lokasi:** [`kinematics.h#L41-L45`](../firmware/due_robot/kinematics.h#L41-L45)
- **Tanda tangan:** `static inline float kWrap180(float deg)`
- **Deskripsi:** Membungkus sudut dalam derajat ke rentang `[-180°, 180°]`.
- **Parameter:** `deg`: Sudut masukan dalam derajat.
- **Nilai kembali:** Sudut ternormalisasi pada `[-180.0, 180.0]`.

### `armPlanarIK`

- **Lokasi:** [`kinematics.h#L50-L69`](../firmware/due_robot/kinematics.h#L50-L69)
- **Tanda tangan:** `static inline bool armPlanarIK(float x, float z, float phiDeg, float L1, float L2, float L3, bool elbowUp, float out[3])`
- **Deskripsi:** Menyelesaikan kinematika balik planar 3-link untuk lengan robot. Pertama menghitung titik pusat pergelangan `(wx, wz)` dengan mengurangi vektor link ke-3 (`L3`, sudut `phiDeg`), lalu menerapkan hukum kosinus untuk mendapatkan `theta2` (dengan toleransi numerik `±1.0001`), `theta1`, dan `theta3`, kemudian membungkus ketiganya ke `[-180°, 180°]`.
- **Parameter:**
  - `x`, `z`: Posisi ujung gripper relatif bahu (mm).
  - `phiDeg`: Sudut pitch gripper dari horizontal (derajat).
  - `L1`, `L2`, `L3`: Panjang link bahu→siku, siku→pergelangan, pergelangan→ujung gripper (mm).
  - `elbowUp`: `true` memilih konfigurasi siku di atas (`s = -s`, menghasilkan `theta2 <= 0`), `false` memilih siku di bawah.
  - `out[3]`: Array keluaran `[theta1, theta2, theta3]` dalam derajat.
- **Nilai kembali:** `true` jika target terjangkau dan masukan valid; `false` jika ada masukan non-finite atau di luar jangkauan mekanis (`|D| > 1`).

---

## 4. `runtime.h` — Konfigurasi Runtime & Sanitasi Batas Mutlak

Berkas [`firmware/due_robot/runtime.h`](../firmware/due_robot/runtime.h) mengelola variabel global `g_cfg` (`RuntimeConfig`) dan `g_cfgFromJetson`.

### `cfgDefaults`

- **Lokasi:** [`runtime.h#L12-L23`](../firmware/due_robot/runtime.h#L12-L23)
- **Tanda tangan:** `static void cfgDefaults()`
- **Deskripsi:** Mengisi struktur konfigurasi global `g_cfg` dengan seluruh konstanta `DEFAULT_*` dari `config.h`. Dipanggil saat `setup()` sebelum Jetson mengirimkan konfigurasi.

### `clampF`

- **Lokasi:** [`runtime.h#L25-L29`](../firmware/due_robot/runtime.h#L25-L29)
- **Tanda tangan:** `static bool clampF(float& v, float lo, float hi)`
- **Deskripsi:** Membatasi referensi float `v` secara in-place ke `[lo, hi]` (nilai `NaN` dipaksa menjadi `lo`).
- **Parameter:** `v` (referensi nilai), `lo` (batas bawah), `hi` (batas atas).
- **Nilai kembali:** `true` bila nilai `v` diubah/dipotong, `false` bila sudah berada dalam rentang.

### `clampU8`

- **Lokasi:** [`runtime.h#L30-L34`](../firmware/due_robot/runtime.h#L30-L34)
- **Tanda tangan:** `static bool clampU8(uint8_t& v, uint8_t lo, uint8_t hi)`
- **Deskripsi:** Membatasi referensi `uint8_t` `v` secara in-place ke `[lo, hi]`.
- **Parameter:** `v` (referensi nilai), `lo` (batas bawah), `hi` (batas atas).
- **Nilai kembali:** `true` bila nilai dipotong, `false` bila tetap.

### `cfgSanitize`

- **Lokasi:** [`runtime.h#L37-L58`](../firmware/due_robot/runtime.h#L37-L58)
- **Tanda tangan:** `static uint8_t cfgSanitize(RuntimeConfig& c)`
- **Deskripsi:** Memvalidasi dan memotong seluruh field `RuntimeConfig` yang diterima dari Jetson terhadap batas mutlak `HARD_*` di `config.h`:
  - Memastikan `c.map[0..3]` adalah permutasi valid dari `0, 1, 2, 3`.
  - Memastikan `invert_motor` dan `invert_enc` hanya memakai 4 bit terbawah (`& 0x0F`).
  - Memotong PID (`kp: 0..200`, `ki: 0..500`, `kd: 0..50`), kecepatan maks, akselerasi (`min 0.05`), `test_pwm_max`, `arm_speed_pct` (`min 1`), dan `arm_torque_pct` terhadap `HARD_*`.
- **Parameter:** `c`: Referensi `RuntimeConfig` yang akan diperiksa dan dimodifikasi in-place.
- **Nilai kembali:** Kode status untuk `MSG_CONFIG_ACK`:
  - `0`: Semua nilai valid tanpa pemotongan.
  - `1`: Valid, tetapi minimal satu nilai dipotong ke batas mutlak.
  - `2`: Ditolak (pemetaan roda `map` tidak valid / duplikat / di luar `0..3`).

---

## 5. `wheels.h` — Driver Cytron, Encoder, PID & Odometri

Berkas [`firmware/due_robot/wheels.h`](../firmware/due_robot/wheels.h) mengimplementasikan driver motor Cytron internal, pembacaan encoder berbasis interupsi, kontrol PID + feed-forward 4 roda mekanum, mode uji open-loop, watchdog kecepatan, dan integrasi odometri.

### Kelas `CytronMD`

Driver bawaan (tanpa library eksternal, dilindungi guard `CYTRON_MOTOR_DRIVER_H`) untuk driver motor Cytron dalam mode `PWM_DIR` atau `PWM_PWM`.

#### `CytronMD::CytronMD`

- **Lokasi:** [`wheels.h#L27-L28`](../firmware/due_robot/wheels.h#L27-L28)
- **Tanda tangan:**
  - `CytronMD()`
  - `CytronMD(MODE mode, uint8_t pin1, uint8_t pin2)`
- **Deskripsi:** Konstruktor default (mengatur `PWM_DIR`, pin `0`) dan konstruktor berparameter yang langsung memanggil `begin()`.

#### `CytronMD::begin`

- **Lokasi:** [`wheels.h#L30-L39`](../firmware/due_robot/wheels.h#L30-L39)
- **Tanda tangan:** `void begin(MODE mode, uint8_t pin1, uint8_t pin2)`
- **Deskripsi:** Menyimpan mode dan pin driver, mengatur kedua pin sebagai `OUTPUT`, serta menuliskannya `LOW` agar motor diam saat awal.

#### `CytronMD::setSpeed`

- **Lokasi:** [`wheels.h#L41-L75`](../firmware/due_robot/wheels.h#L41-L75)
- **Tanda tangan:** `void setSpeed(int16_t speed)`
- **Deskripsi:** Mengatur kecepatan dan arah motor pada rentang `[-255, 255]`. Pada mode `PWM_DIR`, `pin1` menerima besaran PWM (`analogWrite`) dan `pin2` menerima arah (`LOW` untuk maju `>= 0`, `HIGH` untuk mundur `< 0`). Pada mode `PWM_PWM`, sinyal PWM dialirkan ke salah satu pin sesuai tanda.
- **Parameter:** `speed`: Perintah PWM bertanda (`-255..255`; nilai di luar rentang akan di-clamp).

### Fungsi Encoder & ISR

#### `encUpdate`

- **Lokasi:** [`wheels.h#L97-L108`](../firmware/due_robot/wheels.h#L97-L108)
- **Tanda tangan:** `static inline void encUpdate(uint8_t ch)`
- **Deskripsi:** Memperbarui pencacah encoder `g_encCount[ch]` untuk kanal fisik `ch` saat dipicu interupsi.
  - Jika `W_ENC_B_PIN[ch] == 255` (*single-channel*), penambahan menggunakan tanda perintah motor terakhir `g_motorSign[ch]` (`+1` atau `-1`).
  - Jika encoder quadrature 2-kanal aktif, membaca pin A & B lalu mencari delta `{-1, 0, +1}` pada tabel transisi `QTAB[16]` dan menyimpan state baru ke `g_encPrev[ch]`.
- **Parameter:** `ch`: Kanal fisik motor (`0..3`).

#### `isrEnc0`, `isrEnc1`, `isrEnc2`, `isrEnc3`

- **Lokasi:** [`wheels.h#L109-L112`](../firmware/due_robot/wheels.h#L109-L112)
- **Tanda tangan:** `static void isrEnc0()` .. `static void isrEnc3()`
- **Deskripsi:** Empat *Interrupt Service Routine* (ISR) yang didaftarkan melalui `attachInterrupt(..., CHANGE)` pada pin encoder kanal fisik `0..3`; masing-masing memanggil `encUpdate(0..3)`.

### Fungsi Kontrol Roda & Pembantu

#### `wheelCpr`

- **Lokasi:** [`wheels.h#L143-L146`](../firmware/due_robot/wheels.h#L143-L146)
- **Tanda tangan:** `static inline float wheelCpr(uint8_t i)`
- **Deskripsi:** Mengembalikan jumlah hitungan encoder per putaran penuh roda (*counts per revolution*) untuk roda logis `i`, yaitu `WHEEL_CPR_SINGLE` (`ENC_PPR * 2 * GEAR_RATIO`) untuk mode 1-kanal atau `WHEEL_CPR_QUAD` (`ENC_PPR * 4 * GEAR_RATIO`) untuk mode quadrature.
- **Parameter:** `i`: Indeks roda logis (`0..3`).
- **Nilai kembali:** CPR roda (`float`).

#### `clampI`

- **Lokasi:** [`wheels.h#L148`](../firmware/due_robot/wheels.h#L148)
- **Tanda tangan:** `static inline int clampI(int v, int lo, int hi)`
- **Deskripsi:** Membatasi bilangan bulat `v` ke rentang `[lo, hi]`.

#### `wheelTicks`

- **Lokasi:** [`wheels.h#L154-L163`](../firmware/due_robot/wheels.h#L154-L163)
- **Tanda tangan:** `static int32_t wheelTicks(uint8_t i)`
- **Deskripsi:** Membaca nilai tick encoder roda logis `i` berdasarkan pemetaan kanal fisik `g_cfg.map[i]` secara atomik (`noInterrupts()`/`interrupts()`, aman untuk board 8-bit seperti Mega maupun 32-bit Due). Pada mode encoder 1-kanal (`ENC_B == 255`), nilai langsung dikembalikan karena arah hitung sudah mengikuti arah logis roda; pada mode 2-kanal, tandanya dibalik bila bit `i` pada `g_cfg.invert_enc` aktif.
- **Parameter:** `i`: Indeks roda logis (`0=FL, 1=FR, 2=RL, 3=RR`).
- **Nilai kembali:** Jumlah tick encoder bertanda (`int32_t`).

#### `wheelsHasEncFault`

- **Lokasi:** [`wheels.h#L165-L171`](../firmware/due_robot/wheels.h#L165-L171)
- **Tanda tangan:** `static bool wheelsHasEncFault()`
- **Deskripsi:** Mengembalikan `true` jika minimal satu roda sedang berada dalam kondisi `enc_fault` (tidak menerima pulsa encoder saat digerakkan). Dipakai oleh `buildFlags()` untuk menyalakan bit `FLAG_ENC_FAULT`.

#### `motorRaw`

- **Lokasi:** [`wheels.h#L156-L162`](../firmware/due_robot/wheels.h#L156-L162)
- **Tanda tangan:** `static void motorRaw(uint8_t ch, int pwm)`
- **Deskripsi:** Mengirim PWM langsung ke kanal fisik `ch` (setelah di-clamp ke `±PWM_LIMIT`) dan mencatat arah terakhir ke `g_motorSign[ch]` (dipakai encoder *single-channel* ketika PWM non-nol).
- **Parameter:** `ch` (kanal fisik `0..3`), `pwm` (nilai PWM bertanda).

#### `motorLogical`

- **Lokasi:** [`wheels.h#L163-L170`](../firmware/due_robot/wheels.h#L163-L170)
- **Tanda tangan:** `static void motorLogical(uint8_t i, int pwm)`
- **Deskripsi:** Menggerakkan roda logis `i` dengan nilai `pwm`, menyimpannya ke `g_w[i].pwm`, menerapkan inversi bila bit `i` di `g_cfg.invert_motor` aktif, lalu meneruskannya ke kanal fisik via `motorRaw(g_cfg.map[i], pwm)`.
- **Parameter:** `i` (roda logis `0..3`), `pwm` (nilai PWM bertanda).

#### `wheelsResetPid`

- **Lokasi:** [`wheels.h#L172-L179`](../firmware/due_robot/wheels.h#L172-L179)
- **Tanda tangan:** `static void wheelsResetPid()`
- **Deskripsi:** Mereset state akumulator integral (`integ`) dan error sebelumnya (`prev_err`) pada keempat roda menjadi `0`.

#### `wheelsStopAll`

- **Lokasi:** [`wheels.h#L181-L193`](../firmware/due_robot/wheels.h#L181-L193)
- **Tanda tangan:** `static void wheelsStopAll()`
- **Deskripsi:** Menghentikan seluruh pergerakan roda seketika: menolkan target & kecepatan saat ini (`g_tgt*`, `g_cur*`), menolkan `target_w` dan `pwm` semua roda, mereset PID, serta mengirim `motorRaw(ch, 0)` ke seluruh 4 kanal fisik.

#### `wheelsInit`

- **Lokasi:** [`wheels.h#L195-L225`](../firmware/due_robot/wheels.h#L195-L225)
- **Tanda tangan:** `static void wheelsInit()`
- **Deskripsi:** Menginisialisasi 4 driver motor Cytron (kecepatan 0), mengonfigurasi pin encoder beserta pembacaan awal `g_encPrev`, memasang interupsi `CHANGE` untuk encoder A (dan B jika bukan `255`), mereset state roda, odometri, watchdog, mode tes, lalu memanggil `wheelsStopAll()`.

#### `wheelsOnConfigChanged`

- **Lokasi:** [`wheels.h#L228-L237`](../firmware/due_robot/wheels.h#L228-L237)
- **Tanda tangan:** `static void wheelsOnConfigChanged()`
- **Deskripsi:** Dipanggil segera setelah konfigurasi runtime diperbarui. Menghentikan semua roda, mematikan mode tes, menyelaraskan `last_ticks` tiap roda ke `wheelTicks(i)` baru (mencegah lonjakan kecepatan akibat perubahan mapping/invert), dan menolkan `omega`.

#### `wheelsSetVelocity`

- **Lokasi:** [`wheels.h#L239-L249`](../firmware/due_robot/wheels.h#L239-L249)
- **Tanda tangan:** `static void wheelsSetVelocity(float vx, float vy, float wz)`
- **Deskripsi:** Menetapkan target kecepatan bodi robot (`g_tgtVx`, `g_tgtVy`, `g_tgtWz`) setelah memvalidasi angka finite (jika ada yang non-finite, semuanya dijadikan `0`) dan memotongnya ke batas konfigurasi `±g_cfg.max_vx/vy/wz`. Juga memperbarui stempel waktu watchdog `g_lastVelMs = millis()`.
- **Parameter:** `vx`, `vy` (m/s), `wz` (rad/s).

#### `wheelsStartTest`

- **Lokasi:** [`wheels.h#L251-L261`](../firmware/due_robot/wheels.h#L251-L261)
- **Tanda tangan:** `static void wheelsStartTest(uint8_t wheel, int pwm, bool raw)`
- **Deskripsi:** Mengaktifkan mode uji roda open-loop untuk satu roda selama `TEST_TIMEOUT_MS` (300 ms). Nilai `pwm` dipotong ke `±g_cfg.test_pwm_max`. Mengabaikan perintah jika `wheel > 3`.
- **Parameter:**
  - `wheel`: Indeks roda (`0..3`), logis bila `raw == false`, kanal fisik bila `raw == true`.
  - `pwm`: Perintah PWM bertanda.
  - `raw`: `true` untuk melewati pemetaan & invert.

#### `wheelsStep`

- **Lokasi:** [`wheels.h#L264-L360`](../firmware/due_robot/wheels.h#L264-L360)
- **Tanda tangan:** `static void wheelsStep(float dt, bool halted)`
- **Deskripsi:** Menjalankan satu siklus kontrol roda (dipanggil pada ~100 Hz dari `loop()`):
  1. **Pengukuran Kecepatan:** Menghitung selisih tick encoder per roda, mengonversi ke rad/s, lalu memfilter eksponensial dengan faktor `OMEGA_ALPHA = 0.4`.
  2. **Odometri:** Menghitung `(vx, vy, wz)` dengan `mecanumFK()` dan mengintegrasikan pose global `(g_odomX, g_odomY, g_odomTh)` dengan pembungkusan sudut `[-π, π]`.
  3. **E-Stop (`halted`):** Bila aktif, membatalkan mode tes, memanggil `wheelsStopAll()`, dan keluar.
  4. **Mode Tes Open-Loop:** Mematikan tes bila melewati `g_testDeadline`; bila masih aktif, mematikan semua motor lain, menyalakan satu motor target (`motorRaw` atau `motorLogical`), mereset PID, dan keluar.
  5. **Watchdog Kecepatan:** Bila `(now - g_lastVelMs) > WATCHDOG_MS`, menolkan target dan kecepatan saat ini.
  6. **Ramp Percepatan:** Melakukan *ramping* `g_curVx`, `g_curVy`, `g_curWz` dengan `kRamp()` sesuai `accel_lin * dt` dan `accel_ang * dt`.
  7. **Kinematika + PID + Feed-Forward & Proteksi Encoder Mati:** Menghitung target sudut roda via `mecanumIK()`. Jika `tw[i] == 0`, mereset PID dan mengirim PWM `0`. Bila `|tw[i]| >= ENC_FAULT_MIN_W` (`0.5 rad/s`) namun tidak ada tick selama `>= ENC_FAULT_MS` (`200 ms`), roda ditandai `enc_fault`, akumulator integral dinolkan, dan keluaran memakai fallback *feed-forward* dengan rasio `PWM/(rad/s)` rata-rata dari roda yang sehat (atau `WHEEL_FF` bila semua bermasalah) agar tidak melesat lebih cepat; status otomatis pulih begitu pulsa encoder masuk kembali. Pada mode encoder 1-kanal, keluaran PID juga diklem agar tidak membalik arah melawan `tw[i]`.
- **Parameter:**
  - `dt`: Selang waktu aktual sejak pemanggilan sebelumnya (detik).
  - `halted`: `true` jika E-Stop aktif.

---

## 6. `dynamixel_ax.h` — Driver Bus Dynamixel AX-18A

Berkas [`firmware/due_robot/dynamixel_ax.h`](../firmware/due_robot/dynamixel_ax.h) berisi kelas `AxBus`, driver minimalis protokol Dynamixel 1.0 half-duplex menggunakan satu pin kontrol arah (`PIN_DXL_DIR`).

### `AxBus::begin`

- **Lokasi:** [`dynamixel_ax.h#L25-L29`](../firmware/due_robot/dynamixel_ax.h#L25-L29)
- **Tanda tangan:** `void begin(Stream* s, uint8_t dirPin)`
- **Deskripsi:** Menyimpan pointer objek `Stream` serial dan pin arah half-duplex, mengatur pin arah sebagai `OUTPUT`, dan meletakkannya pada mode terima (`DXL_RX_LEVEL`).

### `AxBus::readRegs`

- **Lokasi:** [`dynamixel_ax.h#L32-L36`](../firmware/due_robot/dynamixel_ax.h#L32-L36)
- **Tanda tangan:** `bool readRegs(uint8_t id, uint8_t addr, uint8_t n, uint8_t* out, uint8_t& err)`
- **Deskripsi:** Membaca `n` byte register berurutan mulai dari alamat `addr` pada servo ber-ID `id` menggunakan instruksi `AX_INST_READ`.
- **Parameter:** `id` (ID servo), `addr` (alamat register awal), `n` (jumlah byte), `out` (buffer hasil), `err` (referensi keluaran byte error dari servo).
- **Nilai kembali:** `true` jika status packet valid diterima sebelum timeout, `false` jika gagal/timeout.

### `AxBus::ping`

- **Lokasi:** [`dynamixel_ax.h#L38-L42`](../firmware/due_robot/dynamixel_ax.h#L38-L42)
- **Tanda tangan:** `bool ping(uint8_t id)`
- **Deskripsi:** Mengirim instruksi `AX_INST_PING` ke servo `id` untuk memeriksa apakah servo aktif merespons di bus.
- **Nilai kembali:** `true` jika servo membalas valid.

### `AxBus::write8Ack`

- **Lokasi:** [`dynamixel_ax.h#L45-L49`](../firmware/due_robot/dynamixel_ax.h#L45-L49)
- **Tanda tangan:** `bool write8Ack(uint8_t id, uint8_t addr, uint8_t val)`
- **Deskripsi:** Menulis 1 byte nilai `val` ke register `addr` servo `id` lalu menunggu balasan status packet (dipakai saat inisialisasi EEPROM sebelum Status Return Level diubah ke `1`).
- **Nilai kembali:** `true` jika penulisan diakui servo.

### `AxBus::broadcast8`

- **Lokasi:** [`dynamixel_ax.h#L52-L55`](../firmware/due_robot/dynamixel_ax.h#L52-L55)
- **Tanda tangan:** `void broadcast8(uint8_t addr, uint8_t val)`
- **Deskripsi:** Menulis 1 byte nilai `val` ke register `addr` seluruh servo secara serentak via ID broadcast `0xFE` (tanpa balasan).

### `AxBus::broadcast16`

- **Lokasi:** [`dynamixel_ax.h#L56-L59`](../firmware/due_robot/dynamixel_ax.h#L56-L59)
- **Tanda tangan:** `void broadcast16(uint8_t addr, uint16_t val)`
- **Deskripsi:** Menulis 2 byte nilai `val` (little-endian) ke register `addr` seluruh servo via ID broadcast `0xFE`.

### `AxBus::syncWritePosSpeed`

- **Lokasi:** [`dynamixel_ax.h#L62-L73`](../firmware/due_robot/dynamixel_ax.h#L62-L73)
- **Tanda tangan:** `void syncWritePosSpeed(const uint8_t* ids, const uint16_t* pos, const uint16_t* spd, uint8_t n)`
- **Deskripsi:** Mengirim satu paket `SYNC WRITE` (`0x83`) ke alamat `AX_REG_GOAL_POS` (4 byte per servo: Goal Position 2 byte + Moving Speed 2 byte) untuk menggerakkan hingga 8 servo secara bersamaan.
- **Parameter:** `ids` (array ID servo), `pos` (array goal raw `0..1023`), `spd` (array moving speed raw `1..1023`), `n` (jumlah servo, dibatasi maksimal 8).

### `AxBus::drain` *(private)*

- **Lokasi:** [`dynamixel_ax.h#L79`](../firmware/due_robot/dynamixel_ax.h#L79)
- **Tanda tangan:** `void drain()`
- **Deskripsi:** Menguras seluruh byte sisa di buffer RX serial sebelum mengirim paket baru atau setelah selesai TX (jika `DXL_ECHO_DRAIN == 1`).

### `AxBus::sendPacket` *(private)*

- **Lokasi:** [`dynamixel_ax.h#L81-L99`](../firmware/due_robot/dynamixel_ax.h#L81-L99)
- **Tanda tangan:** `void sendPacket(uint8_t id, uint8_t inst, const uint8_t* params, uint8_t n)`
- **Deskripsi:** Merakit paket Dynamixel 1.0 (`FF FF ID LEN INST PARAMS... ~SUM`), menguras RX, mengubah pin arah ke mode kirim (`DXL_DIR_TX_LEVEL`), menulis dan `flush()` serial, mengembalikan pin arah ke mode terima (`DXL_RX_LEVEL`), lalu menguras echo bila `DXL_ECHO_DRAIN` aktif.

### `AxBus::readStatus` *(private)*

- **Lokasi:** [`dynamixel_ax.h#L102-L137`](../firmware/due_robot/dynamixel_ax.h#L102-L137)
- **Tanda tangan:** `bool readStatus(uint8_t id, uint8_t* out, uint8_t expect, uint8_t& err)`
- **Deskripsi:** Membaca dan mem-parsing status packet (`FF FF ID LEN ERR PARAM... CHK`) hingga batas waktu `DXL_TIMEOUT_US` (3000 µs). Memverifikasi checksum, kesesuaian `id`, dan jumlah parameter `expect`.
- **Nilai kembali:** `true` bila status packet cocok dan valid (menyalin parameter ke `out` dan byte error ke `err`); `false` bila timeout.

---

## 7. `arm.h` — Kontrol Lengan 6-Servo

Berkas [`firmware/due_robot/arm.h`](../firmware/due_robot/arm.h) mengelola 6 servo lengan Dynamixel AX-18A (`0=yaw`, `1=bahu`, `2=siku`, `3=pitch pergelangan`, `4=roll pergelangan`, `5=gripper`).

### `degToRaw`

- **Lokasi:** [`arm.h#L24-L27`](../firmware/due_robot/arm.h#L24-L27)
- **Tanda tangan:** `static uint16_t degToRaw(float servoDeg)`
- **Deskripsi:** Mengonversi sudut fisik servo (`0..300°`, di-clamp) ke nilai register Dynamixel AX-18A (`0..1023`, dibulatkan ke integer terdekat).

### `speedRaw`

- **Lokasi:** [`arm.h#L28-L32`](../firmware/due_robot/arm.h#L28-L32)
- **Tanda tangan:** `static uint16_t speedRaw()`
- **Deskripsi:** Mengonversi `g_cfg.arm_speed_pct` (`1..100%`) ke nilai register Moving Speed Dynamixel (`1..1023`). Nilai minimal dijaga `>= 1` karena pada AX-18A nilai `0` berarti kecepatan penuh tanpa batas.

### `torqueLimitRaw`

- **Lokasi:** [`arm.h#L33`](../firmware/due_robot/arm.h#L33)
- **Tanda tangan:** `static uint16_t torqueLimitRaw()`
- **Deskripsi:** Mengonversi `g_cfg.arm_torque_pct` (`0..100%`) ke nilai register Torque Limit Dynamixel (`0..1023`).

### `armSendGoals`

- **Lokasi:** [`arm.h#L35-L39`](../firmware/due_robot/arm.h#L35-L39)
- **Tanda tangan:** `static void armSendGoals()`
- **Deskripsi:** Mengirim array `g_goalRaw[6]` dan kecepatan `speedRaw()` ke seluruh 6 servo secara serentak menggunakan `g_ax.syncWritePosSpeed()`.

### `armPollOne`

- **Lokasi:** [`arm.h#L41-L57`](../firmware/due_robot/arm.h#L41-L57)
- **Tanda tangan:** `static void armPollOne()`
- **Deskripsi:** Membaca 8 byte status dari **satu** servo secara bergilir (round-robin via `g_pollIdx`) mulai dari register `AX_REG_PRESENT_POS (36)`: Present Position (36–37), Speed (38–39), Load (40–41), Voltage (42), dan Temperature (43). Memperbarui `g_servoPos`, `g_servoLoad`, `g_servoTemp`, `g_servoValid`, serta bit error `g_servoCommErr` dan `g_servoHwErr`.

### `armPollAll`

- **Lokasi:** [`arm.h#L59`](../firmware/due_robot/arm.h#L59)
- **Tanda tangan:** `static void armPollAll()`
- **Deskripsi:** Memanggil `armPollOne()` sebanyak `ARM_NUM_SERVOS` (6 kali) untuk memperbarui pembacaan seluruh servo sekaligus.

### `armSetJoints`

- **Lokasi:** [`arm.h#L62-L71`](../firmware/due_robot/arm.h#L62-L71)
- **Tanda tangan:** `static void armSetJoints(const float j[5], uint8_t gripPct)`
- **Deskripsi:** Mengonversi 5 sudut ruang sendi (`j[0..4]` dalam derajat) dan bukaan gripper (`gripPct`, `0..100%`) ke nilai raw `g_goalRaw[0..5]`, kemudian langsung mengirimnya via `armSendGoals()`. Tiap sendi di-clamp ke `[ARM_JOINT_MIN_DEG[k], ARM_JOINT_MAX_DEG[k]]` sebelum ditambahkan offset `ARM_ZERO_DEG[k]` dan arah `ARM_SIGN[k]`. Gripper diinterpolasi linear antara `ARM_GRIP_OPEN_DEG` (0%) hingga `ARM_GRIP_CLOSE_DEG` (100%).

### `jointsInLimits`

- **Lokasi:** [`arm.h#L73-L77`](../firmware/due_robot/arm.h#L73-L77)
- **Tanda tangan:** `static bool jointsInLimits(const float j[5])`
- **Deskripsi:** Memeriksa apakah kelima sudut sendi berada di dalam batas `[ARM_JOINT_MIN_DEG[k], ARM_JOINT_MAX_DEG[k]]` (nilai `NaN` juga menghasilkan `false`).
- **Nilai kembali:** `true` jika semua sendi dalam batas aman, `false` jika ada yang melanggar.

### `armSetCartesian`

- **Lokasi:** [`arm.h#L80-L89`](../firmware/due_robot/arm.h#L80-L89)
- **Tanda tangan:** `static void armSetCartesian(const ArmTarget& t)`
- **Deskripsi:** Menggerakkan lengan ke target kartesian `t`. Memanggil `armPlanarIK()` lalu memeriksa kelima sendi dengan `jointsInLimits()`. Jika IK gagal atau ada sendi di luar batas, menyetel `g_ikFail = true` dan **menolak gerakan** (lengan tetap diam). Jika valid, menyetel `g_ikFail = false` dan memanggil `armSetJoints()`.

### `armSetJointsCmd`

- **Lokasi:** [`arm.h#L91-L96`](../firmware/due_robot/arm.h#L91-L96)
- **Tanda tangan:** `static void armSetJointsCmd(const ArmJoints& a)`
- **Deskripsi:** Menangani paket `MSG_ARM_JOINTS`: mengonversi `a.deg10[0..4]` (satuan `0.1°`) ke derajat float, menghapus flag `g_ikFail`, dan meneruskannya ke `armSetJoints()`.

### `armHome`

- **Lokasi:** [`arm.h#L98-L101`](../firmware/due_robot/arm.h#L98-L101)
- **Tanda tangan:** `static void armHome()`
- **Deskripsi:** Menggerakkan lengan ke pose lipat awal (`ARM_HOME_DEG` dan `ARM_HOME_GRIP_PCT`) serta mereset `g_ikFail`.

### `armFreeze`

- **Lokasi:** [`arm.h#L104-L108`](../firmware/due_robot/arm.h#L104-L108)
- **Tanda tangan:** `static void armFreeze()`
- **Deskripsi:** Menahan posisi lengan saat ini (dipanggil ketika E-Stop aktif). Jika torsi lengan sedang menyala (`g_armTorque`), menyalin posisi aktual `g_servoPos[j]` (yang valid) ke `g_goalRaw[j]` dan mengirimkannya via `armSendGoals()` agar lengan berhenti bergerak namun tetap menahan beban.

### `armSetTorque`

- **Lokasi:** [`arm.h#L111-L125`](../firmware/due_robot/arm.h#L111-L125)
- **Tanda tangan:** `static bool armSetTorque(bool on)`
- **Deskripsi:** Menyalakan atau mematikan torsi seluruh servo lengan secara aman:
  - Saat `on == true`: memanggil `armPollAll()`, memverifikasi seluruh 6 servo menjawab (`g_servoValid[j]`), menyamakan `g_goalRaw` dengan posisi aktual `g_servoPos` (mencegah lengan melompat), mengirim goal, mengatur `AX_REG_TORQUE_LIMIT`, dan mengaktifkan `AX_REG_TORQUE_ENABLE = 1`.
  - Saat `on == false`: mengirim broadcast `AX_REG_TORQUE_ENABLE = 0`.
- **Nilai kembali:** `true` jika berhasil; `false` jika diminta menyala tetapi minimal 1 servo tidak merespons.

### `armOnConfigChanged`

- **Lokasi:** [`arm.h#L127-L132`](../firmware/due_robot/arm.h#L127-L132)
- **Tanda tangan:** `static void armOnConfigChanged()`
- **Deskripsi:** Dipanggil saat konfigurasi runtime berubah. Jika torsi lengan sedang aktif, segera memperbarui `AX_REG_TORQUE_LIMIT` dan mengirim ulang goal agar `arm_speed_pct` baru langsung berlaku.

### `ensureReg` *(aktif bila `DXL_AUTO_EEPROM == 1`)*

- **Lokasi:** [`arm.h#L136-L140`](../firmware/due_robot/arm.h#L136-L140)
- **Tanda tangan:** `static void ensureReg(uint8_t id, uint8_t addr, uint8_t val)`
- **Deskripsi:** Membaca 1 byte register `addr` pada servo `id` dan hanya menulisnya (`write8Ack`) jika nilainya berbeda dari `val` untuk menghemat umur tulis EEPROM servo.

### `armInit`

- **Lokasi:** [`arm.h#L143-L158`](../firmware/due_robot/arm.h#L143-L158)
- **Tanda tangan:** `static void armInit()`
- **Deskripsi:** Memulai serial Dynamixel (`DXL_BAUD`), menginisialisasi `g_ax`, mereset state 6 servo (`g_goalRaw = 512`), mengonfigurasi EEPROM `Return Delay` & `Status Return Level = 1` (hanya balas instruksi READ) bila `DXL_AUTO_EEPROM` aktif, memastikan torsi awal mati, lalu memanggil `armPollAll()`.

---

## 8. `due_robot.ino` — Orkestrasi Utama, Link, Tombol, Relay & Loop

Berkas [`firmware/due_robot/due_robot.ino`](../firmware/due_robot/due_robot.ino) adalah entry point sketch Arduino Due yang menghubungkan komunikasi serial Jetson, tombol fisik, relay daya, roda, dan lengan.

### `physEstop`

- **Lokasi:** [`due_robot.ino#L31-L37`](../firmware/due_robot/due_robot.ino#L31-L37)
- **Tanda tangan:** `bool physEstop()`
- **Deskripsi:** Membaca kondisi tombol E-Stop fisik (`PIN_ESTOP`) jika `ESTOP_ENABLED` bernilai `1`; mengembalikan `false` jika `ESTOP_ENABLED == 0`.
- **Nilai kembali:** `true` saat tombol E-Stop fisik sedang ditekan.

### `pollButtons`

- **Lokasi:** [`due_robot.ino#L39-L50`](../firmware/due_robot/due_robot.ino#L39-L50)
- **Tanda tangan:** `void pollButtons(uint32_t now)`
- **Deskripsi:** Membaca tombol fisik `PIN_BTN_START` (pin 40) dan `PIN_BTN_STOP` (pin 41). Menggunakan mekanisme *arming* (`g_startArmed` / `g_stopArmed` baru aktif setelah tombol pernah terbaca dilepas) untuk menghindari pemicuan palsu saat boot. Saat ditekan, menahan durasi flag telemetri selama `250 ms` (`g_btnStartHoldUntilMs` / `g_btnStopHoldUntilMs`) agar selalu terbaca oleh Jetson; penekanan `PIN_BTN_STOP` juga langsung memanggil `wheelsStopAll()` di sisi Due.
- **Parameter:** `now`: Waktu saat ini dari `millis()`.

### `sendFrame`

- **Lokasi:** [`due_robot.ino#L52-L68`](../firmware/due_robot/due_robot.ino#L52-L68)
- **Tanda tangan:** `void sendFrame(uint8_t type, const void* payload, uint8_t len)`
- **Deskripsi:** Meng-encode paket menggunakan `protoEncode()` lalu mengirimkannya ke Jetson/PC. Pada Arduino Due (`LINK_HAS_ALT_USB == 1`), otomatis mengirim lewat Programming Port (`Serial`) bila paket terakhir masuk dari sana (`g_useAltSerial == true`) atau jika Native USB (`SerialUSB`) belum tersambung; selain itu menggunakan `LINK_SERIAL`.

### `relaysSet`

- **Lokasi:** [`due_robot.ino#L70-L75`](../firmware/due_robot/due_robot.ino#L70-L75)
- **Tanda tangan:** `void relaysSet(bool on)`
- **Deskripsi:** Menyalakan (`RELAY_ON_LEVEL`) atau mematikan (`RELAY_OFF_LEVEL`) seluruh 8 pin relay daya motor/aktuator (`RELAY_PINS[0..7]`).

### `relaysInit`

- **Lokasi:** [`due_robot.ino#L77-L82`](../firmware/due_robot/due_robot.ino#L77-L82)
- **Tanda tangan:** `void relaysInit()`
- **Deskripsi:** Mengonfigurasi seluruh 8 pin relay sebagai `OUTPUT` dan menyalakannya (`RELAY_ON_LEVEL`). Dipanggil di `setup()` setelah PWM motor dipastikan nol.

### `setEstop`

- **Lokasi:** [`due_robot.ino#L84-L94`](../firmware/due_robot/due_robot.ino#L84-L94)
- **Tanda tangan:** `void setEstop(bool on)`
- **Deskripsi:** Mengaktifkan atau melepas status *latched* E-Stop (`g_estop`):
  - Saat `on == true`: menyetel `g_estop = true`, menghentikan roda (`wheelsStopAll()`), menahan posisi lengan (`armFreeze()`), dan memutus daya relay (`relaysSet(false)`).
  - Saat `on == false`: hanya melepas `g_estop` dan menyalakan relay kembali bila tombol fisik tidak sedang ditekan (`!physEstop()`).

### `applyConfig`

- **Lokasi:** [`due_robot.ino#L96-L106`](../firmware/due_robot/due_robot.ino#L96-L106)
- **Tanda tangan:** `void applyConfig(const RuntimeConfig& in)`
- **Deskripsi:** Menyalin konfigurasi masuk `in`, menyaringnya dengan `cfgSanitize()`. Jika tidak ditolak (`st != 2`), menerapkan ke `g_cfg`, menandai `g_cfgFromJetson = true`, serta memberi tahu subsistem roda (`wheelsOnConfigChanged()`) dan lengan (`armOnConfigChanged()`). Selalu membalas Jetson dengan paket `MSG_CONFIG_ACK` berisi status `st` (`0`, `1`, atau `2`).

### `handleFrame`

- **Lokasi:** [`due_robot.ino#L108-L154`](../firmware/due_robot/due_robot.ino#L108-L154)
- **Tanda tangan:** `void handleFrame(uint8_t type, const uint8_t* p, uint8_t len)`
- **Deskripsi:** Memperbarui timestamp link `g_lastRxMs = millis()` dan mendispatch frame valid dari Jetson sesuai `type` serta memeriksa panjang payload dan kondisi `!g_estop`:
  - `MSG_CMD_VEL` → `wheelsSetVelocity()` (jika `!g_estop`)
  - `MSG_ARM_TARGET` → `armSetCartesian()` (jika `!g_estop`)
  - `MSG_ARM_JOINTS` → `armSetJointsCmd()` (jika `!g_estop`)
  - `MSG_CONFIG` → `applyConfig()` (tetap diizinkan saat E-Stop)
  - `MSG_WHEEL_TEST` → `wheelsStartTest()` (jika `!g_estop`)
  - `MSG_ESTOP` → `setEstop()`
  - `MSG_ARM_TORQUE` → `armSetTorque()` (jika `!g_estop`)
  - `MSG_ARM_HOME` → `armHome()` (jika `!g_estop`)
  - `MSG_HEARTBEAT` → cukup memperbarui `g_lastRxMs`.

### `linkPoll`

- **Lokasi:** [`due_robot.ino#L156-L173`](../firmware/due_robot/due_robot.ino#L156-L173)
- **Tanda tangan:** `void linkPoll()`
- **Deskripsi:** Membaca semua byte yang tersedia pada `LINK_SERIAL` (via `g_parser`) dan pada Arduino Due juga membaca Programming Port `Serial` (via `g_parserAlt`). Setiap frame lengkap langsung dikirim ke `handleFrame()` dan memilih port aktif (`g_useAltSerial`).

### `buildFlags`

- **Lokasi:** [`due_robot.ino#L175-L189`](../firmware/due_robot/due_robot.ino#L175-L189)
- **Tanda tangan:** `uint16_t buildFlags()`
- **Deskripsi:** Merakit bitmask status 16-bit (`FLAG_*`) dari seluruh kondisi sistem: `FLAG_ESTOP`, `FLAG_WATCHDOG`, `FLAG_IK_FAIL`, `FLAG_ARM_TORQUE`, `FLAG_TEST_ACTIVE`, `FLAG_PHYS_ESTOP`, `FLAG_CFG_DEFAULT`, `FLAG_ARM_ANY_OK`, `FLAG_BTN_START`, `FLAG_BTN_STOP`, dan `FLAG_ENC_FAULT`.
- **Nilai kembali:** Bitmask flag telemetri (`uint16_t`).

### `sendTelemetry`

- **Lokasi:** [`due_robot.ino#L191-L209`](../firmware/due_robot/due_robot.ino#L191-L209)
- **Tanda tangan:** `void sendTelemetry()`
- **Deskripsi:** Mengisi struct `Telemetry` dengan `millis()`, `wheelTicks(i)`, RPM roda (`omega * 60 / 2π`), odometri, data 6 servo (`pos`, `load`, `temp`, `comm_err`, `hw_err`), dan `buildFlags()`, lalu mengirimkannya ke Jetson sebagai paket `MSG_TELEMETRY`.

### `setup`

- **Lokasi:** [`due_robot.ino#L211-L228`](../firmware/due_robot/due_robot.ino#L211-L228)
- **Tanda tangan:** `void setup()`
- **Deskripsi:** Inisialisasi satu kali saat Arduino Due menyala: mengatur pin LED, E-Stop (bila aktif), tombol START/STOP (`INPUT_PULLUP`), memulai serial komunikasi (`LINK_SERIAL` dan `Serial`), memuat `cfgDefaults()`, menginisialisasi roda (`wheelsInit()`), menyalakan relay (`relaysInit()`), menginisialisasi lengan (`armInit()`), dan mencatat waktu awal PID & RX.

### `loop`

- **Lokasi:** [`due_robot.ino#L230-L272`](../firmware/due_robot/due_robot.ino#L230-L272)
- **Tanda tangan:** `void loop()`
- **Deskripsi:** Siklus eksekusi utama non-blocking Arduino Due:
  1. Memanggil `linkPoll()` untuk membaca paket masuk.
  2. Memeriksa E-Stop fisik (`physEstop()`) dan menguncinya (`setEstop(true)`).
  3. Menjalankan `wheelsStep(dt, g_estop)` setiap `PID_PERIOD_US` (100 Hz; `dt` dibatasi maksimal `0.05 s`).
  4. Memanggil `pollButtons(now)`.
  5. Memanggil `armPollOne()` setiap `ARM_POLL_MS` (5 ms).
  6. Memanggil `armSendGoals()` setiap `ARM_REFRESH_MS` (1000 ms) bila torsi lengan ON dan tidak E-Stop.
  7. Memanggil `sendTelemetry()` setiap `TELEMETRY_MS` (50 ms / 20 Hz).
  8. Mengatur indikator `PIN_LED`: menyala solid saat link normal & tidak E-Stop, berkedip cepat (`100 ms`) saat E-Stop, atau berkedip lambat (`500 ms`) saat link terputus/watchdog.
