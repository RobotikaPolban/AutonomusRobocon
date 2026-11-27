#pragma once
// =====================================================================
//  config.h  -  SEMUA PIN, GEOMETRI, DAN BATAS MUTLAK ADA DI SINI
//  Ubah angka di file ini, upload ulang ke Due. Logika tidak perlu disentuh.
// =====================================================================
#include <Arduino.h>
#include <stdint.h>

// ---------------------------------------------------------------------
// 1. LINK KE JETSON
// ---------------------------------------------------------------------
#if defined(ARDUINO_SAM_DUE) || defined(__SAM3X8E__)
  #define LINK_SERIAL      SerialUSB   // Native USB port Due (Programming Port 'Serial' juga aktif otomatis)
  #define LINK_HAS_ALT_USB 1
#else
  #define LINK_SERIAL      Serial      // Fallback untuk board selain Due / kompilasi di PC
  #define LINK_HAS_ALT_USB 0
#endif
#define LINK_BAUD          115200      // baudrate Programming Port (diabaikan oleh SerialUSB)
#define WATCHDOG_MS        200         // tidak ada CMD_VEL selama ini -> roda berhenti
#define TEST_TIMEOUT_MS    300         // tes roda berhenti sendiri bila tombol tidak ditekan lagi

// ---------------------------------------------------------------------
// 2. PIN RODA  (sesuai skematik PCB: M1..M4 -> kanal fisik 0..3)
//    Cytron mode PWM_DIR: pin PWM -> input PWM driver, pin DIR -> input DIR
//    Di skematik hanya ada 1 jalur encoder per motor (EC_M1..EC_M4),
//    sehingga ENC_B diset 255 (mode single-channel).
// ---------------------------------------------------------------------
// Kanal fisik 0 = M1 di skematik
#define PIN_M0_PWM   7     // M1_PWM (PWM7)
#define PIN_M0_DIR   36    // M1_DIR
#define PIN_M0_ENC_A 3     // EC_M2  (ditukar dgn M1 sesuai jalur encoder fisik)
#define PIN_M0_ENC_B 255   // 255 = hanya 1 jalur encoder per motor

// Kanal fisik 1 = M2 di skematik
#define PIN_M1_PWM   6     // M2_PWM (PWM6)
#define PIN_M1_DIR   35    // M2_DIR
#define PIN_M1_ENC_A 2     // EC_M1  (ditukar dgn M0 sesuai jalur encoder fisik)
#define PIN_M1_ENC_B 255

// Kanal fisik 2 = M3 di skematik
#define PIN_M2_PWM   5     // M3_PWM (PWM5)
#define PIN_M2_DIR   34    // M3_DIR
#define PIN_M2_ENC_A 19    // EC_M3  (INT4/RX1)
#define PIN_M2_ENC_B 255

// Kanal fisik 3 = M4 di skematik
#define PIN_M3_PWM   4     // M4_PWM (PWM4)
#define PIN_M3_DIR   33    // M4_DIR
#define PIN_M3_ENC_A 18    // EC_M4  (INT5/TX1)
#define PIN_M3_ENC_B 255

#define CYTRON_MODE      PWM_DIR       // PWM_DIR atau PWM_PWM (lihat model driver)
#define ENC_INPUT_MODE   INPUT_PULLUP  // INPUT jika encoder sudah punya pull-up sendiri

// ---------------------------------------------------------------------
// 3. PIN TOMBOL, STEPPER & RELAY (sesuai skematik PCB)
// ---------------------------------------------------------------------
#define PIN_LED            13          // LED/PWM13
#define ESTOP_ENABLED      0           // 1 = pakai tombol fisik BUTTON_EMERG (pin 42), 0 = hanya dari Web UI
#define PIN_ESTOP          42          // BUTTON_EMERG (pin 42)
#define ESTOP_ACTIVE_LEVEL LOW         // tombol ditekan -> pin berlevel ini (INPUT_PULLUP)

#define PIN_BTN_STOP       41          // BUTTON_STOP (menghentikan mode otonom & roda)
#define PIN_BTN_START      40          // BUTTON_START (memulai mode otonom)
#define BTN_ACTIVE_LEVEL   LOW         // level saat tombol START/STOP ditekan (INPUT_PULLUP)

#define PIN_STEP_STEP      39          // STEP_STEP
#define PIN_STEP_DIR       38          // STEP_DIR

// Relay daya motor/aktuator (RELAY1: pin 25..28, RELAY2: pin 29..32)
// Menyala otomatis saat robot aktif, dan mati saat E-Stop aktif.
#define RELAY_ON_LEVEL     HIGH        // HIGH = Relay ON (ubah ke LOW jika modul relay Active-LOW)
#define RELAY_OFF_LEVEL    (RELAY_ON_LEVEL == HIGH ? LOW : HIGH)

#define PIN_RELAY1_IN1     28          // RELAY1_IN1
#define PIN_RELAY1_IN2     27          // RELAY1_IN2
#define PIN_RELAY1_IN3     26          // RELAY1_IN3
#define PIN_RELAY1_IN4     25          // RELAY1_IN4

#define PIN_RELAY2_IN1     32          // RELAY2_IN1
#define PIN_RELAY2_IN2     31          // RELAY2_IN2
#define PIN_RELAY2_IN3     30          // RELAY2_IN3
#define PIN_RELAY2_IN4     29          // RELAY2_IN4

#define NUM_RELAY_PINS     8
static const uint8_t RELAY_PINS[NUM_RELAY_PINS] = {
  PIN_RELAY1_IN1, PIN_RELAY1_IN2, PIN_RELAY1_IN3, PIN_RELAY1_IN4,
  PIN_RELAY2_IN1, PIN_RELAY2_IN2, PIN_RELAY2_IN3, PIN_RELAY2_IN4
};

// ---------------------------------------------------------------------
// 4. DYNAMIXEL AX-18A (protokol 1.0, half-duplex lewat buffer + pin DIR)
//    Catatan: Pin 18/19 (Serial1) dipakai EC_M4 & EC_M3 di skematik,
//    jadi Dynamixel memakai Serial2 (MEGA_TX2=16, MEGA_RX2=17) atau
//    Serial3 (MEGA_TX3=14, MEGA_RX3=15), dan pin arah buffer memakai
//    DATA_CONTROL (pin 22).
// ---------------------------------------------------------------------
#if defined(ARDUINO_SAM_DUE) || defined(__SAM3X8E__) || defined(HAVE_HWSERIAL2) || !defined(ARDUINO)
  #define DXL_SERIAL       Serial2     // Serial2 = TX2 (16) / RX2 (17). Ganti ke Serial3 (14/15) bila perlu
#elif defined(HAVE_HWSERIAL1)
  #define DXL_SERIAL       Serial1
#else
  #define DXL_SERIAL       Serial
#endif
#define DXL_BAUD           1000000
#define PIN_DXL_DIR        22          // DATA_CONTROL (pin 22 di skematik)
#define DXL_DIR_TX_LEVEL   HIGH        // level pin DIR saat Due MENGIRIM
#define DXL_ECHO_DRAIN     1           // 1 = buang echo TX dari buffer RX (aman bila ragu)
#define DXL_TIMEOUT_US     3000        // timeout tunggu balasan servo
#define DXL_AUTO_EEPROM    1           // 1 = set Status Return Level & Return Delay (hanya ditulis bila beda)
#define DXL_RETURN_DELAY   20          // Return Delay Time (x2 us)

#define ARM_NUM_SERVOS     6
// Urutan sendi: 0 yaw dasar, 1 bahu, 2 siku, 3 pitch pergelangan, 4 roll pergelangan, 5 gripper
static const uint8_t ARM_SERVO_ID[ARM_NUM_SERVOS] = {1, 2, 3, 4, 5, 6};

// Sudut servo (0..300 derajat) saat sudut sendi = 0
static const float ARM_ZERO_DEG[ARM_NUM_SERVOS] = {150, 150, 150, 150, 150, 150};
// Arah putar: +1 / -1 (balik bila servo berputar berlawanan dengan konvensi IK)
static const float ARM_SIGN[ARM_NUM_SERVOS]     = {1, 1, 1, 1, 1, 1};

// Batas sendi dalam derajat (ruang sendi, sudah dikurangi ZERO). WAJIB diisi sesuai mekanik!
static const float ARM_JOINT_MIN_DEG[5] = {-90, -10, -150, -100, -150};
static const float ARM_JOINT_MAX_DEG[5] = { 90, 100,    0,  100,  150};

// Gripper: sudut servo (0..300) saat terbuka / tertutup
#define ARM_GRIP_OPEN_DEG   200.0f
#define ARM_GRIP_CLOSE_DEG  120.0f

// Pose home (derajat sendi 0..4) dan gripper (%). WAJIB disesuaikan dengan posisi lipat lengan.
static const float ARM_HOME_DEG[5] = {0, 90, -150, 60, 0};
#define ARM_HOME_GRIP_PCT   0

// Panjang link untuk IK planar (mm). Bahu = titik putar sendi 1, ujung = titik jepit gripper.
#define ARM_L1_MM  150.0f   // bahu -> siku
#define ARM_L2_MM  150.0f   // siku -> pergelangan
#define ARM_L3_MM  120.0f   // pergelangan -> ujung gripper
#define ARM_ELBOW_UP 1      // 1 = siku di atas garis bahu-pergelangan

// Konvensi IK: sudut bahu theta1 diukur dari horizontal (0 = lurus ke depan, 90 = tegak ke atas),
// siku theta2 dan pergelangan theta3 RELATIF terhadap link sebelumnya (positif = berlawanan arah jarum jam
// bila dilihat dari samping, dengan depan robot di kanan).

// ---------------------------------------------------------------------
// 5. GEOMETRI & ENCODER RODA
// ---------------------------------------------------------------------
#define WHEEL_RADIUS_M     0.0500f   // jari-jari roda
#define WHEEL_LX_M         0.1500f   // setengah jarak sumbu depan-belakang
#define WHEEL_LY_M         0.1500f   // setengah jarak roda kiri-kanan
#define ENC_PPR            11.0f     // pulsa per putaran poros motor, per kanal
#define GEAR_RATIO         30.0f     // rasio gearbox
#define WHEEL_MAX_OMEGA    20.0f     // rad/s roda saat PWM penuh tanpa beban (untuk feed-forward)
#define PWM_LIMIT          255       // batas PWM keluaran (maks 255)

// ---------------------------------------------------------------------
// 6. BATAS MUTLAK (hard limit) - Due SELALU memotong nilai dari UI/Jetson ke angka ini
// ---------------------------------------------------------------------
#define HARD_MAX_VX            1.0f   // m/s
#define HARD_MAX_VY            1.0f   // m/s
#define HARD_MAX_WZ            3.0f   // rad/s
#define HARD_MAX_ACCEL_LIN     3.0f   // m/s^2
#define HARD_MAX_ACCEL_ANG     8.0f   // rad/s^2
#define HARD_MAX_TEST_PWM      100    // PWM maksimum mode tes roda
#define HARD_MAX_ARM_SPEED_PCT 60     // % kecepatan servo (Moving Speed)
#define HARD_MAX_ARM_TORQUE_PCT 80    // % Torque Limit servo

// ---------------------------------------------------------------------
// 7. NILAI AWAL (dipakai sampai Jetson mengirim konfigurasi)
// ---------------------------------------------------------------------
#define DEFAULT_INVERT_MOTOR  0x0C   // bit i = roda logis i (0 FL, 1 FR, 2 RL, 3 RR); RL & RR diinversi
#define DEFAULT_INVERT_ENC    0x00   // otomatis mengikuti arah logis pada encoder 1-kanal (ENC_B = 255)
#define DEFAULT_MAP           {0, 3, 1, 2}   // roda logis (FL, FR, RL, RR) -> kanal fisik
#define DEFAULT_KP            5.0f
#define DEFAULT_KI            15.0f
#define DEFAULT_KD            0.0f
#define DEFAULT_MAX_VX        0.3f
#define DEFAULT_MAX_VY        0.3f
#define DEFAULT_MAX_WZ        1.0f
#define DEFAULT_ACCEL_LIN     1.0f
#define DEFAULT_ACCEL_ANG     3.0f
#define DEFAULT_TEST_PWM      50
#define DEFAULT_ARM_SPEED_PCT 20
#define DEFAULT_ARM_TORQUE_PCT 50

// ---------------------------------------------------------------------
// 8. PENJADWALAN
// ---------------------------------------------------------------------
#define PID_PERIOD_US      10000    // 100 Hz
#define TELEMETRY_MS       50       // 20 Hz
#define ARM_POLL_MS        5        // baca 1 servo tiap 5 ms (6 servo -> ~30 ms per putaran)
#define ARM_REFRESH_MS     1000     // kirim ulang goal servo berkala
