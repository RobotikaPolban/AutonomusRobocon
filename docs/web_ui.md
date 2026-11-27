# Dokumentasi Fungsi — Antarmuka Web (`jetson/static/index.html`)

Dokumen ini mendokumentasikan seluruh fungsi JavaScript, event handler interaktif, dan format pesan komunikasi yang berada di dalam berkas tunggal [`jetson/static/index.html`](../jetson/static/index.html).

## Daftar Isi

1. [Variabel Global & Utilitas DOM](#1-variabel-global--utilitas-dom)
2. [Koneksi WebSocket & Rendering Status](#2-koneksi-websocket--rendering-status)
3. [Kontrol Gerak Manual & Keselamatan](#3-kontrol-gerak-manual--keselamatan)
4. [Tab Roda, Kecepatan & Penyimpanan Pengaturan](#4-tab-roda-kecepatan--penyimpanan-pengaturan)
5. [Tab Lengan & Tab Otonom](#5-tab-lengan--tab-otonom)
6. [Inisialisasi & Ringkasan Event Handler](#6-inisialisasi--ringkasan-event-handler)

---

## 1. Variabel Global & Utilitas DOM

- **State global ([`index.html#L189`](../jetson/static/index.html#L189)):**
  - `ws`: Instance `WebSocket` aktif ke `/ws`.
  - `settings`: Objek konfigurasi terbaru dari `/api/settings`.
  - `state`: Snapshot terbaru dari server `{link, tele, vision, auto}`.

### `$`

- **Lokasi:** [`index.html#L188`](../jetson/static/index.html#L188)
- **Tanda tangan:** `const $ = s => document.querySelector(s)`
- **Deskripsi:** Singkatan untuk memilih elemen DOM pertama yang cocok dengan selector CSS `s`.

### `setBadge`

- **Lokasi:** [`index.html#L199`](../jetson/static/index.html#L199)
- **Tanda tangan:** `function setBadge(sel, text, cls)`
- **Deskripsi:** Memperbarui teks dan kelas status (`""`, `"ok"`, `"warn"`, `"bad"`) pada elemen lencana (*badge*) di header (server, Due, kamera, link watchdog, lengan, otonom).

### `showMsg`

- **Lokasi:** [`index.html#L255`](../jetson/static/index.html#L255)
- **Tanda tangan:** `function showMsg(sel, text, cls)`
- **Deskripsi:** Menampilkan pesan umpan balik berwarna (`ok`, `warn`, atau `bad`) pada elemen kotak pesan `sel` (seperti `#wheelMsg`, `#speedMsg`, `#autoMsg`, `#armIk`).

---

## 2. Koneksi WebSocket & Rendering Status

### `connect`

- **Lokasi:** [`index.html#L192-L197`](../jetson/static/index.html#L192-L197)
- **Tanda tangan:** `function connect()`
- **Deskripsi:** Membuka koneksi `WebSocket` ke `ws://<host>/ws` (atau `wss://` pada HTTPS):
  - `onopen`: Mengubah badge `#bWs` menjadi `"server: terhubung"` (`ok`).
  - `onclose`: Mengubah badge `#bWs` menjadi `"server: putus"` (`bad`) lalu menjadwalkan penyambungan ulang otomatis setelah `1000 ms`.
  - `onmessage`: Mem-parsing JSON snapshot ke `state` dan memanggil `render()`.

### `send`

- **Lokasi:** [`index.html#L198`](../jetson/static/index.html#L198)
- **Tanda tangan:** `function send(o)`
- **Deskripsi:** Mengirim objek JavaScript `o` sebagai string JSON lewat WebSocket jika koneksi terbuka (`ws.readyState === 1`).

### `render`

- **Lokasi:** [`index.html#L202-L254`](../jetson/static/index.html#L202-L254)
- **Tanda tangan:** `function render()`
- **Deskripsi:** Memperbarui seluruh tampilan UI setiap kali snapshot diterima (10 Hz):
  - **Header Badges:** Status Due (`#bDue`), kamera (`#bCam`), watchdog link (`#bWd`), torsi/deteksi lengan (`#bArm`), tahap otonom (`#bAuto`), serta lencana peringatan `#bEnc` (muncul otomatis bersama kotak `#encFaultMsg` saat `f.enc_fault` aktif).
  - **Panel Otonom:** Tahap (`#aState`), durasi (`#aTime`), target lengan (`#aArm`), status tombol fisik pin 40/41 (`#aBtn`), dan kotak detail (`#aDetail`).
  - **Tombol E-Stop:** Menyesuaikan kelas visual `.on` dan label berdasarkan `f.phys_estop` / `f.estop`.
  - **Stream Video & Metrik Visi:** Menghubungkan `<img id="video">` ke `/video` saat `V.ready` (dan melepas `src` saat tidak siap), lalu menampilkan status deteksi, confidence, jarak, offset X, yaw, FPS, dan odometri robot (`x`, `y`, `θ`).
  - **Tabel Roda & Servo Live:** Memperbarui kolom `ticks` & `rpm` pada `#wheelTable` (mengikuti indeks logis normal atau dipetakan balik ke kanal fisik saat `#rawTest` aktif), membangun/memperbarui 6 baris status servo (ID, sudut, beban, suhu, status OK/ERROR HW/tidak menjawab) di `#servoTable`, serta memunculkan pesan error di `#armIk` bila flag `f.ik_fail` aktif.

---

## 3. Kontrol Gerak Manual & Keselamatan

Konstanta pemetaan tombol `keyMap`: `w:[1,0,0]`, `s:[-1,0,0]`, `a:[0,1,0]`, `d:[0,-1,0]`, `q:[0,0,1]`, `e:[0,0,-1]`. Himpunan tombol aktif disimpan pada `keys = new Set()`.

### `velTick`

- **Lokasi:** [`index.html#L271-L278`](../jetson/static/index.html#L271-L278)
- **Tanda tangan:** `function velTick()` *(dijalankan via `setInterval(velTick, 50)` — 20 Hz)*
- **Deskripsi:** Menjumlahkan vektor arah dari seluruh tombol yang sedang ditahan di `keys`, membatasi masing-masing komponen ke `[-1, 1]`, membaca persentase skala `#scale`, mengirim `{t:'vel', vx, vy, wz, scale: sc}` bila ada tombol ditekan, dan memperbarui teks `#cmdTxt`.

### `release`

- **Lokasi:** [`index.html#L280`](../jetson/static/index.html#L280)
- **Tanda tangan:** `function release()`
- **Deskripsi:** Mengosongkan `keys`, mengirim `{t:'stop'}` ke server, dan menghapus kelas `.held` dari semua tombol pad kontrol. Otomatis dipanggil saat jendela kehilangan fokus (`blur`) atau tab disembunyikan (`visibilitychange`).

---

## 4. Tab Roda, Kecepatan & Penyimpanan Pengaturan

### `buildWheelTable`

- **Lokasi:** [`index.html#L297-L316`](../jetson/static/index.html#L297-L316)
- **Tanda tangan:** `function buildWheelTable()`
- **Deskripsi:** Membangun 4 baris tabel konfigurasi roda (`FL`, `FR`, `RL`, `RR`) dengan dropdown `Kanal fisik (0..3)`, checkbox `Inv. motor`, checkbox `Inv. encoder`, tombol uji tahan (`◀ Mundur` / `Maju ▶`), serta sel live `Ticks` & `RPM`.
- **Helper internal per tombol tes:**
  - `go()` ([`index.html#L311`](../jetson/static/index.html#L311)): Mengirim `{t:'test', wheel, dir, raw}` setiap `100 ms` selama tombol ditahan (menjaga timeout 300 ms di Due).
  - `stop()` ([`index.html#L312`](../jetson/static/index.html#L312)): Menghentikan interval saat `pointerup`/`pointercancel` dan mengirim `{t:'test', ..., dir: 0}`.

### `buildSpeedForm`

- **Lokasi:** [`index.html#L342-L346`](../jetson/static/index.html#L342-L346)
- **Tanda tangan:** `function buildSpeedForm()`
- **Deskripsi:** Merender seluruh slider pengaturan dari daftar `FIELDS` (kecepatan maks, percepatan, `approach_scale`, `test_pwm`, PID `kp/ki/kd`, kecepatan & torque limit servo lengan) dan mengikat tampilan angka live saat slider digeser.

### `saveSettings`

- **Lokasi:** [`index.html#L356-L370`](../jetson/static/index.html#L356-L370)
- **Tanda tangan:** `async function saveSettings(body, msgSel)`
- **Deskripsi:** Mengirim perubahan parsial `body` ke `POST /api/settings`. Jika respons error, menampilkan `j.error` pada `msgSel`. Jika sukses, memperbarui `settings`, memanggil `buildAll()`, lalu setelah `400 ms` memeriksa `state.link.config_ack` untuk memberi tahu pengguna apakah konfigurasi diterima utuh (`0`), dipotong batas mutlak `config.h` (`1`), ditolak (`2`), atau masih menunggu koneksi Due.

---

## 5. Tab Lengan & Tab Otonom

### `buildArm`

- **Lokasi:** [`index.html#L374-L384`](../jetson/static/index.html#L374-L384)
- **Tanda tangan:** `function buildArm()`
- **Deskripsi:** Membangun 5 slider sudut sendi (`-150°..150°`), 1 slider gripper (`0..100%`), serta form input numerik target kartesian (`x`, `z`, `phi`, `yaw`, `roll`, `cgrip`) beserta wadah pesan `#armIk`.
- **Helper internal:**
  - `push()` ([`index.html#L379`](../jetson/static/index.html#L379)): Membaca seluruh slider dan mengirim `{t:'arm_joints', j, grip}` melalui WebSocket dengan *throttling* tiap `100 ms` agar bus servo tidak dibanjiri paket saat slider digeser cepat.

### `buildAutoForm`

- **Lokasi:** [`index.html#L410-L415`](../jetson/static/index.html#L410-L415)
- **Tanda tangan:** `function buildAutoForm()`
- **Deskripsi:** Merender 17 slider parameter otonom & kalibrasi kamera↔bahu lengan dari konstanta `AUTO_FIELDS` (`target_dist_m`, toleransi, `search_wz`, `search_timeout_s`, gain `kp_*`, offset `cam_to_arm_*`, tinggi `grab_z_mm`/`lift_z_mm`, `grab_phi_deg`, `grab_reach_extra_mm`, dan bukaan gripper).

---

## 6. Inisialisasi & Ringkasan Event Handler

### `buildAll`

- **Lokasi:** [`index.html#L425`](../jetson/static/index.html#L425)
- **Tanda tangan:** `function buildAll()`
- **Deskripsi:** Membangun ulang seluruh form berbasis `settings` sekaligus (`buildWheelTable()`, `buildSpeedForm()`, `buildAutoForm()`).

### IIFE Inisialisasi Aplikasi

- **Lokasi:** [`index.html#L426`](../jetson/static/index.html#L426)
- **Deskripsi:** Fungsi async anonim yang langsung berjalan saat halaman dimuat: mengambil konfigurasi awal dari `GET /api/settings`, memanggil `buildAll()` dan `buildArm()`, lalu membuka koneksi WebSocket dengan `connect()`.

### Daftar Event Handler Interaktif

| Target / Event | Lokasi | Aksi yang Dilakukan |
| :--- | :--- | :--- |
| `#estop.onclick` | [`index.html#L258`](../jetson/static/index.html#L258) | Toggle E-Stop: mengirim `{t:'estop', v: 0}` bila aktif, atau `v: 1` bila tidak aktif. |
| `#tabs.onclick` | [`index.html#L261-L265`](../jetson/static/index.html#L261-L265) | Berpindah tab aktif (`drive`, `auto`, `wheels`, `speed`, `arm`). |
| `#scale.oninput` | [`index.html#L270`](../jetson/static/index.html#L270) | Memperbarui label persentase skala kecepatan (`#scaleV`). |
| `#pad .btn` (`pointerdown/up/cancel`) | [`index.html#L281-L285`](../jetson/static/index.html#L281-L285) | Menambah/menghapus tombol arah pada `keys` dengan pointer capture; mengirim `{t:'stop'}` saat semua tombol dilepas. |
| `window` (`keydown`, `keyup`, `blur`) & `document` (`visibilitychange`) | [`index.html#L286-L293`](../jetson/static/index.html#L286-L293) | Menangani kontrol keyboard `W A S D Q E`, `Space` untuk E-Stop instan (diabaikan saat mengetik pada input teks/angka), serta memanggil `release()` saat tab/jendela kehilangan fokus. |
| `#saveWheels.onclick` | [`index.html#L317-L325`](../jetson/static/index.html#L317-L325) | Memvalidasi keunikan 4 kanal fisik (`new Set(map).size === 4`) lalu mengirim `wheels` lewat `saveSettings()`. |
| `#saveSpeed.onclick` | [`index.html#L347-L351`](../jetson/static/index.html#L347-L351) | Mengumpulkan nilai slider `speed`, `pid`, dan `arm` lalu memanggil `saveSettings()`. |
| `#resetSettings.onclick` | [`index.html#L352-L355`](../jetson/static/index.html#L352-L355) | Meminta konfirmasi pengguna, memanggil `POST /api/settings/reset`, lalu me-render ulang semua form via `buildAll()`. |
| `#sendCart.onclick` | [`index.html#L385`](../jetson/static/index.html#L385) | Mengirim perintah target kartesian `{t:'arm_target', x, z, phi, yaw, roll, grip}`. |
| `#torqueOn` / `#torqueOff` / `#armHome` | [`index.html#L386-L388`](../jetson/static/index.html#L386-L388) | Mengirim `{t:'arm_torque', v:1}`, `{t:'arm_torque', v:0}`, atau `{t:'arm_home'}`. |
| `#autoStart` / `#autoStop` | [`index.html#L416-L417`](../jetson/static/index.html#L416-L417) | Mengirim `{t:'auto_start'}` atau `{t:'auto_stop'}`. |
| `#saveAuto.onclick` | [`index.html#L418-L422`](../jetson/static/index.html#L418-L422) | Mengumpulkan 17 slider `autonomy` dan menyimpannya melalui `saveSettings()`. |
