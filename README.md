# Balancing Robot

Robot penyeimbang roda dua dengan dua mikrokontroler. **STM32F411** menjalankan loop
keseimbangan secara real-time, dan **ESP32-C3** menampilkan data di layar dan web
dashboard. Balancing tidak bergantung pada ESP32 maupun Wi-Fi.

```text
 IMU ── I2C ──┐                                   ┌── SPI ── ST7789 240x240
 Encoder ─────┤                                   │
 Potensiometer┤── STM32F411 ────── UART ────────── ESP32-C3 ── Wi-Fi hotspot ── Ponsel
 Tombol ARM ──┤        │
 Baterai ─────┘        └── HW-627 (DRV8833) ── 2x motor N20
```

## Fitur

- Estimasi sudut dengan complementary filter, dibaca 200 Hz.
- PID keseimbangan; Kp, Ki, Kd diatur lewat 3 potensiometer **atau** web dashboard.
- Pembacaan encoder quadrature dengan mode encoder hardware (TIM2 dan TIM4).
- Pemutusan motor otomatis dan ARM hanya lewat tombol fisik.
- Pemantauan tegangan baterai dan watchdog.
- Layar ST7789: status, baterai, suku PID, RPM, sudut.
- Web dashboard dari hotspot ESP32: menampilkan data dan mengubah gain PID.

## Komponen

| Komponen | Keterangan |
|----------|------------|
| STM32F411CEU6 Black Pill (WeAct) | Pengendali utama |
| ESP32-C3 SuperMini Plus (V2) | Layar dan web |
| HW-627 (DRV8833) | Driver 2 motor |
| 2x motor JGA12-N20 + Hall encoder | 300 rpm, rasio 50:1, 7 PPR, roda 24 mm |
| GY-LSM6DS3 | IMU, I2C |
| ST7789 240x240 IPS | Modul tanpa pin CS |
| 3x potensiometer 10 kΩ | Kp, Ki, Kd |
| Tombol tekan (normally open) | ARM |
| 2x 18650 3000 mAh (2S1P) + BMS | Baterai |
| Fuse, saklar, buck 6 V, buck 5 V | Daya motor dan logika |
| Resistor 100 kΩ + 47 kΩ, kapasitor 100 nF | Pembagi tegangan baterai |

## Pengkabelan

Semua GPIO bekerja di **3,3 V**. Satukan semua GND.

### STM32F411

| Pin | Sambungan |
|-----|-----------|
| PA6, PA7 | HW-627 IN1, IN2 (motor kiri, OUT1/OUT2) |
| PB0, PB1 | HW-627 IN3, IN4 (motor kanan, OUT3/OUT4) |
| PB12, PB13 | HW-627 EEP, ULT (opsional, nonaktif secara default) |
| PA0, PA1 | Encoder kiri C1, C2 |
| PB6, PB7 | Encoder kanan C1, C2 |
| PB8, PB9 | IMU SCL, SDA |
| PA2, PA3, PA4 | Kaki tengah potensiometer Kp, Ki, Kd |
| PA5 | Pembagi tegangan baterai |
| PB10 | Tombol ARM ke GND |
| PA9, PA10 | UART TX, RX ke ESP32-C3 |
| PC13 | LED status (onboard) |

- **Encoder:** VCC dari 3V3, bukan dari 6 V motor.
- **IMU:** VCC 3V3, pin CS ke 3V3 (mode I2C), SDO menentukan alamat (0x6A atau 0x6B).
- **Potensiometer:** kedua kaki ujung ke 3V3 dan GND.
- **Pembagi baterai:** VBAT → 100 kΩ → PA5 → 47 kΩ → GND, dengan 100 nF dari PA5 ke GND.
- Jangan sambungkan baterai ke pin berlabel `VB` pada Black Pill (itu untuk baterai RTC).

### ESP32-C3

| GPIO | Sambungan |
|------|-----------|
| 20 (RX) | STM32 PA9 |
| 21 (TX) | STM32 PA10 |
| 4 | ST7789 SCL |
| 6 | ST7789 SDA |
| 10 | ST7789 RES |
| 3 | ST7789 DC |
| 1 | ST7789 BLK |

### Daya

```text
2S1P 18650 → BMS → Fuse → Saklar utama
    ├── Pembagi tegangan → PA5
    ├── Buck 6 V → Saklar motor → HW-627
    └── Buck 5 V → STM32 dan ESP32-C3
```

Jangan menyatukan keluaran buck 6 V dan 5 V. Sebelum mencolok USB saat baterai menyala,
baca bagian jalur 5 V di [docs/hardware_guide.md](docs/hardware_guide.md).

## Struktur proyek

```text
├── STM32_Balancing/          sketch STM32
│   ├── STM32_Balancing.ino   setup, loop, perintah Serial
│   ├── config.h              pin dan seluruh parameter
│   ├── MotorControl.h        PWM motor
│   ├── Sensors.h             IMU, encoder, baterai
│   ├── BalanceControl.h      filter sudut dan PID
│   ├── Safety.h              ARM, pemutusan motor
│   ├── Communication.h       telemetri ke ESP32
│   ├── Storage.h             simpan titik seimbang di flash
│   ├── Watchdog.h            watchdog
│   └── build_opt.h           opsi compile (wajib ada)
├── ESP32C3_Communication/    sketch ESP32-C3
│   ├── ESP32C3_Communication.ino
│   ├── config.h              pin, Wi-Fi, layar
│   ├── Communication.h       terima telemetri
│   ├── Display.h             layar ST7789
│   ├── WiFiWeb.h             hotspot dan web server
│   ├── web_assets_gz.h       halaman web gzip (dibuat otomatis)
│   └── data/                 sumber halaman web (HTML, CSS, JS)
├── preview/                  generator gzip dan preview web
└── docs/                     dokumentasi
```

## Kebutuhan perangkat lunak

- Arduino IDE 2.x.
- Paket board:

  | Paket | Versi | URL Board Manager |
  |-------|-------|-------------------|
  | STM32 MCU based boards | 3.0.0 | `https://github.com/stm32duino/BoardManagerFiles/raw/main/package_stmicroelectronics_index.json` |
  | esp32 (Espressif) | 3.3.2 | `https://espressif.github.io/arduino-esp32/package_esp32_index.json` |

- STM32CubeProgrammer dan ST-Link untuk upload STM32.
- Library untuk sketch ESP32 (lewat Library Manager):

  | Library | Versi |
  |---------|-------|
  | ESP Async WebServer (ESP32Async) | 3.12.1 |
  | Async TCP (ESP32Async) | 3.6.1 |
  | Adafruit GFX Library | 1.12.3 |
  | Adafruit ST7735 and ST7789 Library | 1.12.0 |
  | Adafruit BusIO | dependensi Adafruit |

  Sketch STM32 hanya memakai library bawaan core.
- Node.js (hanya bila mengubah halaman web).

## Compile dan upload

### STM32 (`STM32_Balancing/STM32_Balancing.ino`)

| Pengaturan | Nilai |
|------------|-------|
| Board | Generic STM32F4 series |
| Board part number | BlackPill F411CE |
| USB support | CDC (generic 'Serial' supersede U(S)ART) |
| Upload method | STM32CubeProgrammer (SWD) |

ST-Link cukup memakai SWDIO, SWCLK, dan GND. Matikan saklar motor saat upload.

### ESP32-C3 (`ESP32C3_Communication/ESP32C3_Communication.ino`)

| Pengaturan | Nilai |
|------------|-------|
| Board | ESP32C3 Dev Module |
| USB CDC On Boot | **Enabled** |

Kedua sketch harus memakai versi protokol UART yang sama, jadi upload keduanya setelah
protokol berubah.

## Pemakaian

### Menyalakan motor (ARM)

1. Nyalakan robot dan biarkan diam sekitar 1 detik (kalibrasi gyro).
2. Pegang robot tegak (miring maksimal 20°).
3. Tahan tombol ARM sekitar 0,3 detik. LED menyala terus.

| LED STM32 | Arti |
|-----------|------|
| Menyala terus | ARMED |
| Kedip lambat | DISARMED |
| Kedip cepat | TRIPPED (dimatikan safety) |
| Kedip sangat cepat | Inisialisasi PWM gagal |

### Perintah Serial STM32

Serial Monitor 115200 dengan line ending *Newline*.

| Perintah | Fungsi |
|----------|--------|
| `HELP` | Daftar perintah |
| `?` | Status keseluruhan |
| `X` / `DISARM` | Matikan motor |
| `S`, `L <%>`, `R <%>`, `B <%>`, `BRAKE` | Kendali motor manual (saat ARMED) |
| `SCAN`, `IMU`, `STREAM`, `CAL`, `STATS`, `REINIT` | IMU |
| `ENC`, `ENCS`, `ENCZERO` | Encoder |
| `SAFE` | Status safety dan filter |
| `PID`, `PIDS`, `SP <derajat>` | PID dan titik seimbang (`SP` disimpan di flash) |
| `BAT` | Tegangan baterai |
| `UART` | Status telemetri dan perintah dari web |
| `PIDSRC`, `PIDSRC POT` | Lihat sumber gain; paksa kembali ke potensiometer |
| `HANG` | Sengaja menghentikan program untuk memicu watchdog |

Saat keluaran PID aktif, perintah motor manual ditolak dan `S` mematikan motor.
`SCAN`, `CAL`, dan `REINIT` ditolak saat ARMED.

**Titik seimbang tersimpan:** nilai dari `SP` ditulis ke sektor flash terakhir saat motor
tidak aktif (program berhenti sekitar 1–2 detik) dan menggantikan `PID_SETPOINT_DEG` pada
boot berikutnya. Ketik `SP 0` untuk mengembalikan ke nol.

### Web dashboard

1. Sambungkan ponsel ke Wi-Fi `BalancingRobot`, password `balancing123`.
2. Buka `http://192.168.4.1`.

Nama dan password diubah di `ESP32C3_Communication/config.h`.

**Ganti password bawaan.** Siapa pun yang tersambung ke hotspot bisa mengubah gain PID,
dan password bawaan tertulis di repositori ini.

### Mengatur PID dari web

1. Tekan **Atur PID dari web**. Potensiometer diabaikan; nilai awal sama dengan gain
   yang sedang dipakai.
2. Isi Kp, Ki, Kd (koma atau titik), lalu **Kirim nilai ke robot**. Angka "aktif" di
   halaman adalah yang dilaporkan robot.
3. **Kembali ke potensiometer** menampilkan dulu nilai pot yang akan dipakai.

Nilai dibatasi `PID_KP_MAX`, `PID_KI_MAX`, `PID_KD_MAX`, berubah bertahap, dan tidak
disimpan (reset STM32 kembali ke potensiometer). Bila Wi-Fi putus, robot tetap memakai
nilai web terakhir. Layar menampilkan `POT` atau `WEB`.

## Konfigurasi penting

Semua ada di `config.h` masing-masing sketch.

| Parameter (STM32) | Default | Keterangan |
|-------------------|---------|------------|
| `BALANCE_OUTPUT_ENABLE` | `0` | `1` = PID menggerakkan motor |
| `MOTOR_L_INVERT`, `MOTOR_R_INVERT` | `0` | Balik arah motor |
| `ENC_L_INVERT`, `ENC_R_INVERT` | `0` | Balik tanda encoder |
| `IMU_ROBOT_*` | identitas | Pemetaan sumbu IMU ke robot |
| `MOTOR_MAX_DUTY_PCT` | `40` | Batas duty motor (%) |
| `PID_KP_MAX`, `PID_KI_MAX`, `PID_KD_MAX` | `20`, `50`, `1` | Gain saat potensiometer maksimum, juga batas web |
| `PID_WEB_CONTROL_ENABLE` | `1` | `0` = web tidak bisa mengubah gain |
| `PID_GAIN_RAMP_S` | `0.5` | Waktu perubahan gain bertahap (detik) |
| `FALL_ANGLE_DEG` | `40` | Sudut jatuh |
| `VBAT_WARN_V`, `VBAT_CUTOFF_V` | `0` (nonaktif) | Isi dengan tegangan pack 2S |
| `USE_DRV_SLEEP_PIN`, `USE_DRV_FAULT_PIN` | `0` | Aktifkan pin EEP dan ULT driver |
| `WDG_TEST_CMD` | `1` | Perintah `HANG` |

## Keselamatan

- Motor nonaktif saat boot.
- ARM hanya lewat tombol fisik. Serial, ESP32, dan web tidak bisa menyalakan motor.
- Dari web hanya sumber dan nilai gain PID yang bisa diubah.
- Motor mati dan terkunci bila miring lebih dari 40°, data IMU basi lebih dari 50 ms,
  atau baterai di bawah cutoff.
- Watchdog mereset STM32 bila program macet.
- **Proteksi baterai di STM32 nonaktif** sampai `VBAT_CUTOFF_V` diisi. BMS tetap wajib.
- Sediakan saklar manual pada jalur motor.

## Mengubah halaman web

Edit file di `ESP32C3_Communication/data/`, lalu jalankan dari folder proyek:

```text
node preview/server.js      # preview di http://localhost:8080/ dengan data tiruan
node preview/gen-gzip.js    # wajib sebelum upload ESP32
```

Preview juga menyediakan `/scenario/armed`, `tripped`, `lowbat`, `nolink`, dan `nodata`.
Jangan mengedit `web_assets_gz.h` secara manual.

## Belum tersedia

- Deteksi encoder macet atau lepas.
- Loop kecepatan atau posisi (PID saat ini hanya memakai sudut).
- Menghentikan atau menjalankan motor dari web.

## Dokumentasi

- [Panduan hardware](docs/hardware_guide.md)
- [Protokol UART](docs/uart_protocol.md)
- [Catatan perencanaan awal](docs/BalancingRobot_Conversation_Notes.md) (arsip; sebagian pin
  sudah berubah, ikuti pinout dan `config.h`)
