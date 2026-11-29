# Panduan Hardware — Balancing Robot

Pengkabelan dan catatan perakitan. Seluruh pin dan parameter firmware ada di `config.h`
masing-masing sketch; bila berbeda dengan dokumen ini, `config.h` yang berlaku.

## 1. STM32F411CEU6 Black Pill (WeAct)

| Pin | Fungsi | Tujuan | Periferal |
|-----|--------|--------|-----------|
| PA6 | DRV_BIN1 (motor kanan) | HW-627 IN1 | TIM3_CH1 |
| PA7 | DRV_BIN2 (motor kanan) | HW-627 IN2 | TIM3_CH2 |
| PB0 | DRV_AIN1 (motor kiri) | HW-627 IN3 | TIM3_CH3 |
| PB1 | DRV_AIN2 (motor kiri) | HW-627 IN4 | TIM3_CH4 |
| PB12 | DRV_nSLEEP | HW-627 EEP (selalu HIGH) | GPIO |
| PB13 | DRV_nFAULT | HW-627 ULT (input pull-up) | GPIO |
| PC13 | LED status | LED onboard (aktif LOW) | GPIO |
| PA0 | ENC_R_A | Encoder kanan C1 | TIM2_CH1 |
| PA1 | ENC_R_B | Encoder kanan C2 | TIM2_CH2 |
| PB6 | ENC_L_A | Encoder kiri C1 | TIM4_CH1 |
| PB7 | ENC_L_B | Encoder kiri C2 | TIM4_CH2 |
| PB8 | IMU_SCL | GY-LSM6DS3 SCL | I2C1 |
| PB9 | IMU_SDA | GY-LSM6DS3 SDA | I2C1 |
| PA5 | ADC_KP | Potensiometer Kp | ADC1_IN5 |
| PA3 | ADC_KI | Potensiometer Ki | ADC1_IN3 |
| PA4 | ADC_KD | Potensiometer Kd | ADC1_IN4 |
| PA2 | ADC_VBAT | Pembagi tegangan baterai | ADC1_IN2 |
| PB10 | BTN_ARM | Tombol ARM ke GND | GPIO |
| PA9 | UART TX | ESP32-C3 GPIO20 | USART1 |
| PA10 | UART RX | ESP32-C3 GPIO21 | USART1 |

Jangan dipakai: PA11/PA12 (USB), PA13/PA14 (SWD), PB2 (BOOT1), PB3/PB4/PA15 (JTAG).
Bebas: PB5, PB14, PB15, PA8.

Catatan:

- Semua GPIO dan ADC bekerja di 3,3 V.
- Pin berlabel **VB** adalah suplai baterai RTC (maks 3,6 V). Jangan sambungkan ke baterai 2S.
- PA0 juga tersambung ke tombol KEY board. Jangan ditekan saat encoder dipakai.
- PA7, PB0, PB1 ditulis dengan akhiran `_ALT1` di kode agar memakai TIM3 (default TIM1).
- Core STM32duino memakai PB6/PB7 untuk I2C bawaan; firmware mengatur I2C ke PB8/PB9.
- Tombol ARM jenis *normally open*, antara PB10 dan GND, tanpa resistor eksternal.
  Tombol yang sama dipakai untuk kalibrasi titik 0 (tahan 3 detik).
- Pada tombol 4 kaki, pakai dua kaki yang **diagonal**. Dua kaki yang selalu tersambung
  akan terbaca tertekan terus.

## 2. Driver motor HW-627 (DRV8833)

| Pin HW-627 | Sambungan |
|------------|-----------|
| IN1, IN2 | PA6, PA7 |
| IN3, IN4 | PB0, PB1 |
| OUT1, OUT2 | Motor kanan M1, M2 |
| OUT3, OUT4 | Motor kiri M1, M2 |
| VCC | Suplai motor 5 V setelah saklar motor |
| GND | GND bersama |
| EEP, ULT | PB12, PB13 (lihat di bawah) |

**Sebelum menyambung EEP dan ULT:** beri modul suplai motornya saja (tanpa STM32 dan motor), lalu
ukur EEP dan ULT ke GND. Bila di atas 3,3 V, jangan sambungkan langsung ke STM32; pakai
pembagi tegangan atau level shifter. Firmware membuat PB12 (EEP) HIGH sejak boot dan
membaca PB13 (ULT) sebagai input pull-up (`USE_DRV_SLEEP_PIN`, `USE_DRV_FAULT_PIN`).

Logika input:

| IN1 | IN2 | Hasil |
|-----|-----|-------|
| 0 | 0 | Coast |
| 1 | 0 | Maju |
| 0 | 1 | Mundur |
| 1 | 1 | Rem |

PWM 20 kHz, mode bawaan *slow decay*. Arah putar disesuaikan dengan `MOTOR_L_INVERT`
dan `MOTOR_R_INVERT`.

## 3. Motor N20 dan encoder

JGA12-N20 dengan Hall encoder: 300 rpm, 3–6 V, rasio 50:1, 7 PPR, roda 24 mm.
Konektor 6 pin: `M1, GND, C1, C2, VCC, M2`.

| Pin motor | Kiri | Kanan |
|-----------|------|-------|
| M1, M2 | OUT3, OUT4 | OUT1, OUT2 |
| C1, C2 | PB6, PB7 | PA0, PA1 |
| VCC | 3V3 Black Pill | 3V3 Black Pill |
| GND | GND bersama | GND bersama |

- VCC encoder **jangan** diambil dari suplai motor. Pastikan sinyal C1/C2 tidak melebihi 3,3 V.
- Pin motor dan encoder bersebelahan; periksa polaritas sebelum memberi daya.
- Ukur arus stall motor sebelum menentukan rating buck motor dan fuse.

| Besaran | Nilai |
|---------|-------|
| Hitungan per putaran poros motor (quadrature x4) | 28 |
| Hitungan per putaran roda | 1400 |
| Jarak per hitungan | ≈ 0,054 mm |
| Kecepatan roda maksimum | ≈ 377 mm/s |

Perhitungan menganggap 7 PPR berada di poros motor. Bila satu putaran roda terbaca
sekitar 28 hitungan, ubah `ENC_GEAR_RATIO` menjadi 1.

## 4. Daya

```text
2S1P 18650 (2 × 3000 mAh) → BMS → Fuse → Saklar utama
   ├─→ Pembagi VBAT → PA2
   ├─→ Buck 5 V (motor)  → Saklar motor → HW-627 VCC
   └─→ Buck 5 V (logika) → 5V Black Pill dan 5V ESP32-C3
```

- Motor N20 berrating 6 V; pada 5 V kecepatan dan torsi maksimumnya sedikit lebih rendah.
- Disarankan suplai motor terpisah dari suplai logika. Bila sama, pasang kapasitor
  470–1000 µF di VCC driver agar sentakan motor tidak me-reset mikrokontroler.
- Jangan menyuplai motor langsung dari baterai 2S.
- Atur tegangan buck tanpa beban sebelum disambungkan.
- BMS adalah proteksi baterai, bukan charger.

### Jalur 5 V dan USB

Pin 5V kedua board bisa menerima daya dari buck maupun USB-C. Tanpa pemisah, daya bisa
mengalir balik ke buck, ke board lain, atau ke port USB komputer.

- Disarankan satu dioda Schottky (mis. SS34) per board: anoda ke buck, katoda ke pin 5V.
  Atur buck sekitar 5,1 V untuk mengimbangi tegangan jatuh dioda.
- Periksa apakah board punya dioda antara VBUS USB dan pin 5V (mode dioda multimeter).
  Bila tidak ada, pasang jumper di jalur 5 V dan lepas saat USB dicolok.

### Pembagi tegangan baterai

```text
VBAT ──[100k, 1%]──┬── PA2
                   ├──[100 nF]── GND
                   └──[47k, 1%]── GND
```

| VBAT | PA2 |
|------|-----|
| 8,40 V | 2,69 V |
| 7,40 V | 2,37 V |
| 6,00 V | 1,92 V |

- Pasang setelah fuse dan saklar utama, tanpa dioda.
- Kalibrasi: `VBAT_CAL_FACTOR` baru = lama × (tegangan multimeter ÷ tegangan perintah `BAT`).
- `VBAT_WARN_V` dan `VBAT_CUTOFF_V` bernilai 0 (nonaktif) secara default. Isi dengan
  tegangan pack 2S sesuai datasheet sel dan spesifikasi BMS.

## 5. IMU GY-LSM6DS3

| Pin modul | Sambungan |
|-----------|-----------|
| VCC | 3V3 |
| GND | GND |
| SCL | PB8 |
| SDA | PB9 |
| CS | 3V3 (wajib HIGH untuk mode I2C) |
| SDO / SA0 | GND = 0x6A, 3V3 = 0x6B |
| INT1, INT2 | Tidak disambung |

- Bila modul tidak punya pull-up, tambahkan 4,7 kΩ dari SCL dan SDA ke 3V3.
- Kabel I2C pendek, jauh dari kabel motor. Pasang modul kaku pada sasis.
- Kerangka robot: X maju, Y kiri, Z atas. Pitch positif = bagian atas condong ke depan.
  Sesuaikan `IMU_ROBOT_*` di `config.h` dengan arah pemasangan.
- Pemasangan pada robot ini: maju = −Y sensor, kiri = +X sensor, atas = +Z sensor.

## 6. ESP32-C3 SuperMini Plus (V2) dan ST7789 240×240

| GPIO | Sambungan |
|------|-----------|
| 20 | UART RX ← STM32 PA9 |
| 21 | UART TX → STM32 PA10 |
| 4 | ST7789 SCL (SCK) |
| 6 | ST7789 SDA (MOSI) |
| 3 | ST7789 RES |
| 10 | ST7789 DC |
| 1 | ST7789 BLK |

Display: VCC ke 3V3, GND ke GND. Modul tanpa pin CS, memakai SPI mode 3.

- Hubungkan BLK ke GPIO hanya bila pin itu menuju transistor di modul, bukan langsung ke
  LED backlight.
- Hindari GPIO2, GPIO8, GPIO9 (strapping, LED, tombol BOOT). GPIO18/19 dipakai USB.
- Bila gagal masuk mode download: tahan BOOT lalu tekan RESET.

UART 115200 8N1, kedua arah (kabel TX dan RX diperlukan): telemetri STM32 → ESP32 dan
perintah gain PID dan teks konsol ESP32 → STM32. Format: [uart_protocol.md](uart_protocol.md).

## 7. Upload

**STM32:** ST-Link (SWDIO, SWCLK, GND). Matikan saklar motor saat upload. Board
*Generic STM32F4 series* → *BlackPill F411CE*, USB support *CDC*, upload method
*STM32CubeProgrammer (SWD)*.

**ESP32-C3:** USB-C, board *ESP32C3 Dev Module*, *USB CDC On Boot: Enabled*.

## 8. Perubahan dari catatan perencanaan awal

| Perubahan | Alasan |
|-----------|--------|
| Motor memakai PA6/PA7 dan PB0/PB1 (bukan PB4/PB5) | PB4 ber-pull-up saat reset |
| Motor kiri di PB0/PB1, kanan di PA6/PA7 | Roda kiri dan kanan ditukar |
| PA2 untuk tegangan baterai, PA5 untuk pot Kp | Proteksi baterai di STM32; kedua pin ditukar atas permintaan |
| UART ESP32-C3 di GPIO20/21 | GPIO4/5 dipakai display |
| Tombol ARM di PB10 | PA0 dipakai encoder |
