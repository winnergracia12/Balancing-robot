// =============================================================================
// config.h  -  STM32_Balancing (STM32F411CEU6 Black Pill)
// Semua pin, konstanta, batas dan fitur (#define) dikumpulkan di file ini.
//
// TAHAP: 1 - Uji driver motor HW-627 (roda TERANGKAT)
//        2 - Encoder Hall 7 PPR (TIM2 / TIM4 mode encoder hardware)
//        3 - Uji IMU GY-LSM6DS3 (I2C)
//        4 - Complementary filter sudut pitch
//        5 - PID keseimbangan, gain dari potensiometer (keluaran default NONAKTIF)
//        6 (sebagian) - Pemutusan motor saat jatuh, ARM hanya lewat tombol,
//                       monitor baterai, watchdog IWDG
//
// Status pin: semua pin adalah USULAN, belum diverifikasi pada board asli.
// Tanda "TODO: VERIFIKASI" = bergantung pada hal yang belum dikonfirmasi.
// =============================================================================
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// -----------------------------------------------------------------------------
// 1. PIN DRIVER MOTOR HW-627 (DRV8833)
// -----------------------------------------------------------------------------
// Keempat pin ada di TIM3 (CH1..CH4) -> satu frekuensi PWM untuk kedua motor.
// PENTING: di core STM32duino, PA7/PB0/PB1 secara default dipetakan ke TIM1
// (kanal komplementer). Akhiran _ALT1 memaksa pemakaian TIM3. Jangan dihapus.
//
// PB4/PB5 sengaja TIDAK dipakai: PB4 (NJTRST) ber-pull-up saat reset sehingga
// motor bisa berputar selama reset / upload.
// AIN = motor KIRI, BIN = motor KANAN (kiri/kanan ditukar atas permintaan pengguna).
#define PIN_DRV_AIN1   PB0_ALT1   // HW-627 IN3 -> OUT3 (motor KIRI M1)  TIM3_CH3
#define PIN_DRV_AIN2   PB1_ALT1   // HW-627 IN4 -> OUT4 (motor KIRI M2)  TIM3_CH4
#define PIN_DRV_BIN1   PA6        // HW-627 IN1 -> OUT1 (motor KANAN M1) TIM3_CH1
#define PIN_DRV_BIN2   PA7_ALT1   // HW-627 IN2 -> OUT2 (motor KANAN M2) TIM3_CH2

// -----------------------------------------------------------------------------
// 2. PIN DRIVER: nSLEEP (EEP) dan nFAULT (ULT)
// -----------------------------------------------------------------------------
// TODO: VERIFIKASI jumper dan silkscreen HW-627
//  - EEP: PB12 dibuat HIGH terus sejak boot (motor diam karena PWM 0 saat disarm).
//    Bila pad EEP ditarik ke VCC oleh jumper, PB12 TIDAK boleh disambung langsung.
//  - ULT: keluaran open-drain driver (LOW = fault). PB13 adalah INPUT pull-up, JANGAN
//    dijadikan output. Bila pad ditarik ke VCC oleh modul, jangan disambung langsung.
#define USE_DRV_SLEEP_PIN   1
#define USE_DRV_FAULT_PIN   1
#define PIN_DRV_NSLEEP      PB12  // HIGH = driver aktif
#define PIN_DRV_NFAULT      PB13  // LOW = fault

// -----------------------------------------------------------------------------
// 3. PARAMETER MOTOR
// -----------------------------------------------------------------------------
#define MOTOR_PWM_FREQ_HZ        20000   // 20 kHz (di atas pendengaran)
// Suplai motor 5 V. Nilai awal saat boot; bisa diubah dengan perintah "DUTY" (tidak disimpan).
#define MOTOR_MAX_DUTY_PCT       80.0f   // batas duty motor (%)
#define MOTOR_MIN_DUTY_LIMIT_PCT 10.0f   // nilai terkecil yang diterima "DUTY"

// Mode PWM DRV8833:
//   1 = slow decay : duty 0% = REM (kedua input HIGH), torsi halus di duty kecil
//   0 = fast decay : duty 0% = COAST (kedua input LOW)
#define MOTOR_SLOW_DECAY         1

// Perintah STOP / shutdown: 0 = coast (dibiarkan), 1 = rem
#define MOTOR_STOP_BRAKE         0

// Pembalik arah per motor. Ubah setelah melihat arah putar asli.
// TODO: VERIFIKASI (tergantung polaritas kabel motor ke OUT1..OUT4)
#define MOTOR_L_INVERT           1
#define MOTOR_R_INVERT           0

// Motor otomatis berhenti bila tidak ada perintah L/R/B dalam waktu ini
#define MOTOR_CMD_TIMEOUT_MS     2000

// Waktu bangun driver setelah nSLEEP HIGH (datasheet DRV8833: sekitar 1 ms)
// Dipakai hanya jika USE_DRV_SLEEP_PIN = 1.   TODO: VERIFIKASI
#define DRV_WAKE_TIME_MS         2

// -----------------------------------------------------------------------------
// 4. KOMUNIKASI SERIAL USB (Serial Monitor)
// -----------------------------------------------------------------------------
// Arduino IDE: Tools > USB support > "CDC (generic 'Serial' supersede U(S)ART)"
// Pada USB CDC nilai baud diabaikan. Serial Monitor: kirim dengan "Newline".
#define SERIAL_BAUD              115200
#define SERIAL_WAIT_USB_MS       1500    // tunggu terminal terbuka (dibatasi)

// -----------------------------------------------------------------------------
// 5. LED STATUS
// -----------------------------------------------------------------------------
// TODO: VERIFIKASI (WeAct Black Pill: LED di PC13, aktif LOW)
#define PIN_LED                  PC13
#define LED_ACTIVE_LOW           1

// -----------------------------------------------------------------------------
// 6. PIN TAHAP BERIKUTNYA (belum dipakai kode tahap 1; dicatat di sini agar
//    seluruh pin mapping berada di satu tempat)
// -----------------------------------------------------------------------------
// Encoder (tahap 2) - TIM2 dan TIM4 mode encoder hardware
#define PIN_ENC_L_A    PB6   // C1 kiri  (TIM4_CH1)
#define PIN_ENC_L_B    PB7   // C2 kiri  (TIM4_CH2)
#define PIN_ENC_R_A    PA0   // C1 kanan (TIM2_CH1). PA0 juga tombol KEY board!
#define PIN_ENC_R_B    PA1   // C2 kanan (TIM2_CH2)

// IMU GY-LSM6DS3 via I2C1 (dipakai tahap 3, parameter di bagian 7)
// WAJIB: Wire.setSCL(PIN_IMU_SCL); Wire.setSDA(PIN_IMU_SDA); sebelum Wire.begin()
// (default core = PB6/PB7 yang bentrok dengan encoder kiri; sudah dilakukan di Sensors.h)
#define PIN_IMU_SCL    PB8
#define PIN_IMU_SDA    PB9

// Potensiometer Kp/Ki/Kd (tahap 5)
#define PIN_ADC_KP     PA5
#define PIN_ADC_KI     PA3
#define PIN_ADC_KD     PA4

// Tegangan baterai via pembagi 100k (atas) / 47k (bawah) + 100 nF (tahap 6)
#define PIN_ADC_VBAT   PA2

// UART ke ESP32-C3 (tahap 7): Serial1 pada PA9/PA10, level 3,3 V, baud di bagian 10
#define PIN_ESP_UART_TX  PA9
#define PIN_ESP_UART_RX  PA10

// -----------------------------------------------------------------------------
// 7. IMU GY-LSM6DS3  -  TAHAP 3
// -----------------------------------------------------------------------------
// Semua nilai register/sensitivitas mengikuti datasheet LSM6DS3.
// TODO: VERIFIKASI terhadap datasheet varian chip yang terpasang
//       (LSM6DS3 WHO_AM_I = 0x69, LSM6DS3TR-C = 0x6A).
#define IMU_I2C_CLOCK_HZ        100000   // TODO: VERIFIKASI pull-up modul; 400000 bila kabel/pull-up terbukti baik
#define IMU_I2C_ADDR            0x6B     // SA0 modul terukur 3,2 V -> 0x6B (SA0 ke GND = 0x6A)
#define IMU_ODR_HZ              416      // pilihan: 104, 208, 416, 833, 1660 (accel dan gyro sama)
#define IMU_ACCEL_FS_G          4        // pilihan: 2, 4, 8, 16
#define IMU_GYRO_FS_DPS         500      // pilihan: 245, 500, 1000, 2000
#define IMU_READ_PERIOD_US      5000     // 200 Hz, dijadwalkan dengan micros(); dt dihitung nyata
#define IMU_STARTUP_MS          100      // tunggu sensor stabil setelah konfigurasi (hanya di init)
// Sampel identik berturut-turut = data macet. Noise sensor membuat 6 sumbu mustahil
// sama persis berulang kali; 5 sampel = 25 ms pada 200 Hz.
#define IMU_STUCK_SAMPLES       5
#define IMU_ERR_RECOVER_COUNT   3        // gagal baca berturut-turut sebelum pemulihan bus I2C
#define IMU_CAL_SAMPLES         200      // kalibrasi bias gyro: jumlah sampel (1 detik pada 200 Hz)
#define IMU_CAL_MAX_RANGE_DPS   8.0f     // selisih maks-min gyro saat kalibrasi; lebih = robot bergerak
// Putaran dengan kecepatan TETAP tidak terlihat dari selisih maks-min, jadi diperiksa juga:
// perubahan sudut accel antara awal dan akhir kalibrasi, dan besar rata-rata gyro.
#define IMU_CAL_ANGLE_WINDOW    20       // jumlah sampel awal dan akhir yang dirata-rata
#define IMU_CAL_MAX_PITCH_CHANGE_DEG 3.0f
#define IMU_CAL_MAX_MEAN_DPS    15.0f    // bias gyro wajar maksimum   TODO: VERIFIKASI datasheet
#define IMU_PRINT_PERIOD_MS     100      // periode cetak perintah STREAM

// Kerangka robot: X = maju, Y = kiri, Z = atas (tangan kanan).
// Sudut pitch positif = bagian atas robot condong ke DEPAN.
// Pemetaan sumbu sensor -> sumbu robot: SRC 0=X, 1=Y, 2=Z sensor; SIGN +1 / -1.
// Harus permutasi sumbu bertanda dengan determinan +1 (bukan cermin); dicek saat init.
// TODO: VERIFIKASI orientasi pemasangan IMU di robot (gunakan perintah STREAM
//       sambil memiringkan robot, lalu sesuaikan nilai di bawah).
#define IMU_ROBOT_X_SRC   1        // diukur: condong depan -> accel Y sensor positif
#define IMU_ROBOT_X_SIGN  (-1)
#define IMU_ROBOT_Y_SRC   0
#define IMU_ROBOT_Y_SIGN  (+1)
#define IMU_ROBOT_Z_SRC   2
#define IMU_ROBOT_Z_SIGN  (+1)

// -----------------------------------------------------------------------------
// 8. FILTER SUDUT (complementary filter)  -  TAHAP 4
// -----------------------------------------------------------------------------
// pitch = alpha * (pitch + gyro*dt) + (1 - alpha) * pitchAccel,  alpha = tau / (tau + dt)
// tau besar = lebih percaya gyro (halus, tetapi lambat membuang drift);
// tau kecil = lebih percaya accel (cepat, tetapi ikut getaran/percepatan robot).
// Nilai awal adalah titik mulai untuk disetel, bukan hasil pengukuran.
#define FILTER_TAU_S            0.25f    // konstanta waktu (detik)
#define FILTER_ACC_TRUST_G      0.25f    // accel dipakai bila | |a| - 1 g | <= nilai ini
#define FILTER_MAX_DT_US        20000    // dt di atas ini (celah pembacaan) dipotong ke nilai ini

// -----------------------------------------------------------------------------
// 9. SAFETY: sudut jatuh, tombol ARM  -  bagian dari TAHAP 6
// -----------------------------------------------------------------------------
// Tombol ARM eksternal: satu kaki ke PB10, kaki lain ke GND (pull-up internal).
// PB10 bebas dan tidak terpakai fungsi lain. PA0 (tombol KEY board) TIDAK bisa
// dipakai karena PA0 = encoder kanan.   TODO: VERIFIKASI pin dan kabel tombol
#define PIN_BUTTON              PB10
#define BUTTON_ACTIVE_LOW       1        // 1 = tombol ke GND (pull-up internal); 0 = tombol ke 3V3
#define BUTTON_DEBOUNCE_MS      30
// Satu tombol, dua fungsi (dibedakan lama tekan):
//   BUTTON_HOLD_MS .. BUTTON_ZERO_HOLD_MS lalu DILEPAS = ARM
//   ditahan >= BUTTON_ZERO_HOLD_MS = kalibrasi titik 0 (hanya bila tidak ARMED)
#define BUTTON_HOLD_MS          300      // tekan minimal segini agar ARM (cegah sentuhan tidak sengaja)
#define BUTTON_ZERO_HOLD_MS     3000

// Kalibrasi titik 0: setelah tombol dilepas, tunggu lalu rata-ratakan sudut.
#define ZERO_CAL_SETTLE_MS      1000     // jeda agar guncangan melepas tombol hilang
#define ZERO_CAL_SAMPLE_MS      1000     // lama pengukuran
#define ZERO_CAL_MIN_SAMPLES    100      // 200 Hz x 1 detik = 200 sampel bila IMU lancar
#define ZERO_CAL_MAX_RANGE_DEG  2.0f     // selisih maks-min; lebih = robot bergerak
#define ZERO_CAL_MAX_OFFSET_DEG 15.0f    // koreksi total maksimum; lebih = pemasangan/sumbu salah

// Sudut jatuh: bila |pitch| melebihi nilai ini saat ARM -> motor MATI dan terkunci.
// Hidup lagi HANYA lewat tombol (bukan lewat Serial / ESP / dashboard).
#define FALL_ANGLE_DEG          40.0f    // keputusan pengguna

// Syarat menekan tombol ARM (bila tidak terpenuhi, ARM ditolak dan alasannya dicetak)
#define ARM_MAX_ANGLE_DEG       20.0f    // robot harus nyaris tegak saat ARM   TODO: VERIFIKASI nilai
#define ARM_REQUIRE_CAL         1        // bias gyro harus sudah dikalibrasi
#define IMU_AUTO_CAL_AT_BOOT    1        // kalibrasi otomatis ~1 detik setelah boot (robot harus DIAM)

// 0 = perintah ARM lewat Serial ditolak (sesuai keputusan: hanya tombol).
// 1 = Serial boleh ARM (hanya untuk uji bangku; syarat ARM tetap sama).
#define ARM_FROM_SERIAL         0

// Sampel IMU layak terakhir lebih tua dari ini saat ARM -> motor MATI dan terkunci
#define IMU_FAULT_TIMEOUT_US    50000

// -----------------------------------------------------------------------------
// 11. ENCODER  -  TAHAP 2  (Hall encoder, quadrature, mode encoder hardware)
// -----------------------------------------------------------------------------
// Kiri  = TIM4 (PIN_ENC_L_A = TIM4_CH1, PIN_ENC_L_B = TIM4_CH2)  AF2
// Kanan = TIM2 (PIN_ENC_R_A = TIM2_CH1, PIN_ENC_R_B = TIM2_CH2)  AF1
// Pin encoder TERIKAT ke timer di atas; mengganti pin berarti mengganti kode inisialisasi.
//
// Data dari pengguna: Hall encoder 7 PPR, rasio gearbox 50:1, roda 24 mm.
// ENC_PPR = pulsa per KANAL per putaran poros MOTOR (sebelum gearbox).
// Dengan hitung quadrature x4: 7 x 4 x 50 = 1400 hitungan per putaran RODA.
// TODO: VERIFIKASI "7 PPR" memang di poros motor (bukan poros keluaran), dan rasio tepat 50:1.
//       Uji: putar roda tepat 1 putaran dengan tangan, perintah ENC harus menunjukkan ~1400.
#define ENC_PPR                 7        // pulsa per kanal per putaran poros motor
#define ENC_GEAR_RATIO          50.0f    // rasio reduksi gearbox
#define WHEEL_DIAMETER_MM       24.0f    // diameter roda (data pengguna)

// Pembalik tanda hitungan. Atur SETELAH arah motor benar (MOTOR_*_INVERT), sehingga
// roda berputar MAJU = hitungan positif di kedua sisi.
// TODO: VERIFIKASI (motor kiri/kanan terpasang berhadapan, biasanya salah satu perlu dibalik)
#define ENC_L_INVERT            1
#define ENC_R_INVERT            0

// Filter masukan hardware timer (0..15; 15 = ~2,5 us pada 100 MHz). Membuang glitch
// dari PWM motor. Frekuensi sinyal encoder maks hanya beberapa kHz, jadi 15 aman.
#define ENC_INPUT_FILTER        15
// Pull-up internal pada C1/C2. Aman untuk output push-pull maupun open-collector.
// TODO: VERIFIKASI jenis output encoder (modul Hall N20 biasanya sudah ada pull-up).
#define ENC_PULLUP              1

#define ENC_RPM_WINDOW_MS       50       // jendela hitung kecepatan (1 hitungan = ~0,86 rpm pada 50 ms)
#define ENC_PRINT_PERIOD_MS     100      // periode cetak perintah ENCS

// -----------------------------------------------------------------------------
// 10. UART KE ESP32-C3  -  TAHAP 7 (telemetri ke ESP32; dari ESP32 hanya perintah PID)
// -----------------------------------------------------------------------------
#define ESP_UART_BAUD           115200   // keputusan pengguna; ESP32 memakai nilai yang sama
#define ESP_TELEMETRY_ENABLE    1
#define ESP_TELEMETRY_PERIOD_MS 100      // 10 pesan per detik
// Jembatan serial: perintah teks dari Serial Monitor ESP32 (awalan '>') dijalankan
// seperti dari USB, dan teks balasan dikirim ke ESP32. Aturan ARM tetap sama (hanya
// tombol). 0 = matikan.
#define UART_CONSOLE_ENABLE     1

// -----------------------------------------------------------------------------
// 12. PID KESEIMBANGAN  -  TAHAP 5
// -----------------------------------------------------------------------------
// *** SAKLAR UTAMA KELUARAN PID ***
// 0 = PID hanya DIHITUNG dan dicetak; motor TIDAK digerakkan oleh PID (default).
// 1 = PID menggerakkan motor saat ARMED. Ubah ke 1 HANYA setelah uji IMU (arah pitch),
//     arah motor, encoder dan pemutusan saat jatuh lolos. Uji pertama: roda TERANGKAT.
#ifndef BALANCE_OUTPUT_ENABLE
#define BALANCE_OUTPUT_ENABLE   1
#endif

// keluaran(% duty) = Kp*error + integral(Ki*error*dt) + Kd*pitchRate,  error = pitch - setpoint
// Keluaran positif = roda MAJU (mengejar badan yang condong ke depan).
#define PID_OUTPUT_SIGN         (+1)     // jangan dipakai untuk menutupi IMU/motor terbalik

// Gain maksimum saat potensiometer mentok. Titik awal untuk disetel, bukan hasil uji.
#define PID_KP_MAX              20.0f    // % duty per derajat
#define PID_KI_MAX              50.0f    // % duty per (derajat x detik)
#define PID_KD_MAX              1.0f     // % duty per (derajat/detik)

// Potensiometer 10k: ujung ke 3V3 dan GND, kaki tengah ke PIN_ADC_KP/KI/KD.
#define POT_READ_PERIOD_MS      10       // satu pot dibaca bergiliran tiap periode ini
#define POT_FILTER_ALPHA        0.2f     // low-pass (0..1); kecil = lebih halus
#define POT_ZERO_BAND           0.02f    // 2% pertama putaran dianggap 0 (agar Ki bisa benar-benar nol)
// 0 = arah normal, 1 = dibalik (bila searah jarum jam malah mengecilkan nilai)
#define POT_INVERT              0

#define PID_I_LIMIT_PCT         15.0f    // batas sumbangan suku integral (anti-windup)
#define PID_SOFTSTART_MS        300      // keluaran naik bertahap setelah ARM
#define MOTOR_DEADBAND_PCT      0.0f     // duty minimum agar N20 mulai berputar; ukur dulu, lalu isi

// Titik seimbang (derajat). Dapat diubah saat berjalan dengan perintah "SP <deg>"
// Nilai dari "SP" disimpan di flash (SP_SAVE_ENABLE) dan MENGGANTIKAN nilai di bawah
// pada boot berikutnya. Ketik "SP 0" untuk kembali ke nol.
#define PID_SETPOINT_DEG        0.0f
#define PID_SETPOINT_LIMIT_DEG  10.0f

// SUMBER GAIN: potensiometer (bawaan setelah boot) atau web dashboard.
// 1 = web boleh mengambil alih Kp/Ki/Kd (hanya itu; web tidak bisa ARM/mematikan motor).
// Nilai web dibatasi PID_K*_MAX, tidak disimpan, dan hilang saat STM32 reset.
// Bila ESP32/Wi-Fi putus, STM32 tetap memakai nilai web terakhir (tidak melompat ke pot).
// Kembali ke pot: tombol di web, atau perintah Serial "PIDSRC POT".
#define PID_WEB_CONTROL_ENABLE  1
// Gain bergerak bertahap: waktu untuk menempuh seluruh rentang 0..maks (detik)
#define PID_GAIN_RAMP_S         0.5f

// Penyimpanan di flash (Storage.h). Menyimpan menghentikan CPU 1-2 detik atau lebih,
// jadi hanya dilakukan saat motor tidak aktif.
#define SP_SAVE_ENABLE          1
#define STORE_WDG_TIMEOUT_US    10000000   // batas watchdog sementara saat menyimpan

// -----------------------------------------------------------------------------
// 13. BATERAI (VBAT)  -  TAHAP 6
// -----------------------------------------------------------------------------
// Pembagi: VBAT -> R_TOP -> PA2 -> R_BOTTOM -> GND, 100 nF dari PA2 ke GND.
// 0 = pembacaan baterai dimatikan (mis. pembagi belum dipasang).
#define VBAT_MONITOR_ENABLE     1
#define VBAT_R_TOP_OHM          100000.0f
#define VBAT_R_BOTTOM_OHM       47000.0f
#define VBAT_ADC_REF_V          3.3f     // TODO: VERIFIKASI (ukur pin 3V3)
// Kalibrasi: faktor baru = faktor lama x (tegangan multimeter / tegangan terbaca)
#define VBAT_CAL_FACTOR         1.0f

// *** PLACEHOLDER - BELUM DITENTUKAN ***  0.0 = fungsi NONAKTIF (baterai TIDAK diproteksi
// oleh STM32). Isi dengan tegangan PACK 2S (bukan per sel) setelah dicek di datasheet
// sel dan spesifikasi BMS.   TODO: VERIFIKASI
#define VBAT_WARN_V             0.0f     // peringatan di Serial
#define VBAT_CUTOFF_V           0.0f     // motor MATI dan terkunci; ARM ditolak

#define VBAT_HYST_V             0.3f     // baru boleh ARM lagi bila >= cutoff + nilai ini
#define VBAT_CUTOFF_DELAY_MS    2000     // harus di bawah cutoff selama ini (abaikan drop sesaat motor)
#define VBAT_READ_PERIOD_MS     50
#define VBAT_FILTER_ALPHA       0.1f     // low-pass (0..1)
#define VBAT_PRESENT_MIN_V      3.0f     // di bawah ini ditampilkan "tidak tersambung"
#define VBAT_WARN_PRINT_MS      5000     // jarak antar peringatan

// -----------------------------------------------------------------------------
// 14. WATCHDOG (IWDG)  -  TAHAP 6
// -----------------------------------------------------------------------------
// Bila program macet, MCU direset: motor kembali mati dan butuh tombol untuk ARM.
// IWDG memakai osilator internal LSI yang kasar, jadi waktu nyata bisa sekitar
// 0,7x sampai 1,9x nilai di bawah.   TODO: VERIFIKASI terhadap datasheet
#define WDG_ENABLE              1
#define WDG_TIMEOUT_US          250000
#define WDG_TEST_CMD            1        // 1 = perintah HANG tersedia (uji watchdog); 0 setelah lolos uji
// Batas waktu transaksi I2C diatur di build_opt.h (-DI2C_TIMEOUT_TICK=10, satuan ms).

#endif  // CONFIG_H
