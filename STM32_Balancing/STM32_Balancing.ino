// =============================================================================
// STM32_Balancing.ino  -  Robot balancing roda dua (STM32F411CEU6 Black Pill)
//
// Berisi setup() dan loop(). Modul:
//   config.h          pin dan seluruh parameter
//   MotorControl.h    PWM motor (HW-627)
//   Sensors.h         IMU        | Encoder.h  encoder | Battery.h  baterai
//   BalanceControl.h  filter sudut, kalibrasi titik 0, PID
//   Safety.h          tombol, ARM, pemutusan motor
//   Communication.h   UART ke ESP32 (Console.h: salinan teks Serial)
//   Storage.h         simpan nilai di flash | Watchdog.h  IWDG
//   Report.h          cetak status | Commands.h  perintah teks (daftar ada di sana)
//
// *** RODA HARUS TERANGKAT SELAMA UJI MOTOR ***
// Motor NONAKTIF saat boot. Setelah boot, JAGA ROBOT DIAM ~1 detik (kalibrasi gyro).
//
// Tombol (PIN_BUTTON ke GND):
//   tekan >= BUTTON_HOLD_MS lalu lepas : ARM. Syarat: IMU layak, gyro terkalibrasi,
//                                        |pitch| <= ARM_MAX_ANGLE_DEG.
//   tahan >= BUTTON_ZERO_HOLD_MS       : kalibrasi gyro (bila belum) atau titik 0.
//
// Arduino IDE:
//   Board          : Generic STM32F4 series -> BlackPill F411CE
//   Upload method  : STM32CubeProgrammer (SWD)   (ST-Link)
//   USB support    : CDC (generic 'Serial' supersede U(S)ART)
//   Library        : SparkFun LSM6DS3 Breakout
//   Serial Monitor : 115200, line ending = "Newline"
// =============================================================================
#include "config.h"
#include "Watchdog.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "Encoder.h"
#include "Battery.h"
#include "BalanceControl.h"
#include "Safety.h"
#include "Communication.h"
#include "Storage.h"
#include "Report.h"
#include "Commands.h"

static bool     gyroCalPending = false;   // diminta tombol, menunggu tombol dilepas
static uint32_t gyroCalWaitMs  = 0;

// ---------------------------------------------------------------------------
// LED status: menyala terus = ARMED, kedip 500 ms = disarm, 200 ms = kalibrasi,
// 100 ms = TRIPPED (dimatikan safety), 50 ms = inisialisasi PWM gagal
// ---------------------------------------------------------------------------
inline void ledWrite(bool on) {
  digitalWrite(PIN_LED, (on ^ (LED_ACTIVE_LOW != 0)) ? HIGH : LOW);
}

inline void ledUpdate() {
  static uint32_t lastMs = 0;
  static bool     state  = false;
  if (motorsReady && safetyState == SAFETY_ARMED) { ledWrite(true); return; }
  const uint32_t  interval = !motorsReady ? 50
                           : (zeroActive || gyroCalPending || imuCalActive) ? 200
                           : (safetyState == SAFETY_TRIPPED ? 100 : 500);
  const uint32_t  now = millis();
  if ((uint32_t)(now - lastMs) >= interval) {
    lastMs = now;
    state  = !state;
    ledWrite(state);
  }
}

// true sekali setiap periodMs
inline bool periodElapsed(uint32_t &lastMs, uint32_t periodMs) {
  const uint32_t now = millis();
  if ((uint32_t)(now - lastMs) < periodMs) return false;
  lastMs = now;
  return true;
}

// ---------------------------------------------------------------------------
// Bagian-bagian loop()
// ---------------------------------------------------------------------------
inline void reportTrip() {
  if (!safetyConsumeTrip()) return;
  con.print(F("[TRIP] motor MATI dan terkunci. Alasan: "));
  con.print(safetyReasonText(safetyTripReason));
  con.print(F(", pitch="));
  con.print(safetyTripAngle, 1);
  con.println(F("deg. Hidupkan lagi dengan TOMBOL (PB10)."));
}

// Tahan lama: kalibrasi gyro (bila belum terkalibrasi) atau titik 0
inline void handleButtonHold() {
  if (!imuCalibrated && imuReady && !motorsArmed) {
    gyroCalPending = true;
    gyroCalWaitMs  = millis();
    con.println(F("[CAL] lepas tombol, jaga robot DIAM ~2 detik..."));
  } else if (zeroCalStart()) {
    con.println(F("[ZERO] lepas tombol, tahan robot TEGAK dan diam ~2 detik..."));
  } else {
    con.println(F("[ZERO] DITOLAK: ARMED, IMU belum siap, atau kalibrasi gyro berjalan"));
  }
}

// Kalibrasi gyro dari tombol dimulai setelah tombol dilepas dan guncangan hilang
inline void servicePendingGyroCal() {
  if (!gyroCalPending) return;
  if (btnStable) {
    gyroCalWaitMs = millis();
  } else if ((uint32_t)(millis() - gyroCalWaitMs) >= (uint32_t)ZERO_CAL_SETTLE_MS) {
    gyroCalPending = false;
    if (motorsArmed || !imuCalStart()) con.println(F("[CAL] dibatalkan"));
  }
}

inline void handleZeroResult(ZeroResult zr) {
  if (zr == ZERO_OK) {
    pidSetpointDeg = 0.0f;
    storeRequestSave();
    con.print(F("[ZERO] berhasil, koreksi=")); con.print(imuPitchZeroDeg, 2);
    con.println(F("deg, setpoint=0"));
  } else if (zr == ZERO_MOVING) {
    con.println(F("[ZERO] GAGAL: robot bergerak"));
  } else if (zr == ZERO_TOO_LARGE) {
    con.println(F("[ZERO] GAGAL: koreksi melebihi ZERO_CAL_MAX_OFFSET_DEG (cek arah IMU)"));
  } else if (zr == ZERO_NO_DATA) {
    con.println(F("[ZERO] GAGAL: data IMU kurang"));
  } else if (zr == ZERO_ABORTED) {
    con.println(F("[ZERO] dibatalkan: ARMED"));
  }
}

inline void handleArmButton() {
  const ArmResult r = safetyTryArm(motorsReady);
  if (r == ARM_OK) {
    pidReset();                       // integral nol, soft-start diulang
    con.print(F("[ARMED] via tombol, pitch="));
    con.print(balPitchDeg, 1);
    con.println(F("deg. Pastikan RODA TERANGKAT saat uji."));
    printPidLine();                   // tampilkan gain yang dipakai
  } else {
    con.print(F("[ARM DITOLAK] "));
    con.println(armResultText(r));
  }
}

// Perintah teks dari Serial Monitor ESP32 atau terminal web
inline void serviceEspCommand() {
  if (!commCmdReady) return;
  commCmdReady = false;
  con.print(F("> ")); con.println(commCmdLine);
  if (commCmdFromWeb && !webCommandAllowed(commCmdLine))
    con.println(F("ERR: perintah ini tidak diizinkan dari web"));
  else
    handleCommand(commCmdLine);
}

inline void reportWebPid() {
  if (!commConsumeEvent()) return;
  con.print(F("[WEB] perintah PID, hasil="));
  con.print(commAckCode == PID_CMD_OK ? F("diterima") : F("DITOLAK"));
  con.print(F(" sumber="));
  con.print(pidSource == PID_SRC_WEB ? F("WEB") : F("POT"));
  if (pidSource == PID_SRC_WEB) {
    con.print(F(" target Kp=")); con.print(webKp, 2);
    con.print(F(" Ki="));        con.print(webKi, 2);
    con.print(F(" Kd="));        con.print(webKd, 3);
  }
  con.println();
}

inline void serviceStorage() {
  const StoreResult sr = storeService();   // hanya menulis bila diminta dan motor tidak aktif
  if (sr == STORE_SAVED) {
    con.print(F("[SP] tersimpan: ")); con.print(storeSavedSp, 2); con.println(F("deg"));
  } else if (sr == STORE_FAILED) {
    con.println(F("[SP] GAGAL menyimpan ke flash"));
  }
}

inline void serviceGyroCalResult() {
  const uint8_t calRes = imuCalPoll();
  // Bias gyro berubah: filter mulai dari accel lagi. Tidak saat ARMED (tombol bisa
  // ditekan tepat pada putaran ketika kalibrasi selesai).
  if (calRes != 0 && !motorsArmed) balanceReset();
  if (calRes == 1) {
    con.print(F("[CAL] selesai. bias[dps] X=")); con.print(imuGyroBias[0], 3);
    con.print(F(" Y="));  con.print(imuGyroBias[1], 3);
    con.print(F(" Z="));  con.print(imuGyroBias[2], 3);
    con.print(F(" (rentang ")); con.print(imuCalRangeDps, 2); con.println(F(" dps)"));
  } else if (calRes == 2) {
    con.print(imuCalFail == 3 ? F("[CAL] GAGAL: rata-rata gyro terlalu besar")
                              : F("[CAL] GAGAL: robot bergerak"));
    con.print(F(" (rentang="));  con.print(imuCalRangeDps, 2);
    con.print(F("dps ubahSudut=")); con.print(imuCalPitchChangeDeg, 2);
    con.print(F("deg rata2=")); con.print(imuCalMeanDps, 2);
    con.println(F("dps). Bias lama dipertahankan; ketik CAL dengan robot diam."));
  }
}

// STREAM / ENCS / PIDS dan peringatan baterai
inline void servicePeriodicPrints() {
  static uint32_t lastImuMs = 0, lastEncMs = 0, lastPidMs = 0, lastWarnMs = 0;
  if (streamOn    && periodElapsed(lastImuMs, IMU_PRINT_PERIOD_MS)) printImuLine();
  if (encStreamOn && periodElapsed(lastEncMs, ENC_PRINT_PERIOD_MS)) printEncLine();
  if (pidStreamOn && periodElapsed(lastPidMs, IMU_PRINT_PERIOD_MS)) printPidLine();
  if (vbatWarn    && periodElapsed(lastWarnMs, VBAT_WARN_PRINT_MS)) {
    con.print(F("[BAT] PERINGATAN: tegangan rendah ")); con.print(vbatV, 2); con.println('V');
  }
}

// ---------------------------------------------------------------------------
void setup() {
  // Pertama: bawa pin motor ke kondisi aman (coast, duty 0)
  motorsReady = motorsInit();
  wdgBootCheck();               // apakah reset sebelumnya karena watchdog?

  pinMode(PIN_LED, OUTPUT);
  ledWrite(false);

  Serial.begin(SERIAL_BAUD);
  const uint32_t t0 = millis();
  while (!Serial && (uint32_t)(millis() - t0) < (uint32_t)SERIAL_WAIT_USB_MS) { }

  con.println();
  con.println(F("=== STM32_Balancing ==="));
  con.println(BALANCE_OUTPUT_ENABLE ? F("PERHATIAN: keluaran PID ke motor AKTIF saat ARMED.")
                                       : F("Keluaran PID ke motor NONAKTIF (BALANCE_OUTPUT_ENABLE=0)."));
  con.println(F("MOTOR NONAKTIF. Roda harus TERANGKAT sebelum ARM. Ketik HELP."));
  if (!motorsReady) con.println(F("[ERROR] inisialisasi PWM TIM3 gagal - periksa pin di config.h"));
  if (wdgResetDetected) con.println(F("[WDG] PERINGATAN: reset sebelumnya disebabkan WATCHDOG (program sempat macet)."));
  vbatInit();
  if (VBAT_MONITOR_ENABLE && !(VBAT_CUTOFF_V > 0.0f))
    con.println(F("[BAT] PERINGATAN: VBAT_CUTOFF_V belum diisi, baterai TIDAK diproteksi STM32."));
  printStatus();

  // TIM2 / TIM4 mode encoder; tidak menggerakkan apa pun
  if (!encInit()) con.println(F("[ERROR] inisialisasi encoder gagal"));

  storeLoad();                  // titik seimbang dan titik 0 tersimpan (bila ada)
  if (storeHasData) {
    con.print(F("[ZERO] koreksi tersimpan ")); con.print(imuPitchZeroDeg, 2); con.println(F("deg"));
    con.print(F("[SP] memakai nilai tersimpan ")); con.print(pidSetpointDeg, 2);
    con.print(F("deg (config.h: ")); con.print((float)PID_SETPOINT_DEG, 2);
    con.println(F("deg)"));
  }

  pidInit();                    // ADC 12-bit, baca posisi awal potensiometer
  safetyInit();                 // tombol ARM; state awal DISARMED
  con.print(F("ARM: tekan PB10 lalu lepas. Tahan 3 dtk: titik 0. Batas jatuh: "));
  con.print(FALL_ANGLE_DEG, 0);
  con.println(F(" derajat."));

  imuInit();                    // satu kali di setup (memakai delay), bukan di jalur kontrol
  printImuStatus();
#if IMU_AUTO_CAL_AT_BOOT
  if (imuCalStart()) con.println(F("[CAL] otomatis: JAGA ROBOT DIAM ~1 detik..."));
#endif

  commInit();                   // USART1 ke ESP32

  wdgStart();                   // TERAKHIR: setelah ini loop() wajib berjalan tepat waktu
  con.println(wdgRunning ? F("[WDG] watchdog aktif") : F("[WDG] PERINGATAN: watchdog TIDAK aktif"));
}

void loop() {
  wdgKick();                    // hanya di sini (alur utama), bukan di interupsi

  // 1) Sensor -> sudut -> safety -> PID. Urutan ini dijaga: safety memutuskan DULU,
  //    baru PID boleh menggerakkan motor.
  encUpdate();
  potUpdate();
  pidGainUpdate();              // gain bergerak bertahap menuju pot atau web
  vbatUpdate();
  bool newAngle = false;
  if (imuUpdate()) newAngle = balanceUpdate();
  safetyUpdate();
  if (newAngle) pidUpdate(safetyState == SAFETY_ARMED, (float)imu.dtUs * 1.0e-6f);
  reportTrip();

  // 2) Tombol: ARM atau kalibrasi
  const ButtonEvent btn = safetyButtonPoll();
  if (btn == BTN_ZERO) handleButtonHold();
  servicePendingGyroCal();
  handleZeroResult(zeroCalUpdate(newAngle, btnStable));
  if (btn == BTN_ARM) handleArmButton();

  // 3) Komunikasi
  readSerial();
  commUpdate();                 // telemetri ke ESP32 + perintah PID; tidak pernah menunggu
  serviceEspCommand();
  commConsoleDrain();           // balasan teks ke ESP32, sedikit demi sedikit
  reportWebPid();

  // 4) Tugas latar dan laporan
  serviceStorage();
  if (motorsCheckTimeout()) {
    con.println(F("[TIMEOUT] tidak ada perintah baru -> motor berhenti (masih ARM)"));
  }
  serviceGyroCalResult();
  servicePeriodicPrints();
  ledUpdate();
}
