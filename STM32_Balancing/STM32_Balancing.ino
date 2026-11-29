// =============================================================================
// STM32_Balancing.ino  -  Robot balancing roda dua (STM32F411CEU6 Black Pill)
//
// TAHAP 1: Uji driver motor HW-627 lewat Serial Monitor.
// TAHAP 3: Uji IMU GY-LSM6DS3 (I2C) lewat Serial Monitor.
// TAHAP 4: Complementary filter sudut pitch (BalanceControl.h).
// TAHAP 6 (sebagian): motor MATI bila |pitch| > FALL_ANGLE_DEG (40 derajat), dan
//   ARM HANYA lewat tombol di PIN_BUTTON (Safety.h).
// TAHAP 5: PID dengan Kp/Ki/Kd dari potensiometer atau web. BALANCE_OUTPUT_ENABLE
//   (config.h) menentukan apakah keluarannya menggerakkan motor saat ARMED.
//   *** RODA HARUS TERANGKAT SELAMA SEMUA UJI MOTOR ***
//   Motor NONAKTIF saat boot. Setelah boot, JAGA ROBOT DIAM ~1 detik (kalibrasi gyro otomatis).
//
// Arduino IDE:
//   Board          : Generic STM32F4 series -> BlackPill F411CE
//   Upload method  : STM32CubeProgrammer (SWD)   (ST-Link)
//   USB support    : CDC (generic 'Serial' supersede U(S)ART)
//   Serial Monitor : 115200, line ending = "Newline"
//
// ARM: tekan tombol PIN_BUTTON (PB10 ke GND) >= BUTTON_HOLD_MS lalu lepas. Syarat: IMU
//   layak, sudut |pitch| <= ARM_MAX_ANGLE_DEG, gyro terkalibrasi. Perintah ARM lewat
//   Serial ditolak kecuali ARM_FROM_SERIAL = 1 di config.h.
//
// Perintah motor (tidak peka huruf besar/kecil):
//   ARM           (ditolak; ARM lewat tombol. Aktif hanya bila ARM_FROM_SERIAL = 1)
//   DISARM  | X   matikan motor dan nonaktifkan lagi (darurat, selalu boleh)
//   S             stop kedua motor (coast), tetap ARM
//   L <persen>    motor kiri,  -100..100  (dibatasi batas duty, lihat DUTY)
//   R <persen>    motor kanan, -100..100
//   B <persen>    kedua motor sekaligus
//   BRAKE         rem kedua motor
//   DUTY [persen] lihat/ubah batas duty (hanya saat tidak ARMED, tidak disimpan)
//   ?  | STATUS    status motor
// Tanpa perintah L/R/B baru, motor berhenti sendiri setelah MOTOR_CMD_TIMEOUT_MS.
//
// Perintah IMU:
//   SCAN          pindai bus I2C (alamat 0x08..0x77)
//   IMU           status IMU (identitas, konfigurasi, penghitung error)
//   STREAM        hidupkan/matikan cetak data IMU berkala
//   CAL           kalibrasi bias gyro (robot HARUS diam ~1 detik)
//   ZERO [CAL|RESET]  lihat / kalibrasi / hapus koreksi titik 0
//   STATS         statistik waktu (dt min/maks, lama baca), lalu direset
//   REINIT        inisialisasi ulang IMU tanpa reboot
//   HELP          daftar perintah
//
// Perintah encoder (Hall 7 PPR, x4, 50:1 -> 1400 hitungan per putaran roda):
//   ENC           cetak sekali: hitungan, putaran roda, rpm, mm/s kiri dan kanan
//   ENCS          hidupkan/matikan cetak encoder berkala
//   ENCZERO       nol-kan hitungan
//
// Perintah PID:
//   PID           cetak sekali: pot, gain, setpoint, error, suku P/I/D, keluaran
//   PIDS          hidupkan/matikan cetak PID berkala
//   SP <derajat>  ubah titik seimbang (dibatasi +-PID_SETPOINT_LIMIT_DEG). Disimpan di
//                 flash saat motor tidak aktif (CPU berhenti 1-2 detik saat menyimpan)
// Bila BALANCE_OUTPUT_ENABLE = 1: L/R/B/BRAKE ditolak, dan S = DISARM.
//
// Perintah baterai dan watchdog (tahap 6):
//   BAT           tegangan baterai, ambang, status
//   HANG          SENGAJA macet untuk menguji watchdog (roda TERANGKAT; WDG_TEST_CMD = 1)
//
// UART ke ESP32 (tahap 7): telemetri, perintah PID, dan konsol (Serial Monitor ESP32
//   atau terminal web; perintah dari web disaring oleh webCommandAllowed).
//   UART          jumlah pesan terkirim/dilewati, perintah diterima, pesan terakhir
//   PIDSRC [POT]  lihat sumber gain / paksa kembali ke potensiometer
// =============================================================================
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "Watchdog.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "BalanceControl.h"
#include "Safety.h"
#include "Communication.h"
#include "Storage.h"

static char    cmdBuf[24];
static uint8_t cmdLen      = 0;
static bool    cmdOverflow = false;
static bool    motorsReady = false;   // hasil motorsInit()
static bool    streamOn    = false;   // cetak data IMU berkala
static bool    encStreamOn = false;   // cetak data encoder berkala
static bool    encOk       = false;   // hasil encInit()
static bool    pidStreamOn = false;   // cetak data PID berkala
static bool     gyroCalPending = false;  // diminta tombol, menunggu tombol dilepas
static uint32_t gyroCalWaitMs  = 0;

// ---------------------------------------------------------------------------
// LED status: menyala terus = ARMED, kedip lambat (500 ms) = disarm,
// kedip cepat (100 ms) = TRIPPED (dimatikan safety), sangat cepat (50 ms) = init PWM gagal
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

// ---------------------------------------------------------------------------
// Keluaran teks
// ---------------------------------------------------------------------------
inline void printHelp() {
  con.println(F("--- PERINTAH MOTOR (RODA TERANGKAT) ---"));
  con.println(F("(ARM = tekan PB10 0,3-3 dtk lalu lepas; ARM Serial hanya bila ARM_FROM_SERIAL=1)"));
  con.println(F("Tahan PB10 >= 3 dtk = kalibrasi gyro (bila belum) atau titik 0"));
  con.println(F("DISARM | X matikan + nonaktifkan motor"));
  con.println(F("S          stop (coast), tetap ARM"));
  con.println(F("L <pct>    motor kiri,  -100..100"));
  con.println(F("R <pct>    motor kanan, -100..100"));
  con.println(F("B <pct>    kedua motor"));
  con.println(F("BRAKE      rem kedua motor"));
  con.println(F("DUTY <pct> lihat/ubah batas duty (hanya saat tidak ARMED)"));
  con.println(F("?          status motor"));
  con.println(F("--- PERINTAH IMU ---"));
  con.println(F("SCAN       pindai bus I2C"));
  con.println(F("IMU        status IMU"));
  con.println(F("STREAM     hidup/mati cetak data IMU"));
  con.println(F("CAL        kalibrasi bias gyro (robot diam)"));
  con.println(F("ZERO       lihat koreksi; 'ZERO CAL' kalibrasi, 'ZERO RESET' hapus"));
  con.println(F("STATS      statistik waktu, lalu reset"));
  con.println(F("REINIT     inisialisasi ulang IMU (ditolak bila ARMED)"));
  con.println(F("--- PERINTAH ENCODER ---"));
  con.println(F("ENC        cetak sekali (hitungan, putaran, rpm, mm/s)"));
  con.println(F("ENCS       hidup/mati cetak encoder berkala"));
  con.println(F("ENCZERO    nol-kan hitungan"));
  con.println(F("--- SAFETY / SUDUT ---"));
  con.println(F("SAFE       status safety dan filter sudut"));
  con.println(F("--- PERINTAH PID ---"));
  con.println(F("PID        cetak sekali (pot, gain, error, suku, keluaran)"));
  con.println(F("PIDS       hidup/mati cetak PID berkala"));
  con.println(F("SP <deg>   ubah titik seimbang (disimpan saat motor tidak aktif)"));
  con.println(F("PIDSRC     lihat sumber gain; 'PIDSRC POT' kembali ke potensiometer"));
  con.println(F("--- BATERAI / WATCHDOG ---"));
  con.println(F("BAT        tegangan baterai dan ambang"));
  con.println(F("UART       status telemetri ke ESP32 dan pesan terakhir"));
#if WDG_TEST_CMD
  con.println(F("HANG       sengaja macet (uji watchdog, roda terangkat)"));
#endif
}

inline void printThreshold(float v) {
  if (v > 0.0f) { con.print(v, 2); con.print('V'); }
  else          con.print(F("BELUM DIISI"));
}

inline void printBattery() {
  if (!VBAT_MONITOR_ENABLE) { con.println(F("[BAT] monitor dimatikan (VBAT_MONITOR_ENABLE=0)")); return; }
  con.print(F("[BAT] V="));        con.print(vbatV, 2);
  if (vbatV < VBAT_PRESENT_MIN_V) con.print(F("V (tidak tersambung?)"));
  else { con.print(F("V rata2/sel=")); con.print(vbatV / 2.0f, 2); con.print('V'); }
  con.print(F(" warn="));          printThreshold(VBAT_WARN_V);
  con.print(F(" cutoff="));        printThreshold(VBAT_CUTOFF_V);
  con.print(F(" low="));           con.print(vbatLow ? 1 : 0);
  con.print(F(" faktorKal="));     con.println(VBAT_CAL_FACTOR, 4);
}

inline void printPidLine() {
  con.print(BALANCE_OUTPUT_ENABLE ? F("[PID out=ON ] ") : F("[PID out=OFF] "));
  con.print(F("pot="));    con.print(potPos[0] * 100.0f, 0);
  con.print('/');          con.print(potPos[1] * 100.0f, 0);
  con.print('/');          con.print(potPos[2] * 100.0f, 0);
  con.print(F("% src="));  con.print(pidSource == PID_SRC_WEB ? F("WEB") : F("POT"));
  con.print(F(" Kp="));    con.print(pidKp, 2);
  con.print(F(" Ki="));    con.print(pidKi, 2);
  con.print(F(" Kd="));    con.print(pidKd, 3);
  con.print(F(" sp="));    con.print(pidSetpointDeg, 2);
  con.print(F(" err="));   con.print(pidErrorDeg, 2);
  con.print(F(" P="));     con.print(pidPTerm, 1);
  con.print(F(" I="));     con.print(pidITerm, 1);
  con.print(F(" D="));     con.print(pidDTerm, 1);
  con.print(F(" out="));   con.print(pidOutputPct, 1);
  con.print(F("% motor="));con.print(pidDrivePct, 1);
  con.println('%');
}

inline const __FlashStringHelper *safetyStateText() {
  switch (safetyState) {
    case SAFETY_ARMED:   return F("ARMED");
    case SAFETY_TRIPPED: return F("TRIPPED");
    default:             return F("DISARMED");
  }
}

inline const __FlashStringHelper *safetyReasonText(SafetyReason r) {
  switch (r) {
    case SAFE_REASON_MANUAL:        return F("manual (DISARM/X)");
    case SAFE_REASON_FALL:          return F("JATUH (|pitch| > batas)");
    case SAFE_REASON_IMU_STALE:     return F("data IMU basi / gagal baca");
    case SAFE_REASON_ANGLE_INVALID: return F("sudut tidak valid (NaN/inf)");
    case SAFE_REASON_DRIVER_FAULT:  return F("fault driver");
    case SAFE_REASON_BATTERY:       return F("baterai rendah");
    default:                        return F("-");
  }
}

inline const __FlashStringHelper *armResultText(ArmResult r) {
  switch (r) {
    case ARM_OK:               return F("OK");
    case ARM_NO_PWM:           return F("PWM motor gagal diinisialisasi");
    case ARM_IMU_NOT_READY:    return F("IMU belum siap (ketik IMU)");
    case ARM_IMU_STALE:        return F("tidak ada data IMU layak yang baru");
    case ARM_FILTER_NOT_READY: return F("sudut belum tersedia (tunggu sebentar, robot diam)");
    case ARM_NOT_CALIBRATED:   return F("gyro belum dikalibrasi (tahan tombol 3 dtk atau CAL, robot diam)");
    case ARM_CAL_RUNNING:      return F("kalibrasi sedang berjalan, tunggu ~1 detik");
    case ARM_ANGLE_TOO_LARGE:  return F("robot terlalu miring (batas ARM_MAX_ANGLE_DEG)");
    case ARM_DRIVER_FAULT:     return F("driver melaporkan FAULT");
    case ARM_BATTERY_LOW:      return F("baterai di bawah cutoff (ketik BAT)");
    default:                   return F("ARM gagal");
  }
}

inline void printSafetyStatus() {
  con.print(F("[SAFETY] state="));   con.print(safetyStateText());
  con.print(F(" lastReason="));      con.print(safetyReasonText(safetyTripReason));
  con.print(F(" trips="));           con.print(safetyTripCount);
  con.print(F(" fall>"));            con.print(FALL_ANGLE_DEG, 1);
  con.print(F("deg armMax="));       con.print(ARM_MAX_ANGLE_DEG, 1);
  con.print(F("deg button="));       con.print(btnStable ? F("TERTEKAN") : F("lepas"));
  con.print(F(" btnReady="));        con.println(btnSeenReleased ? 1 : 0);
  con.print(F("[FILTER] ready="));   con.print(balFilterReady ? 1 : 0);
  con.print(F(" pitch="));           con.print(balPitchDeg, 2);
  con.print(F("deg rate="));         con.print(balPitchRateDps, 2);
  con.print(F("dps accTrusted="));   con.print(balAccTrusted ? 1 : 0);
  con.print(F(" updates="));         con.print(balUpdates);
  con.print(F(" accRejected="));     con.print(balAccRejected);
  con.print(F(" dtClamped="));       con.print(balDtClamped);
  con.print(F(" tau="));             con.print(FILTER_TAU_S, 3);
  con.print(F("s imuAge="));         con.print(safetyImuAgeUs());
  con.println(F("us"));
}

inline void printStatus() {
  con.print(F("[STATUS] ready=")); con.print(motorsReady ? 1 : 0);
  con.print(F(" armed="));         con.print(motorsArmed ? 1 : 0);
  con.print(F(" L="));             con.print(motorsCmdPct[MOTOR_LEFT], 1);
  con.print(F("% R="));            con.print(motorsCmdPct[MOTOR_RIGHT], 1);
  con.print(F("% max="));          con.print(motorsMaxDutyPct, 1);
  con.print(F("% pwm="));          con.print(motorPwmHz);
  con.print(F("Hz decay="));       con.print(MOTOR_SLOW_DECAY ? F("slow") : F("fast"));
  con.print(F(" stop="));          con.print(MOTOR_STOP_BRAKE ? F("brake") : F("coast"));
  con.print(F(" invL/R="));        con.print(MOTOR_L_INVERT); con.print('/'); con.print(MOTOR_R_INVERT);
  con.print(F(" sleep_pin="));     con.print(USE_DRV_SLEEP_PIN ? F("on") : F("off"));
  con.print(F(" fault_pin="));     con.print(USE_DRV_FAULT_PIN ? F("on") : F("off"));
  con.print(F(" timeout="));       con.print(MOTOR_CMD_TIMEOUT_MS);
  con.println(F("ms"));
  printSafetyStatus();
  printBattery();
  con.print(F("[WDG] aktif="));        con.print(wdgRunning ? 1 : 0);
  con.print(F(" resetOlehWatchdog=")); con.println(wdgResetDetected ? 1 : 0);
}

inline const __FlashStringHelper *imuInitText() {
  switch (imuInitStatus) {
    case IMU_INIT_OK:          return F("OK");
    case IMU_INIT_NO_DEVICE:   return F("GAGAL: tidak ada respons di 0x6A/0x6B (cek daya, kabel SDA/SCL, pin CS modul, pull-up)");
    case IMU_INIT_BAD_ID:      return F("GAGAL: WHO_AM_I tidak dikenal");
    case IMU_INIT_CFG_FAIL:    return F("GAGAL: konfigurasi register tidak tertulis/terbaca");
    case IMU_INIT_BAD_MAPPING: return F("GAGAL: IMU_ROBOT_*_SRC/SIGN di config.h tidak valid (harus permutasi, determinan +1)");
    default:                   return F("belum dijalankan");
  }
}

inline void printHex8(uint8_t v) {
  con.print(F("0x"));
  if (v < 0x10) con.print('0');
  con.print(v, HEX);
}

inline void printImuStatus() {
  con.print(F("[IMU] init="));  con.println(imuInitText());
  if (imuWhoAmI != 0 || imuAddr != 0) {
    con.print(F("[IMU] addr="));  printHex8(imuAddr);
    con.print(F(" who="));        printHex8(imuWhoAmI);
    con.print(F(" ("));
    con.print(imuWhoAmI == LSM_WHOAMI_LSM6DS3 ? F("LSM6DS3")
                 : imuWhoAmI == LSM_WHOAMI_LSM6DS3TR_C ? F("LSM6DS3TR-C") : F("tidak dikenal"));
    con.println(')');
  }
  con.print(F("[IMU] odr="));      con.print(IMU_ODR_HZ);
  con.print(F("Hz accel=+-"));     con.print(IMU_ACCEL_FS_G);
  con.print(F("g gyro=+-"));       con.print(IMU_GYRO_FS_DPS);
  con.print(F("dps period="));     con.print(IMU_READ_PERIOD_US);
  con.print(F("us i2c="));         con.print(IMU_I2C_CLOCK_HZ);
  con.print(F("Hz mapping="));     con.println(imuMappingValid() ? F("OK") : F("TIDAK VALID"));
  con.print(F("[IMU] reads="));    con.print(imuReadCount);
  con.print(F(" err="));           con.print(imuErrTotal);
  con.print(F(" errNow="));        con.print(imuErrConsecutive);
  con.print(F(" stuck="));         con.print(imuStuckEvents);
  con.print(F(" sat="));           con.print(imuSatEvents);
  con.print(F(" overruns="));      con.print(imuOverruns);
  con.print(F(" recoveries="));    con.print(imuRecoveries);
  con.print(F(" valid="));         con.print(imuValid ? 1 : 0);
  con.print(F(" flags="));         con.println(imuFlags);
  con.print(F("[IMU] cal="));      con.print(imuCalibrated ? F("ya") : F("belum"));
  con.print(F(" bias[dps] X="));   con.print(imuGyroBias[0], 3);
  con.print(F(" Y="));             con.print(imuGyroBias[1], 3);
  con.print(F(" Z="));             con.println(imuGyroBias[2], 3);
}

// Satu baris data. Accel/gyro: kerangka SENSOR (untuk menentukan pemetaan);
// pitch: kerangka ROBOT (hasil pemetaan di config.h).
inline void printImuLine() {
  con.print(imuValid ? F("[IMU OK ] a[g] X=") : F("[IMU BAD] a[g] X="));
  con.print(imu.accG[0], 3);
  con.print(F(" Y="));  con.print(imu.accG[1], 3);
  con.print(F(" Z="));  con.print(imu.accG[2], 3);
  con.print(F(" |a|=")); con.print(imuAccelMagnitudeG(), 3);
  con.print(F(" | g[dps] X=")); con.print(imu.gyroDps[0], 2);
  con.print(F(" Y="));  con.print(imu.gyroDps[1], 2);
  con.print(F(" Z="));  con.print(imu.gyroDps[2], 2);
  con.print(F(" | pitchAcc=")); con.print(imu.pitchAccDeg, 1);
  con.print(F("deg rate="));    con.print(imu.pitchRateDps, 2);
  con.print(F("dps | PITCH="));  con.print(balPitchDeg, 2);
  con.print(balFilterReady ? F("deg") : F("deg(belum siap)"));
  con.print(balAccTrusted ? F(" acc+") : F(" acc-"));
  con.print(F(" | T="));         con.print(imu.tempC, 1);
  con.print(F("C dt="));        con.print(imu.dtUs);
  con.println(F("us"));
}

inline void printEncSide(const __FlashStringHelper *name, EncSide s) {
  con.print(name);
  con.print(F(" cnt="));   con.print(encCount[s]);
  con.print(F(" turns=")); con.print(encWheelTurns(s), 3);
  con.print(F(" rpm="));   con.print(encRpm[s], 1);
  con.print(F(" mm/s="));  con.print(encSpeedMmS[s], 1);
}

inline void printEncLine() {
  if (!encOk) { con.println(F("[ENC] GAGAL diinisialisasi (cek pin/timer di config.h)")); return; }
  con.print(F("[ENC] "));
  printEncSide(F("L"), ENC_LEFT);
  con.print(F(" | "));
  printEncSide(F("R"), ENC_RIGHT);
  con.print(F(" | cpr="));  con.print(ENC_COUNTS_PER_WHEEL_REV, 0);
  con.print(F(" window=")); con.print(encWindowDtUs);
  con.println(F("us"));
}

inline void printImuStats() {
  con.print(F("[STATS] dt min="));
  con.print(imuDtMinUs == 0xFFFFFFFFu ? 0 : imuDtMinUs);
  con.print(F("us max="));       con.print(imuDtMaxUs);
  con.print(F("us (target "));   con.print(IMU_READ_PERIOD_US);
  con.print(F("us) baca-maks=")); con.print(imuReadMaxUs);
  con.print(F("us overruns="));  con.println(imuOverruns);
  imuResetTimingStats();
}

inline void cmdScan() {
  con.println(F("[SCAN] 0x08..0x77 ..."));
  uint8_t found = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    wdgKick();                       // pindai lama bila bus bermasalah
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      con.print(F("  ditemukan: ")); printHex8(a); con.println();
      found++;
    }
  }
  if (found == 0) con.println(F("  tidak ada perangkat (cek daya, SDA/SCL, pull-up)"));
}

// ---------------------------------------------------------------------------
// Parsing angka persen: hanya angka valid dan terbatas
// ---------------------------------------------------------------------------
inline bool parsePercent(const char *s, float &out) {
  if (s == nullptr) return false;
  char *end = nullptr;
  const double v = strtod(s, &end);
  if (end == s || *end != '\0') return false;
  if (!isfinite(v) || v < -100.0 || v > 100.0) return false;
  out = (float)v;
  return true;
}

// side: 'L', 'R' atau 'B' (kedua motor)
inline void cmdDrive(char side, const char *arg) {
  if (BALANCE_OUTPUT_ENABLE) { con.println(F("ERR: perintah manual ditolak, PID memegang motor")); return; }
  if (!motorsArmed) { con.println(F("ERR: motor belum ARM (tekan tombol PB10)")); return; }
  float pct;
  if (!parsePercent(arg, pct)) { con.println(F("ERR: format '<L|R|B> <-100..100>'")); return; }

  float applied = pct;
  if (side == 'L' || side == 'B') applied = motorsSet(MOTOR_LEFT,  pct);
  if (side == 'R' || side == 'B') applied = motorsSet(MOTOR_RIGHT, pct);

  con.print(F("OK ")); con.print(side); con.print('=');
  con.print(applied, 1); con.print('%');
  if (applied != pct) { con.print(F(" (dibatasi dari ")); con.print(pct, 1); con.print(')'); }
  con.println();
}

// ---------------------------------------------------------------------------
// Penanganan satu baris perintah
// ---------------------------------------------------------------------------
inline void handleCommand(char *line) {
  char *cmd = strtok(line, " \t");
  char *arg = strtok(nullptr, " \t");
  if (cmd == nullptr) return;
  for (char *p = cmd; *p; ++p) *p = (char)toupper((unsigned char)*p);

  if (strcmp(cmd, "X") == 0 || strcmp(cmd, "DISARM") == 0) {
    safetyManualDisarm();
    con.println(F("[DISARMED] motor mati"));
  } else if (strcmp(cmd, "S") == 0) {
    if (BALANCE_OUTPUT_ENABLE) {          // "stop" saat PID aktif = matikan sepenuhnya
      safetyManualDisarm();
      con.println(F("[DISARMED] S saat PID aktif = motor mati"));
    } else {
      motorsStop();
      con.println(F("OK stop"));
    }
  } else if (strcmp(cmd, "ARM") == 0) {
#if ARM_FROM_SERIAL
    const ArmResult r = safetyTryArm(motorsReady);
    if (r == ARM_OK) pidReset();
    if (r == ARM_OK) con.println(F("[ARMED] (via Serial) pastikan RODA TERANGKAT."));
    else { con.print(F("ERR: ARM ditolak: ")); con.println(armResultText(r)); }
#else
    con.println(F("ERR: ARM hanya lewat tombol PB10. Lihat ARM_FROM_SERIAL di config.h"));
#endif
  } else if (strcmp(cmd, "L") == 0) {
    cmdDrive('L', arg);
  } else if (strcmp(cmd, "R") == 0) {
    cmdDrive('R', arg);
  } else if (strcmp(cmd, "B") == 0) {
    cmdDrive('B', arg);
  } else if (strcmp(cmd, "DUTY") == 0) {
    if (arg != nullptr) {
      float pct;
      if (motorsArmed) con.println(F("ERR: DUTY ditolak saat ARMED (DISARM dulu)"));
      else if (!parsePercent(arg, pct) || !motorsSetMaxDuty(pct)) {
        con.print(F("ERR: format 'DUTY <persen>', rentang "));
        con.print(max((float)MOTOR_MIN_DUTY_LIMIT_PCT, (float)MOTOR_DEADBAND_PCT), 0);
        con.println(F("..100"));
      }
    }
    con.print(F("[DUTY] batas=")); con.print(motorsMaxDutyPct, 1); con.println('%');
  } else if (strcmp(cmd, "BRAKE") == 0) {
    if (BALANCE_OUTPUT_ENABLE) con.println(F("ERR: perintah manual ditolak, PID memegang motor"));
    else if (!motorsArmed) con.println(F("ERR: motor belum ARM (tekan tombol PB10)"));
    else { motorsBrake(); con.println(F("OK brake")); }
  } else if (strcmp(cmd, "?") == 0 || strcmp(cmd, "STATUS") == 0) {
    printStatus();
  } else if (strcmp(cmd, "SCAN") == 0) {
    // Pemindaian bisa lama bila bus I2C bermasalah: jangan saat motor hidup
    if (motorsArmed) con.println(F("ERR: SCAN ditolak saat ARMED (DISARM dulu)"));
    else             cmdScan();
  } else if (strcmp(cmd, "IMU") == 0) {
    printImuStatus();
  } else if (strcmp(cmd, "STREAM") == 0) {
    if (!imuReady) con.println(F("ERR: IMU belum siap (ketik IMU untuk detail)"));
    else { streamOn = !streamOn; con.println(streamOn ? F("OK stream ON") : F("OK stream OFF")); }
  } else if (strcmp(cmd, "CAL") == 0) {
    if (motorsArmed)             con.println(F("ERR: CAL ditolak saat ARMED (DISARM dulu)"));
    else if (zeroActive)         con.println(F("ERR: kalibrasi titik 0 sedang berjalan"));
    else if (imuCalStart())      con.println(F("[CAL] mulai. Jaga robot DIAM ~1 detik..."));
    else                         con.println(F("ERR: IMU belum siap"));
  } else if (strcmp(cmd, "ZERO") == 0) {
    if (arg != nullptr) {
      for (char *p = arg; *p; ++p) *p = (char)toupper((unsigned char)*p);
      if (strcmp(arg, "CAL") == 0) {
        if (zeroCalStart()) con.println(F("[ZERO] tahan robot TEGAK dan diam ~2 detik..."));
        else con.println(F("[ZERO] DITOLAK: ARMED, IMU belum siap, atau kalibrasi gyro berjalan"));
      }
      else if (strcmp(arg, "RESET") != 0) con.println(F("ERR: hanya 'ZERO', 'ZERO CAL', 'ZERO RESET'"));
      else if (motorsArmed || zeroActive) con.println(F("ERR: ditolak saat ARMED / kalibrasi"));
      else {
        imuPitchZeroDeg = 0.0f;
        balanceReset();
        storeRequestSave();
      }
    }
    con.print(F("[ZERO] koreksi=")); con.print(imuPitchZeroDeg, 2); con.println(F("deg"));
  } else if (strcmp(cmd, "STATS") == 0) {
    printImuStats();
  } else if (strcmp(cmd, "SAFE") == 0) {
    printSafetyStatus();
  } else if (strcmp(cmd, "PID") == 0) {
    printPidLine();
  } else if (strcmp(cmd, "PIDS") == 0) {
    pidStreamOn = !pidStreamOn;
    con.println(pidStreamOn ? F("OK PID stream ON") : F("OK PID stream OFF"));
  } else if (strcmp(cmd, "PIDSRC") == 0) {
    if (arg != nullptr) {
      for (char *p = arg; *p; ++p) *p = (char)toupper((unsigned char)*p);
      if (strcmp(arg, "POT") == 0) pidSetSource(PID_SRC_POT);
      else con.println(F("ERR: hanya 'PIDSRC POT' (nilai web dikirim dari web)"));
    }
    printPidLine();
  } else if (strcmp(cmd, "SP") == 0) {
    float sp;
    if (!parsePercent(arg, sp) || fabsf(sp) > PID_SETPOINT_LIMIT_DEG) {
      con.print(F("ERR: format 'SP <derajat>', batas +-"));
      con.println(PID_SETPOINT_LIMIT_DEG, 1);
    } else {
      pidSetpointDeg = sp;
      con.print(F("OK setpoint=")); con.print(pidSetpointDeg, 2); con.println(F("deg"));
      storeRequestSave();
      if (SP_SAVE_ENABLE && motorsArmed) con.println(F("[SP] akan disimpan setelah motor tidak aktif"));
    }
  } else if (strcmp(cmd, "BAT") == 0) {
    printBattery();
  } else if (strcmp(cmd, "UART") == 0) {
    con.print(F("[UART] baud="));   con.print(ESP_UART_BAUD);
    con.print(F(" terkirim="));     con.print(commSent);
    con.print(F(" dilewati="));     con.print(commDropped);
    con.print(F(" perintahDiterima=")); con.print(commRxGood);
    con.print(F(" rusak="));        con.println(commRxBad);
    con.print(F("[UART] terakhir: ")); con.print(commLine);   // sudah diakhiri '\n'
    con.println();
#if WDG_TEST_CMD
  } else if (strcmp(cmd, "HANG") == 0) {
    if (!wdgRunning) {               // tanpa watchdog, macet = motor terus jalan
      con.println(F("ERR: watchdog tidak aktif, HANG ditolak"));
    } else {
      con.println(F("[HANG] program sengaja macet; watchdog harus mereset..."));
      Serial.flush();
      while (true) { }
    }
#endif
  } else if (strcmp(cmd, "ENC") == 0) {
    encUpdate();
    printEncLine();
  } else if (strcmp(cmd, "ENCS") == 0) {
    if (!encOk) con.println(F("ERR: encoder belum siap"));
    else { encStreamOn = !encStreamOn; con.println(encStreamOn ? F("OK encoder stream ON") : F("OK encoder stream OFF")); }
  } else if (strcmp(cmd, "ENCZERO") == 0) {
    encZero();
    con.println(F("OK hitungan encoder = 0"));
  } else if (strcmp(cmd, "REINIT") == 0) {
    if (motorsArmed) {           // imuInit() memakai delay(); jangan saat motor hidup
      con.println(F("ERR: REINIT ditolak saat ARMED (DISARM dulu)"));
    } else {
      streamOn = false;
      imuInit();
      balanceReset();
      printImuStatus();
    }
  } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "H") == 0) {
    printHelp();
  } else {
    con.println(F("ERR: perintah tidak dikenal (ketik HELP)"));
  }
}

// Terminal web: hanya perintah yang tidak bisa ARM, menggerakkan motor, atau mengubah
// setpoint. Daftar IZIN (bukan daftar larang), jadi perintah baru otomatis tertolak.
inline bool webCommandAllowed(const char *line) {
  static const char *const ALLOWED[] = {
    "HELP", "H", "?", "STATUS", "SAFE", "IMU", "SCAN", "STREAM", "CAL", "STATS", "REINIT",
    "ZERO", "ENC", "ENCS", "ENCZERO", "BAT", "UART", "PID", "PIDS", "PIDSRC", "DUTY", "X", "DISARM"};
  while (*line == ' ' || *line == '\t') line++;
  char word[12];
  size_t n = 0;
  while (line[n] != '\0' && line[n] != ' ' && line[n] != '\t') {
    if (n >= sizeof(word) - 1) return false;
    word[n] = (char)toupper((unsigned char)line[n]);
    n++;
  }
  word[n] = '\0';
  for (const char *a : ALLOWED)
    if (strcmp(word, a) == 0) return true;
  return false;
}

// ---------------------------------------------------------------------------
// Baca Serial tanpa blocking, buffer tetap, tanpa String
// ---------------------------------------------------------------------------
inline void readSerial() {
  uint8_t budget = 64;   // batasi per putaran loop agar pemeriksaan safety tetap jalan
  while (budget-- > 0 && Serial.available() > 0) {
    const char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (cmdOverflow) {
        con.println(F("ERR: baris terlalu panjang, diabaikan"));
        cmdOverflow = false;
        cmdLen = 0;
      } else if (cmdLen > 0) {
        cmdBuf[cmdLen] = '\0';
        cmdLen = 0;
        handleCommand(cmdBuf);
      }
    } else if (!cmdOverflow) {
      if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c;
      else cmdOverflow = true;
    }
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
  con.println(F("=== STM32_Balancing - TAHAP 1-5 (motor, encoder, IMU, filter, PID) + safety jatuh ==="));
  con.println(BALANCE_OUTPUT_ENABLE ? F("PERHATIAN: keluaran PID ke motor AKTIF saat ARMED.")
                                       : F("Keluaran PID ke motor NONAKTIF (BALANCE_OUTPUT_ENABLE=0)."));
  con.println(F("MOTOR NONAKTIF. Roda harus TERANGKAT sebelum ARM. Ketik HELP."));
  if (!motorsReady) con.println(F("[ERROR] inisialisasi PWM TIM3 gagal - periksa pin di config.h"));
  if (wdgResetDetected) con.println(F("[WDG] PERINGATAN: reset sebelumnya disebabkan WATCHDOG (program sempat macet)."));
  vbatInit();
  if (VBAT_MONITOR_ENABLE && !(VBAT_CUTOFF_V > 0.0f))
    con.println(F("[BAT] PERINGATAN: VBAT_CUTOFF_V belum diisi, baterai TIDAK diproteksi STM32."));
  printStatus();

  encOk = encInit();            // TIM2 / TIM4 mode encoder; tidak menggerakkan apa pun
  if (!encOk) con.println(F("[ERROR] inisialisasi encoder gagal"));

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
  pidGainUpdate();                // gain bergerak bertahap menuju pot atau web
  vbatUpdate();
  bool newAngle = false;
  if (imuUpdate()) newAngle = balanceUpdate();
  safetyUpdate();
  if (newAngle) pidUpdate(safetyState == SAFETY_ARMED, (float)imu.dtUs * 1.0e-6f);
  if (safetyConsumeTrip()) {
    con.print(F("[TRIP] motor MATI dan terkunci. Alasan: "));
    con.print(safetyReasonText(safetyTripReason));
    con.print(F(", pitch="));
    con.print(safetyTripAngle, 1);
    con.println(F("deg. Hidupkan lagi dengan TOMBOL (PB10)."));
  }

  // 2) Tombol: ARM atau kalibrasi titik 0
  const ButtonEvent btn = safetyButtonPoll();
  if (btn == BTN_ZERO) {
    if (!imuCalibrated && imuReady && !motorsArmed) {
      gyroCalPending = true;
      gyroCalWaitMs  = millis();
      con.println(F("[CAL] lepas tombol, jaga robot DIAM ~2 detik..."));
    } else if (zeroCalStart())
      con.println(F("[ZERO] lepas tombol, tahan robot TEGAK dan diam ~2 detik..."));
    else
      con.println(F("[ZERO] DITOLAK: ARMED, IMU belum siap, atau kalibrasi gyro berjalan"));
  }
  if (gyroCalPending) {              // mulai setelah tombol dilepas dan guncangan hilang
    if (btnStable) {
      gyroCalWaitMs = millis();
    } else if ((uint32_t)(millis() - gyroCalWaitMs) >= (uint32_t)ZERO_CAL_SETTLE_MS) {
      gyroCalPending = false;
      if (motorsArmed || !imuCalStart()) con.println(F("[CAL] dibatalkan"));
    }
  }
  const ZeroResult zr = zeroCalUpdate(newAngle, btnStable);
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
  if (btn == BTN_ARM) {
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

  readSerial();
  commUpdate();                 // telemetri ke ESP32 + perintah PID; tidak pernah menunggu
  if (commCmdReady) {           // perintah dari Serial Monitor ESP32
    commCmdReady = false;
    con.print(F("> ")); con.println(commCmdLine);
    if (commCmdFromWeb && !webCommandAllowed(commCmdLine))
      con.println(F("ERR: perintah ini tidak diizinkan dari web"));
    else
      handleCommand(commCmdLine);
  }
  commConsoleDrain();           // balasan teks ke ESP32, sedikit demi sedikit
  if (commConsumeEvent()) {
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

  const StoreResult sr = storeService();   // hanya menulis bila diminta dan motor tidak aktif
  if (sr == STORE_SAVED) {
    con.print(F("[SP] tersimpan: ")); con.print(storeSavedSp, 2); con.println(F("deg"));
  } else if (sr == STORE_FAILED) {
    con.println(F("[SP] GAGAL menyimpan ke flash"));
  }

  if (motorsCheckTimeout()) {
    con.println(F("[TIMEOUT] tidak ada perintah baru -> motor berhenti (masih ARM)"));
  }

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

  if (streamOn) {
    static uint32_t lastPrintMs = 0;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastPrintMs) >= (uint32_t)IMU_PRINT_PERIOD_MS) {
      lastPrintMs = now;
      printImuLine();
    }
  }

  if (encStreamOn) {
    static uint32_t lastEncPrintMs = 0;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastEncPrintMs) >= (uint32_t)ENC_PRINT_PERIOD_MS) {
      lastEncPrintMs = now;
      printEncLine();
    }
  }

  if (pidStreamOn) {
    static uint32_t lastPidPrintMs = 0;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastPidPrintMs) >= (uint32_t)IMU_PRINT_PERIOD_MS) {
      lastPidPrintMs = now;
      printPidLine();
    }
  }

  if (vbatWarn) {
    static uint32_t lastWarnMs = 0;
    const uint32_t now = millis();
    if ((uint32_t)(now - lastWarnMs) >= (uint32_t)VBAT_WARN_PRINT_MS) {
      lastWarnMs = now;
      con.print(F("[BAT] PERINGATAN: tegangan rendah ")); con.print(vbatV, 2); con.println('V');
    }
  }

  ledUpdate();
}
