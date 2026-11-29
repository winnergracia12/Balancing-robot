// =============================================================================
// STM32_Balancing.ino  -  Robot balancing roda dua (STM32F411CEU6 Black Pill)
//
// TAHAP 1: Uji driver motor HW-627 lewat Serial Monitor.
// TAHAP 3: Uji IMU GY-LSM6DS3 (I2C) lewat Serial Monitor.
// TAHAP 4: Complementary filter sudut pitch (BalanceControl.h).
// TAHAP 6 (sebagian): motor MATI bila |pitch| > FALL_ANGLE_DEG (40 derajat), dan
//   ARM HANYA lewat tombol di PIN_BUTTON (Safety.h).
// TAHAP 5: PID dengan Kp/Ki/Kd dari potensiometer. Keluaran ke motor NONAKTIF kecuali
//   BALANCE_OUTPUT_ENABLE = 1 di config.h.
//   *** RODA HARUS TERANGKAT SELAMA SEMUA UJI MOTOR ***
//   Motor NONAKTIF saat boot. Setelah boot, JAGA ROBOT DIAM ~1 detik (kalibrasi gyro otomatis).
//
// Arduino IDE:
//   Board          : Generic STM32F4 series -> BlackPill F411CE
//   Upload method  : STM32CubeProgrammer (SWD)   (ST-Link)
//   USB support    : CDC (generic 'Serial' supersede U(S)ART)
//   Serial Monitor : 115200, line ending = "Newline"
//
// ARM: tahan tombol PIN_BUTTON (PB10 ke GND) selama BUTTON_HOLD_MS. Syarat: IMU
//   layak, sudut |pitch| <= ARM_MAX_ANGLE_DEG, gyro terkalibrasi. Perintah ARM lewat
//   Serial ditolak kecuali ARM_FROM_SERIAL = 1 di config.h.
//
// Perintah motor (tidak peka huruf besar/kecil):
//   ARM           (ditolak; ARM lewat tombol. Aktif hanya bila ARM_FROM_SERIAL = 1)
//   DISARM  | X   matikan motor dan nonaktifkan lagi (darurat, selalu boleh)
//   S             stop kedua motor (coast), tetap ARM
//   L <persen>    motor kiri,  -100..100  (dibatasi MOTOR_MAX_DUTY_PCT)
//   R <persen>    motor kanan, -100..100
//   B <persen>    kedua motor sekaligus
//   BRAKE         rem kedua motor
//   ?  | STATUS    status motor
// Tanpa perintah L/R/B baru, motor berhenti sendiri setelah MOTOR_CMD_TIMEOUT_MS.
//
// Perintah IMU:
//   SCAN          pindai bus I2C (alamat 0x08..0x77)
//   IMU           status IMU (identitas, konfigurasi, penghitung error)
//   STREAM        hidupkan/matikan cetak data IMU berkala
//   CAL           kalibrasi bias gyro (robot HARUS diam ~1 detik)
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
// UART ke ESP32 (tahap 7): telemetri keluar; dari web hanya sumber PID dan gain.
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
  const uint32_t  interval = !motorsReady ? 50 : (safetyState == SAFETY_TRIPPED ? 100 : 500);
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
  Serial.println(F("--- PERINTAH MOTOR (RODA TERANGKAT) ---"));
  Serial.println(F("(ARM = tahan tombol PB10; perintah ARM Serial hanya bila ARM_FROM_SERIAL=1)"));
  Serial.println(F("DISARM | X matikan + nonaktifkan motor"));
  Serial.println(F("S          stop (coast), tetap ARM"));
  Serial.println(F("L <pct>    motor kiri,  -100..100"));
  Serial.println(F("R <pct>    motor kanan, -100..100"));
  Serial.println(F("B <pct>    kedua motor"));
  Serial.println(F("BRAKE      rem kedua motor"));
  Serial.println(F("?          status motor"));
  Serial.println(F("--- PERINTAH IMU ---"));
  Serial.println(F("SCAN       pindai bus I2C"));
  Serial.println(F("IMU        status IMU"));
  Serial.println(F("STREAM     hidup/mati cetak data IMU"));
  Serial.println(F("CAL        kalibrasi bias gyro (robot diam)"));
  Serial.println(F("STATS      statistik waktu, lalu reset"));
  Serial.println(F("REINIT     inisialisasi ulang IMU (ditolak bila ARMED)"));
  Serial.println(F("--- PERINTAH ENCODER ---"));
  Serial.println(F("ENC        cetak sekali (hitungan, putaran, rpm, mm/s)"));
  Serial.println(F("ENCS       hidup/mati cetak encoder berkala"));
  Serial.println(F("ENCZERO    nol-kan hitungan"));
  Serial.println(F("--- SAFETY / SUDUT ---"));
  Serial.println(F("SAFE       status safety dan filter sudut"));
  Serial.println(F("--- PERINTAH PID ---"));
  Serial.println(F("PID        cetak sekali (pot, gain, error, suku, keluaran)"));
  Serial.println(F("PIDS       hidup/mati cetak PID berkala"));
  Serial.println(F("SP <deg>   ubah titik seimbang (disimpan saat motor tidak aktif)"));
  Serial.println(F("PIDSRC     lihat sumber gain; 'PIDSRC POT' kembali ke potensiometer"));
  Serial.println(F("--- BATERAI / WATCHDOG ---"));
  Serial.println(F("BAT        tegangan baterai dan ambang"));
  Serial.println(F("UART       status telemetri ke ESP32 dan pesan terakhir"));
#if WDG_TEST_CMD
  Serial.println(F("HANG       sengaja macet (uji watchdog, roda terangkat)"));
#endif
}

inline void printThreshold(float v) {
  if (v > 0.0f) { Serial.print(v, 2); Serial.print('V'); }
  else          Serial.print(F("BELUM DIISI"));
}

inline void printBattery() {
  if (!VBAT_MONITOR_ENABLE) { Serial.println(F("[BAT] monitor dimatikan (VBAT_MONITOR_ENABLE=0)")); return; }
  Serial.print(F("[BAT] V="));        Serial.print(vbatV, 2);
  if (vbatV < VBAT_PRESENT_MIN_V) Serial.print(F("V (tidak tersambung?)"));
  else { Serial.print(F("V rata2/sel=")); Serial.print(vbatV / 2.0f, 2); Serial.print('V'); }
  Serial.print(F(" warn="));          printThreshold(VBAT_WARN_V);
  Serial.print(F(" cutoff="));        printThreshold(VBAT_CUTOFF_V);
  Serial.print(F(" low="));           Serial.print(vbatLow ? 1 : 0);
  Serial.print(F(" faktorKal="));     Serial.println(VBAT_CAL_FACTOR, 4);
}

inline void printPidLine() {
  Serial.print(BALANCE_OUTPUT_ENABLE ? F("[PID out=ON ] ") : F("[PID out=OFF] "));
  Serial.print(F("pot="));    Serial.print(potPos[0] * 100.0f, 0);
  Serial.print('/');          Serial.print(potPos[1] * 100.0f, 0);
  Serial.print('/');          Serial.print(potPos[2] * 100.0f, 0);
  Serial.print(F("% src="));  Serial.print(pidSource == PID_SRC_WEB ? F("WEB") : F("POT"));
  Serial.print(F(" Kp="));    Serial.print(pidKp, 2);
  Serial.print(F(" Ki="));    Serial.print(pidKi, 2);
  Serial.print(F(" Kd="));    Serial.print(pidKd, 3);
  Serial.print(F(" sp="));    Serial.print(pidSetpointDeg, 2);
  Serial.print(F(" err="));   Serial.print(pidErrorDeg, 2);
  Serial.print(F(" P="));     Serial.print(pidPTerm, 1);
  Serial.print(F(" I="));     Serial.print(pidITerm, 1);
  Serial.print(F(" D="));     Serial.print(pidDTerm, 1);
  Serial.print(F(" out="));   Serial.print(pidOutputPct, 1);
  Serial.print(F("% motor="));Serial.print(pidDrivePct, 1);
  Serial.println('%');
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
    case ARM_NOT_CALIBRATED:   return F("gyro belum dikalibrasi (ketik CAL, robot diam)");
    case ARM_CAL_RUNNING:      return F("kalibrasi sedang berjalan, tunggu ~1 detik");
    case ARM_ANGLE_TOO_LARGE:  return F("robot terlalu miring (batas ARM_MAX_ANGLE_DEG)");
    case ARM_DRIVER_FAULT:     return F("driver melaporkan FAULT");
    case ARM_BATTERY_LOW:      return F("baterai di bawah cutoff (ketik BAT)");
    default:                   return F("ARM gagal");
  }
}

inline void printSafetyStatus() {
  Serial.print(F("[SAFETY] state="));   Serial.print(safetyStateText());
  Serial.print(F(" lastReason="));      Serial.print(safetyReasonText(safetyTripReason));
  Serial.print(F(" trips="));           Serial.print(safetyTripCount);
  Serial.print(F(" fall>"));            Serial.print(FALL_ANGLE_DEG, 1);
  Serial.print(F("deg armMax="));       Serial.print(ARM_MAX_ANGLE_DEG, 1);
  Serial.print(F("deg button="));       Serial.print(btnStable ? F("TERTEKAN") : F("lepas"));
  Serial.print(F(" btnReady="));        Serial.println(btnSeenReleased ? 1 : 0);
  Serial.print(F("[FILTER] ready="));   Serial.print(balFilterReady ? 1 : 0);
  Serial.print(F(" pitch="));           Serial.print(balPitchDeg, 2);
  Serial.print(F("deg rate="));         Serial.print(balPitchRateDps, 2);
  Serial.print(F("dps accTrusted="));   Serial.print(balAccTrusted ? 1 : 0);
  Serial.print(F(" updates="));         Serial.print(balUpdates);
  Serial.print(F(" accRejected="));     Serial.print(balAccRejected);
  Serial.print(F(" dtClamped="));       Serial.print(balDtClamped);
  Serial.print(F(" tau="));             Serial.print(FILTER_TAU_S, 3);
  Serial.print(F("s imuAge="));         Serial.print(safetyImuAgeUs());
  Serial.println(F("us"));
}

inline void printStatus() {
  Serial.print(F("[STATUS] ready=")); Serial.print(motorsReady ? 1 : 0);
  Serial.print(F(" armed="));         Serial.print(motorsArmed ? 1 : 0);
  Serial.print(F(" L="));             Serial.print(motorsCmdPct[MOTOR_LEFT], 1);
  Serial.print(F("% R="));            Serial.print(motorsCmdPct[MOTOR_RIGHT], 1);
  Serial.print(F("% max="));          Serial.print(MOTOR_MAX_DUTY_PCT, 1);
  Serial.print(F("% pwm="));          Serial.print(motorPwmHz);
  Serial.print(F("Hz decay="));       Serial.print(MOTOR_SLOW_DECAY ? F("slow") : F("fast"));
  Serial.print(F(" stop="));          Serial.print(MOTOR_STOP_BRAKE ? F("brake") : F("coast"));
  Serial.print(F(" invL/R="));        Serial.print(MOTOR_L_INVERT); Serial.print('/'); Serial.print(MOTOR_R_INVERT);
  Serial.print(F(" sleep_pin="));     Serial.print(USE_DRV_SLEEP_PIN ? F("on") : F("off"));
  Serial.print(F(" fault_pin="));     Serial.print(USE_DRV_FAULT_PIN ? F("on") : F("off"));
  Serial.print(F(" timeout="));       Serial.print(MOTOR_CMD_TIMEOUT_MS);
  Serial.println(F("ms"));
  printSafetyStatus();
  printBattery();
  Serial.print(F("[WDG] aktif="));        Serial.print(wdgRunning ? 1 : 0);
  Serial.print(F(" resetOlehWatchdog=")); Serial.println(wdgResetDetected ? 1 : 0);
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
  Serial.print(F("0x"));
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

inline void printImuStatus() {
  Serial.print(F("[IMU] init="));  Serial.println(imuInitText());
  if (imuWhoAmI != 0 || imuAddr != 0) {
    Serial.print(F("[IMU] addr="));  printHex8(imuAddr);
    Serial.print(F(" who="));        printHex8(imuWhoAmI);
    Serial.print(F(" ("));
    Serial.print(imuWhoAmI == LSM_WHOAMI_LSM6DS3 ? F("LSM6DS3")
                 : imuWhoAmI == LSM_WHOAMI_LSM6DS3TR_C ? F("LSM6DS3TR-C") : F("tidak dikenal"));
    Serial.println(')');
  }
  Serial.print(F("[IMU] odr="));      Serial.print(IMU_ODR_HZ);
  Serial.print(F("Hz accel=+-"));     Serial.print(IMU_ACCEL_FS_G);
  Serial.print(F("g gyro=+-"));       Serial.print(IMU_GYRO_FS_DPS);
  Serial.print(F("dps period="));     Serial.print(IMU_READ_PERIOD_US);
  Serial.print(F("us i2c="));         Serial.print(IMU_I2C_CLOCK_HZ);
  Serial.print(F("Hz mapping="));     Serial.println(imuMappingValid() ? F("OK") : F("TIDAK VALID"));
  Serial.print(F("[IMU] reads="));    Serial.print(imuReadCount);
  Serial.print(F(" err="));           Serial.print(imuErrTotal);
  Serial.print(F(" errNow="));        Serial.print(imuErrConsecutive);
  Serial.print(F(" stuck="));         Serial.print(imuStuckEvents);
  Serial.print(F(" sat="));           Serial.print(imuSatEvents);
  Serial.print(F(" overruns="));      Serial.print(imuOverruns);
  Serial.print(F(" recoveries="));    Serial.print(imuRecoveries);
  Serial.print(F(" valid="));         Serial.print(imuValid ? 1 : 0);
  Serial.print(F(" flags="));         Serial.println(imuFlags);
  Serial.print(F("[IMU] cal="));      Serial.print(imuCalibrated ? F("ya") : F("belum"));
  Serial.print(F(" bias[dps] X="));   Serial.print(imuGyroBias[0], 3);
  Serial.print(F(" Y="));             Serial.print(imuGyroBias[1], 3);
  Serial.print(F(" Z="));             Serial.println(imuGyroBias[2], 3);
}

// Satu baris data. Accel/gyro: kerangka SENSOR (untuk menentukan pemetaan);
// pitch: kerangka ROBOT (hasil pemetaan di config.h).
inline void printImuLine() {
  Serial.print(imuValid ? F("[IMU OK ] a[g] X=") : F("[IMU BAD] a[g] X="));
  Serial.print(imu.accG[0], 3);
  Serial.print(F(" Y="));  Serial.print(imu.accG[1], 3);
  Serial.print(F(" Z="));  Serial.print(imu.accG[2], 3);
  Serial.print(F(" |a|=")); Serial.print(imuAccelMagnitudeG(), 3);
  Serial.print(F(" | g[dps] X=")); Serial.print(imu.gyroDps[0], 2);
  Serial.print(F(" Y="));  Serial.print(imu.gyroDps[1], 2);
  Serial.print(F(" Z="));  Serial.print(imu.gyroDps[2], 2);
  Serial.print(F(" | pitchAcc=")); Serial.print(imu.pitchAccDeg, 1);
  Serial.print(F("deg rate="));    Serial.print(imu.pitchRateDps, 2);
  Serial.print(F("dps | PITCH="));  Serial.print(balPitchDeg, 2);
  Serial.print(balFilterReady ? F("deg") : F("deg(belum siap)"));
  Serial.print(balAccTrusted ? F(" acc+") : F(" acc-"));
  Serial.print(F(" | T="));         Serial.print(imu.tempC, 1);
  Serial.print(F("C dt="));        Serial.print(imu.dtUs);
  Serial.println(F("us"));
}

inline void printEncSide(const __FlashStringHelper *name, EncSide s) {
  Serial.print(name);
  Serial.print(F(" cnt="));   Serial.print(encCount[s]);
  Serial.print(F(" turns=")); Serial.print(encWheelTurns(s), 3);
  Serial.print(F(" rpm="));   Serial.print(encRpm[s], 1);
  Serial.print(F(" mm/s="));  Serial.print(encSpeedMmS[s], 1);
}

inline void printEncLine() {
  if (!encOk) { Serial.println(F("[ENC] GAGAL diinisialisasi (cek pin/timer di config.h)")); return; }
  Serial.print(F("[ENC] "));
  printEncSide(F("L"), ENC_LEFT);
  Serial.print(F(" | "));
  printEncSide(F("R"), ENC_RIGHT);
  Serial.print(F(" | cpr="));  Serial.print(ENC_COUNTS_PER_WHEEL_REV, 0);
  Serial.print(F(" window=")); Serial.print(encWindowDtUs);
  Serial.println(F("us"));
}

inline void printImuStats() {
  Serial.print(F("[STATS] dt min="));
  Serial.print(imuDtMinUs == 0xFFFFFFFFu ? 0 : imuDtMinUs);
  Serial.print(F("us max="));       Serial.print(imuDtMaxUs);
  Serial.print(F("us (target "));   Serial.print(IMU_READ_PERIOD_US);
  Serial.print(F("us) baca-maks=")); Serial.print(imuReadMaxUs);
  Serial.print(F("us overruns="));  Serial.println(imuOverruns);
  imuResetTimingStats();
}

inline void cmdScan() {
  Serial.println(F("[SCAN] 0x08..0x77 ..."));
  uint8_t found = 0;
  for (uint8_t a = 0x08; a <= 0x77; a++) {
    wdgKick();                       // pindai lama bila bus bermasalah
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      Serial.print(F("  ditemukan: ")); printHex8(a); Serial.println();
      found++;
    }
  }
  if (found == 0) Serial.println(F("  tidak ada perangkat (cek daya, SDA/SCL, pull-up)"));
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
  if (BALANCE_OUTPUT_ENABLE) { Serial.println(F("ERR: perintah manual ditolak, PID memegang motor")); return; }
  if (!motorsArmed) { Serial.println(F("ERR: motor belum ARM (tahan tombol PB10)")); return; }
  float pct;
  if (!parsePercent(arg, pct)) { Serial.println(F("ERR: format '<L|R|B> <-100..100>'")); return; }

  float applied = pct;
  if (side == 'L' || side == 'B') applied = motorsSet(MOTOR_LEFT,  pct);
  if (side == 'R' || side == 'B') applied = motorsSet(MOTOR_RIGHT, pct);

  Serial.print(F("OK ")); Serial.print(side); Serial.print('=');
  Serial.print(applied, 1); Serial.print('%');
  if (applied != pct) { Serial.print(F(" (dibatasi dari ")); Serial.print(pct, 1); Serial.print(')'); }
  Serial.println();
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
    Serial.println(F("[DISARMED] motor mati"));
  } else if (strcmp(cmd, "S") == 0) {
    if (BALANCE_OUTPUT_ENABLE) {          // "stop" saat PID aktif = matikan sepenuhnya
      safetyManualDisarm();
      Serial.println(F("[DISARMED] S saat PID aktif = motor mati"));
    } else {
      motorsStop();
      Serial.println(F("OK stop"));
    }
  } else if (strcmp(cmd, "ARM") == 0) {
#if ARM_FROM_SERIAL
    const ArmResult r = safetyTryArm(motorsReady);
    if (r == ARM_OK) pidReset();
    if (r == ARM_OK) Serial.println(F("[ARMED] (via Serial) pastikan RODA TERANGKAT."));
    else { Serial.print(F("ERR: ARM ditolak: ")); Serial.println(armResultText(r)); }
#else
    Serial.println(F("ERR: ARM hanya lewat tombol (tahan PB10). Lihat ARM_FROM_SERIAL di config.h"));
#endif
  } else if (strcmp(cmd, "L") == 0) {
    cmdDrive('L', arg);
  } else if (strcmp(cmd, "R") == 0) {
    cmdDrive('R', arg);
  } else if (strcmp(cmd, "B") == 0) {
    cmdDrive('B', arg);
  } else if (strcmp(cmd, "BRAKE") == 0) {
    if (BALANCE_OUTPUT_ENABLE) Serial.println(F("ERR: perintah manual ditolak, PID memegang motor"));
    else if (!motorsArmed) Serial.println(F("ERR: motor belum ARM (tahan tombol PB10)"));
    else { motorsBrake(); Serial.println(F("OK brake")); }
  } else if (strcmp(cmd, "?") == 0 || strcmp(cmd, "STATUS") == 0) {
    printStatus();
  } else if (strcmp(cmd, "SCAN") == 0) {
    // Pemindaian bisa lama bila bus I2C bermasalah: jangan saat motor hidup
    if (motorsArmed) Serial.println(F("ERR: SCAN ditolak saat ARMED (DISARM dulu)"));
    else             cmdScan();
  } else if (strcmp(cmd, "IMU") == 0) {
    printImuStatus();
  } else if (strcmp(cmd, "STREAM") == 0) {
    if (!imuReady) Serial.println(F("ERR: IMU belum siap (ketik IMU untuk detail)"));
    else { streamOn = !streamOn; Serial.println(streamOn ? F("OK stream ON") : F("OK stream OFF")); }
  } else if (strcmp(cmd, "CAL") == 0) {
    if (motorsArmed)             Serial.println(F("ERR: CAL ditolak saat ARMED (DISARM dulu)"));
    else if (imuCalStart())      Serial.println(F("[CAL] mulai. Jaga robot DIAM ~1 detik..."));
    else                         Serial.println(F("ERR: IMU belum siap"));
  } else if (strcmp(cmd, "STATS") == 0) {
    printImuStats();
  } else if (strcmp(cmd, "SAFE") == 0) {
    printSafetyStatus();
  } else if (strcmp(cmd, "PID") == 0) {
    printPidLine();
  } else if (strcmp(cmd, "PIDS") == 0) {
    pidStreamOn = !pidStreamOn;
    Serial.println(pidStreamOn ? F("OK PID stream ON") : F("OK PID stream OFF"));
  } else if (strcmp(cmd, "PIDSRC") == 0) {
    if (arg != nullptr) {
      for (char *p = arg; *p; ++p) *p = (char)toupper((unsigned char)*p);
      if (strcmp(arg, "POT") == 0) pidSetSource(PID_SRC_POT);
      else Serial.println(F("ERR: hanya 'PIDSRC POT' (nilai web dikirim dari web)"));
    }
    printPidLine();
  } else if (strcmp(cmd, "SP") == 0) {
    float sp;
    if (!parsePercent(arg, sp) || fabsf(sp) > PID_SETPOINT_LIMIT_DEG) {
      Serial.print(F("ERR: format 'SP <derajat>', batas +-"));
      Serial.println(PID_SETPOINT_LIMIT_DEG, 1);
    } else {
      pidSetpointDeg = sp;
      Serial.print(F("OK setpoint=")); Serial.print(pidSetpointDeg, 2); Serial.println(F("deg"));
      storeRequestSave();
      if (SP_SAVE_ENABLE && motorsArmed) Serial.println(F("[SP] akan disimpan setelah motor tidak aktif"));
    }
  } else if (strcmp(cmd, "BAT") == 0) {
    printBattery();
  } else if (strcmp(cmd, "UART") == 0) {
    Serial.print(F("[UART] baud="));   Serial.print(ESP_UART_BAUD);
    Serial.print(F(" terkirim="));     Serial.print(commSent);
    Serial.print(F(" dilewati="));     Serial.print(commDropped);
    Serial.print(F(" perintahDiterima=")); Serial.print(commRxGood);
    Serial.print(F(" rusak="));        Serial.println(commRxBad);
    Serial.print(F("[UART] terakhir: ")); Serial.print(commLine);   // sudah diakhiri '\n'
    Serial.println();
#if WDG_TEST_CMD
  } else if (strcmp(cmd, "HANG") == 0) {
    if (!wdgRunning) {               // tanpa watchdog, macet = motor terus jalan
      Serial.println(F("ERR: watchdog tidak aktif, HANG ditolak"));
    } else {
      Serial.println(F("[HANG] program sengaja macet; watchdog harus mereset..."));
      Serial.flush();
      while (true) { }
    }
#endif
  } else if (strcmp(cmd, "ENC") == 0) {
    encUpdate();
    printEncLine();
  } else if (strcmp(cmd, "ENCS") == 0) {
    if (!encOk) Serial.println(F("ERR: encoder belum siap"));
    else { encStreamOn = !encStreamOn; Serial.println(encStreamOn ? F("OK encoder stream ON") : F("OK encoder stream OFF")); }
  } else if (strcmp(cmd, "ENCZERO") == 0) {
    encZero();
    Serial.println(F("OK hitungan encoder = 0"));
  } else if (strcmp(cmd, "REINIT") == 0) {
    if (motorsArmed) {           // imuInit() memakai delay(); jangan saat motor hidup
      Serial.println(F("ERR: REINIT ditolak saat ARMED (DISARM dulu)"));
    } else {
      streamOn = false;
      imuInit();
      balanceReset();
      printImuStatus();
    }
  } else if (strcmp(cmd, "HELP") == 0 || strcmp(cmd, "H") == 0) {
    printHelp();
  } else {
    Serial.println(F("ERR: perintah tidak dikenal (ketik HELP)"));
  }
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
        Serial.println(F("ERR: baris terlalu panjang, diabaikan"));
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

  Serial.println();
  Serial.println(F("=== STM32_Balancing - TAHAP 1-5 (motor, encoder, IMU, filter, PID) + safety jatuh ==="));
  Serial.println(BALANCE_OUTPUT_ENABLE ? F("PERHATIAN: keluaran PID ke motor AKTIF saat ARMED.")
                                       : F("Keluaran PID ke motor NONAKTIF (BALANCE_OUTPUT_ENABLE=0)."));
  Serial.println(F("MOTOR NONAKTIF. Roda harus TERANGKAT sebelum ARM. Ketik HELP."));
  if (!motorsReady) Serial.println(F("[ERROR] inisialisasi PWM TIM3 gagal - periksa pin di config.h"));
  if (wdgResetDetected) Serial.println(F("[WDG] PERINGATAN: reset sebelumnya disebabkan WATCHDOG (program sempat macet)."));
  vbatInit();
  if (VBAT_MONITOR_ENABLE && !(VBAT_CUTOFF_V > 0.0f))
    Serial.println(F("[BAT] PERINGATAN: VBAT_CUTOFF_V belum diisi, baterai TIDAK diproteksi STM32."));
  printStatus();

  encOk = encInit();            // TIM2 / TIM4 mode encoder; tidak menggerakkan apa pun
  if (!encOk) Serial.println(F("[ERROR] inisialisasi encoder gagal"));

  storeLoad();                  // titik seimbang tersimpan (bila ada)
  if (storeHasData) {
    Serial.print(F("[SP] memakai nilai tersimpan ")); Serial.print(pidSetpointDeg, 2);
    Serial.print(F("deg (config.h: ")); Serial.print((float)PID_SETPOINT_DEG, 2);
    Serial.println(F("deg)"));
  }

  pidInit();                    // ADC 12-bit, baca posisi awal potensiometer
  safetyInit();                 // tombol ARM; state awal DISARMED
  Serial.print(F("ARM hanya lewat tombol di PB10. Batas jatuh: "));
  Serial.print(FALL_ANGLE_DEG, 0);
  Serial.println(F(" derajat."));

  imuInit();                    // satu kali di setup (memakai delay), bukan di jalur kontrol
  printImuStatus();
#if IMU_AUTO_CAL_AT_BOOT
  if (imuCalStart()) Serial.println(F("[CAL] otomatis: JAGA ROBOT DIAM ~1 detik..."));
#endif

  commInit();                   // USART1 ke ESP32

  wdgStart();                   // TERAKHIR: setelah ini loop() wajib berjalan tepat waktu
  Serial.println(wdgRunning ? F("[WDG] watchdog aktif") : F("[WDG] PERINGATAN: watchdog TIDAK aktif"));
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
    Serial.print(F("[TRIP] motor MATI dan terkunci. Alasan: "));
    Serial.print(safetyReasonText(safetyTripReason));
    Serial.print(F(", pitch="));
    Serial.print(safetyTripAngle, 1);
    Serial.println(F("deg. Hidupkan lagi dengan TOMBOL (PB10)."));
  }

  // 2) Tombol ARM
  if (safetyButtonPoll()) {
    const ArmResult r = safetyTryArm(motorsReady);
    if (r == ARM_OK) {
      pidReset();                       // integral nol, soft-start diulang
      Serial.print(F("[ARMED] via tombol, pitch="));
      Serial.print(balPitchDeg, 1);
      Serial.println(F("deg. Pastikan RODA TERANGKAT saat uji."));
      printPidLine();                   // tampilkan gain yang dipakai
    } else {
      Serial.print(F("[ARM DITOLAK] "));
      Serial.println(armResultText(r));
    }
  }

  readSerial();
  commUpdate();                 // telemetri ke ESP32 + perintah PID; tidak pernah menunggu
  if (commConsumeEvent()) {
    Serial.print(F("[WEB] perintah PID, hasil="));
    Serial.print(commAckCode == PID_CMD_OK ? F("diterima") : F("DITOLAK"));
    Serial.print(F(" sumber="));
    Serial.print(pidSource == PID_SRC_WEB ? F("WEB") : F("POT"));
    if (pidSource == PID_SRC_WEB) {
      Serial.print(F(" target Kp=")); Serial.print(webKp, 2);
      Serial.print(F(" Ki="));        Serial.print(webKi, 2);
      Serial.print(F(" Kd="));        Serial.print(webKd, 3);
    }
    Serial.println();
  }

  const StoreResult sr = storeService();   // hanya menulis bila diminta dan motor tidak aktif
  if (sr == STORE_SAVED) {
    Serial.print(F("[SP] tersimpan: ")); Serial.print(storeSavedSp, 2); Serial.println(F("deg"));
  } else if (sr == STORE_FAILED) {
    Serial.println(F("[SP] GAGAL menyimpan ke flash"));
  }

  if (motorsCheckTimeout()) {
    Serial.println(F("[TIMEOUT] tidak ada perintah baru -> motor berhenti (masih ARM)"));
  }

  const uint8_t calRes = imuCalPoll();
  // Bias gyro berubah: filter mulai dari accel lagi. Tidak saat ARMED (tombol bisa
  // ditekan tepat pada putaran ketika kalibrasi selesai).
  if (calRes != 0 && !motorsArmed) balanceReset();
  if (calRes == 1) {
    Serial.print(F("[CAL] selesai. bias[dps] X=")); Serial.print(imuGyroBias[0], 3);
    Serial.print(F(" Y="));  Serial.print(imuGyroBias[1], 3);
    Serial.print(F(" Z="));  Serial.print(imuGyroBias[2], 3);
    Serial.print(F(" (rentang ")); Serial.print(imuCalRangeDps, 2); Serial.println(F(" dps)"));
  } else if (calRes == 2) {
    Serial.print(imuCalFail == 3 ? F("[CAL] GAGAL: rata-rata gyro terlalu besar")
                                 : F("[CAL] GAGAL: robot bergerak"));
    Serial.print(F(" (rentang="));  Serial.print(imuCalRangeDps, 2);
    Serial.print(F("dps ubahSudut=")); Serial.print(imuCalPitchChangeDeg, 2);
    Serial.print(F("deg rata2=")); Serial.print(imuCalMeanDps, 2);
    Serial.println(F("dps). Bias lama dipertahankan; ketik CAL dengan robot diam."));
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
      Serial.print(F("[BAT] PERINGATAN: tegangan rendah ")); Serial.print(vbatV, 2); Serial.println('V');
    }
  }

  ledUpdate();
}
