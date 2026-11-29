// =============================================================================
// Report.h  -  STM32_Balancing
// Fungsi cetak status ke Serial (dan salinannya ke ESP32 lewat 'con'). Hanya membaca
// keadaan; tidak mengubah apa pun, kecuali printImuStats() yang me-reset statistik.
// =============================================================================
#ifndef REPORT_H
#define REPORT_H

#include <Arduino.h>
#include "config.h"
#include "Console.h"
#include "Watchdog.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "Encoder.h"
#include "Battery.h"
#include "BalanceControl.h"
#include "Safety.h"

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
  if (!encReady) { con.println(F("[ENC] GAGAL diinisialisasi (cek pin/timer di config.h)")); return; }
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

#endif  // REPORT_H
