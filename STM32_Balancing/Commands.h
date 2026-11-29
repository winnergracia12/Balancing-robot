// =============================================================================
// Commands.h  -  STM32_Balancing
// Perintah teks dari USB Serial, Serial Monitor ESP32, dan terminal web.
//
// Perintah motor (tidak peka huruf besar/kecil):
//   ARM           ditolak; ARM lewat tombol (aktif hanya bila ARM_FROM_SERIAL = 1)
//   DISARM | X    matikan motor (selalu boleh)
//   S             stop kedua motor (coast), tetap ARM
//   L <persen>    motor kiri,  -100..100 (dibatasi batas duty, lihat DUTY)
//   R <persen>    motor kanan, -100..100
//   B <persen>    kedua motor
//   BRAKE         rem kedua motor
//   DUTY [persen] lihat/ubah batas duty (hanya saat tidak ARMED, tidak disimpan)
//   ? | STATUS    status keseluruhan
// Tanpa perintah L/R/B baru, motor berhenti sendiri setelah MOTOR_CMD_TIMEOUT_MS.
// Bila BALANCE_OUTPUT_ENABLE = 1: L/R/B/BRAKE ditolak, dan S = DISARM.
//
// IMU dan safety:
//   SCAN          pindai bus I2C (alamat 0x08..0x77)
//   IMU           status IMU (identitas, konfigurasi, penghitung error)
//   STREAM        hidup/mati cetak data IMU berkala
//   CAL           kalibrasi bias gyro (robot HARUS diam ~1 detik)
//   ZERO [CAL|RESET]  lihat / kalibrasi / hapus koreksi titik 0
//   STATS         statistik waktu (dt min/maks, lama baca), lalu di-reset
//   REINIT        inisialisasi ulang IMU tanpa reboot
//   SAFE          status safety dan filter sudut
//
// Encoder:
//   ENC           cetak sekali: hitungan, putaran roda, rpm, mm/s
//   ENCS          hidup/mati cetak encoder berkala
//   ENCZERO       nol-kan hitungan
//
// PID:
//   PID           cetak sekali: pot, gain, setpoint, error, suku P/I/D, keluaran
//   PIDS          hidup/mati cetak PID berkala
//   PIDSRC [POT]  lihat sumber gain / paksa kembali ke potensiometer
//   SP <derajat>  ubah titik seimbang (dibatasi +-PID_SETPOINT_LIMIT_DEG). Disimpan di
//                 flash saat motor tidak aktif (CPU berhenti 1-2 detik saat menyimpan)
//
// Lain-lain:
//   BAT           tegangan baterai, ambang, status
//   UART          penghitung pesan UART dan pesan telemetri terakhir
//   HANG          SENGAJA macet untuk menguji watchdog (WDG_TEST_CMD = 1)
//   HELP | H      daftar perintah
// =============================================================================
#ifndef COMMANDS_H
#define COMMANDS_H

#include <Arduino.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "Console.h"
#include "Watchdog.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "Encoder.h"
#include "BalanceControl.h"
#include "Safety.h"
#include "Communication.h"
#include "Storage.h"
#include "Report.h"

static char    cmdBuf[24];
static uint8_t cmdLen      = 0;
static bool    cmdOverflow = false;
static bool    streamOn    = false;   // cetak data IMU berkala (STREAM)
static bool    encStreamOn = false;   // cetak data encoder berkala (ENCS)
static bool    pidStreamOn = false;   // cetak data PID berkala (PIDS)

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

// ---------------------------------------------------------------------------
// Perintah
// ---------------------------------------------------------------------------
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
// Parsing angka -100..100: seluruh teks harus angka yang terbatas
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

inline void toUpperInPlace(char *s) {
  for (; *s; ++s) *s = (char)toupper((unsigned char)*s);
}

inline void cmdDuty(const char *arg) {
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
}

inline void cmdZero(char *arg) {
  if (arg != nullptr) {
    toUpperInPlace(arg);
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
}

inline void cmdPidSource(char *arg) {
  if (arg != nullptr) {
    toUpperInPlace(arg);
    if (strcmp(arg, "POT") == 0) pidSetSource(PID_SRC_POT);
    else con.println(F("ERR: hanya 'PIDSRC POT' (nilai web dikirim dari web)"));
  }
  printPidLine();
}

inline void cmdSetpoint(const char *arg) {
  float sp;
  if (!parsePercent(arg, sp) || fabsf(sp) > PID_SETPOINT_LIMIT_DEG) {
    con.print(F("ERR: format 'SP <derajat>', batas +-"));
    con.println(PID_SETPOINT_LIMIT_DEG, 1);
    return;
  }
  pidSetpointDeg = sp;
  con.print(F("OK setpoint=")); con.print(pidSetpointDeg, 2); con.println(F("deg"));
  storeRequestSave();
  if (SP_SAVE_ENABLE && motorsArmed) con.println(F("[SP] akan disimpan setelah motor tidak aktif"));
}

inline void cmdUartStatus() {
  con.print(F("[UART] baud="));   con.print(ESP_UART_BAUD);
  con.print(F(" terkirim="));     con.print(commSent);
  con.print(F(" dilewati="));     con.print(commDropped);
  con.print(F(" perintahDiterima=")); con.print(commRxGood);
  con.print(F(" rusak="));        con.println(commRxBad);
  con.print(F("[UART] terakhir: ")); con.print(commLine);   // sudah diakhiri '\n'
  con.println();
}

// ---------------------------------------------------------------------------
// Penanganan satu baris perintah
// ---------------------------------------------------------------------------
inline void handleCommand(char *line) {
  char *cmd = strtok(line, " \t");
  char *arg = strtok(nullptr, " \t");
  if (cmd == nullptr) return;
  toUpperInPlace(cmd);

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
    cmdDuty(arg);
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
    cmdZero(arg);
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
    cmdPidSource(arg);
  } else if (strcmp(cmd, "SP") == 0) {
    cmdSetpoint(arg);
  } else if (strcmp(cmd, "BAT") == 0) {
    printBattery();
  } else if (strcmp(cmd, "UART") == 0) {
    cmdUartStatus();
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
    if (!encReady) con.println(F("ERR: encoder belum siap"));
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

#endif  // COMMANDS_H
