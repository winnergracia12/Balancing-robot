// =============================================================================
// Communication.h  -  STM32_Balancing
// UART ke ESP32-C3 lewat USART1 (PA9 TX, PA10 RX).
//   STM32 -> ESP32 : telemetri 10 Hz
//   ESP32 -> STM32 : perintah sumber PID dan gain, serta teks konsol
// Format pesan: docs/uart_protocol.md
//
// KESELAMATAN:
//  - Pesan "$C" hanya bisa mengubah sumber gain (pot/web) dan Kp/Ki/Kd web.
//  - Teks konsol dari terminal web disaring (webCommandAllowed di Commands.h): tidak bisa
//    ARM, menggerakkan motor, atau mengubah setpoint.
//  - Perintah harus lolos checksum, format ketat, dan batas PID_K*_MAX.
//  - Tidak pernah menunggu: bila buffer kirim tidak cukup, pesan DILEWATI.
//    (Uart::write() akan memblokir bila buffer penuh, karena itu diperiksa dulu.)
//  - ESP32 mati atau kabel lepas tidak menghentikan loop balancing.
//
// Buffer kirim diperbesar lewat build_opt.h (-DSERIAL_TX_BUFFER_SIZE=256).
// =============================================================================
#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"
#include "Console.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "Encoder.h"
#include "Battery.h"
#include "BalanceControl.h"
#include "Safety.h"

#if SERIAL_TX_BUFFER_SIZE < 230
  #error "SERIAL_TX_BUFFER_SIZE terlalu kecil: pastikan build_opt.h ada di folder sketch (lalu compile ulang)"
#endif

// Bit pada field flags
static const uint16_t TLM_FLAG_IMU_OK       = 0x01;
static const uint16_t TLM_FLAG_FILTER_READY = 0x02;
static const uint16_t TLM_FLAG_PID_OUTPUT   = 0x04;  // BALANCE_OUTPUT_ENABLE = 1
static const uint16_t TLM_FLAG_CALIBRATED   = 0x08;
static const uint16_t TLM_FLAG_ENCODER_OK   = 0x10;
static const uint16_t TLM_FLAG_VBAT_CUTOFF  = 0x20;  // ambang cutoff sudah diisi
static const uint16_t TLM_FLAG_VBAT_LOW     = 0x40;
static const uint16_t TLM_FLAG_PID_WEB      = 0x80;  // gain berasal dari web

static Uart     espSerial(PIN_ESP_UART_RX, PIN_ESP_UART_TX);   // USART1
static uint32_t commSeq     = 0;
static uint32_t commSent    = 0;
static uint32_t commDropped = 0;
static uint32_t commLastMs  = 0;
static char     commLine[220] = "";       // pesan terakhir (untuk perintah UART)

// Penerimaan perintah
static char     commRx[64];
static uint8_t  commRxLen    = 0;
static bool     commRxIn     = false;
static uint32_t commRxGood   = 0, commRxBad = 0;
static uint32_t commAckId    = 0;             // nomor perintah terakhir yang diproses
static uint8_t  commAckCode  = PID_CMD_NONE;  // hasilnya
static bool     commNewEvent = false;         // untuk dilaporkan ke Serial

// Perintah teks dari Serial Monitor ESP32 (jembatan)
static bool     commRxText      = false;      // baris yang sedang diterima berawalan '>'
static char     commCmdLine[32] = "";
static bool     commCmdReady    = false;
static bool     commCmdFromWeb  = false;      // baris berawalan '!' (terminal web)

// Float -> bilangan bulat berskala (tanpa printf float). NaN/inf menjadi 0.
inline long commScale(float v, float scale) {
  if (!isfinite(v)) return 0;
  float x = v * scale;
  if (x >  1.0e7f) x =  1.0e7f;
  if (x < -1.0e7f) x = -1.0e7f;
  return lroundf(x);
}

inline void commInit() {
  espSerial.begin(ESP_UART_BAUD);
  commLastMs = millis();
}

inline int commHexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

// s = isi setelah '$' tanpa newline: "C,1,id,cmd,a,b,c*CS". Isi s diubah.
//   cmd S : a = 0 (pot) / 1 (web)
//   cmd G : a = Kp x100, b = Ki x100, c = Kd x1000
// Return false bila pesan rusak (diabaikan tanpa balasan).
inline bool commHandleCommand(char *s) {
  char *star = strchr(s, '*');
  if (star == nullptr) return false;
  const int hi = commHexValue(star[1]);
  const int lo = (hi < 0) ? -1 : commHexValue(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') return false;
  uint8_t cs = 0;
  for (const char *p = s; p < star; ++p) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)((hi << 4) | lo)) return false;
  *star = '\0';

  char *tok[7];
  uint8_t n = 0;
  char *p = s;
  while (true) {
    if (n >= 7) return false;
    tok[n++] = p;
    char *comma = strchr(p, ',');
    if (comma == nullptr) break;
    *comma = '\0';
    p = comma + 1;
  }
  if (n != 7 || strcmp(tok[0], "C") != 0 || strcmp(tok[1], "1") != 0) return false;

  char *end = nullptr;
  const uint32_t id = (uint32_t)strtoul(tok[2], &end, 10);
  if (end == tok[2] || *end != '\0') return false;
  long v[3];
  for (uint8_t i = 0; i < 3; i++) {
    v[i] = strtol(tok[4 + i], &end, 10);
    if (end == tok[4 + i] || *end != '\0') return false;
  }

  PidCmdResult result = PID_CMD_BAD;
  if (strcmp(tok[3], "S") == 0) {
    if (v[0] == 0 || v[0] == 1) result = pidSetSource(v[0] == 1 ? PID_SRC_WEB : PID_SRC_POT);
  } else if (strcmp(tok[3], "G") == 0) {
    result = pidSetWebGains((float)v[0] / 100.0f, (float)v[1] / 100.0f, (float)v[2] / 1000.0f);
  }

  // Perintah yang dikirim ulang (id sama) tidak dilaporkan dua kali
  if (id != commAckId) commNewEvent = true;
  commAckId   = id;
  commAckCode = result;
  return true;
}

// Baca byte masuk tanpa menunggu. "$C..." = perintah PID; ">teks" = konsol USB ESP32;
// "!teks" = terminal web (dibatasi webCommandAllowed).
// Data lain dibuang (mis. log boot ESP32).
inline void commReceive() {
  uint8_t budget = 64;
  while (!commCmdReady && budget-- > 0 && espSerial.available() > 0) {
    const char c = (char)espSerial.read();
    if (c == '$') { commRxLen = 0; commRxIn = true; commRxText = false; continue; }
#if UART_CONSOLE_ENABLE
    if ((c == '>' || c == '!') && !commRxIn) {
      commRxLen = 0; commRxIn = true; commRxText = true;
      commCmdFromWeb = (c == '!');
      continue;
    }
#endif
    if (!commRxIn) continue;
    if (c == '\n' || c == '\r') {
      commRx[commRxLen] = '\0';
      commRxIn = false;
      if (commRxText) {
        if (commRxLen > 0 && commRxLen < sizeof(commCmdLine)) {
          strcpy(commCmdLine, commRx);
          commCmdReady = true;              // diproses loop() pada putaran yang sama
        }
      } else if (commHandleCommand(commRx)) commRxGood++;
      else commRxBad++;
    } else if (commRxLen < sizeof(commRx) - 1) {
      commRx[commRxLen++] = c;
    } else {
      commRxIn = false;                   // terlalu panjang: buang
      commRxBad++;
    }
  }
}

// true SEKALI setelah perintah baru diproses
inline bool commConsumeEvent() {
  const bool e = commNewEvent;
  commNewEvent = false;
  return e;
}

inline uint16_t commFlags() {
  uint16_t f = 0;
  if (imuReady && imuValid && safetyImuAgeUs() <= (uint32_t)IMU_FAULT_TIMEOUT_US) f |= TLM_FLAG_IMU_OK;
  if (balFilterReady)          f |= TLM_FLAG_FILTER_READY;
  if (BALANCE_OUTPUT_ENABLE)   f |= TLM_FLAG_PID_OUTPUT;
  if (imuCalibrated)           f |= TLM_FLAG_CALIBRATED;
  if (encReady)                f |= TLM_FLAG_ENCODER_OK;
  if (VBAT_CUTOFF_V > 0.0f)    f |= TLM_FLAG_VBAT_CUTOFF;
  if (vbatLow)                 f |= TLM_FLAG_VBAT_LOW;
  if (pidSource == PID_SRC_WEB) f |= TLM_FLAG_PID_WEB;
  return f;
}

// Kirim teks konsol ke ESP32, satu potongan per putaran, hanya bila muat.
//   "#teks\n" = akhir baris, "+teks\n" = baris berlanjut.
inline void commConsoleDrain() {
#if UART_CONSOLE_ENABLE
  char chunk[200];
  bool lineEnd = false;
  uint16_t consume = 0;
  const uint16_t n = con.peekChunk(chunk, sizeof(chunk), lineEnd, consume);
  if (n == 0 && !lineEnd) return;
  if (espSerial.availableForWrite() < (int)n + 2) return;
  espSerial.write((uint8_t)(lineEnd ? '#' : '+'));
  espSerial.write((const uint8_t *)chunk, (size_t)n);
  espSerial.write((uint8_t)'\n');
  con.consumeBytes(consume);
#endif
}

// Panggil tiap loop().
inline void commUpdate() {
#if ESP_TELEMETRY_ENABLE
  commReceive();

  const uint32_t now = millis();
  if ((uint32_t)(now - commLastMs) < (uint32_t)ESP_TELEMETRY_PERIOD_MS) return;
  commLastMs = now;

  const long vbatMv = VBAT_MONITOR_ENABLE ? commScale(vbatV, 1000.0f) : -1L;

  char body[210];
  const int n = snprintf(body, sizeof(body),
      "T,3,%lu,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%ld,%lu,%u,%ld,%ld,%ld",
      (unsigned long)commSeq,
      (unsigned)safetyState, (unsigned)safetyTripReason,
      commScale(balPitchDeg, 100.0f), commScale(balPitchRateDps, 10.0f),
      commScale(pidKp, 100.0f), commScale(pidKi, 100.0f), commScale(pidKd, 1000.0f),
      commScale(pidSetpointDeg, 100.0f), commScale(pidOutputPct, 10.0f),
      commScale(motorsCmdPct[MOTOR_LEFT], 10.0f), commScale(motorsCmdPct[MOTOR_RIGHT], 10.0f),
      commScale(encRpm[ENC_LEFT], 10.0f), commScale(encRpm[ENC_RIGHT], 10.0f),
      vbatMv, (unsigned)commFlags(),
      commScale(pidPTerm, 10.0f), commScale(pidITerm, 10.0f), commScale(pidDTerm, 10.0f),
      (unsigned long)commAckId, (unsigned)commAckCode,
      commScale(potKp, 100.0f), commScale(potKi, 100.0f), commScale(potKd, 1000.0f));
  if (n <= 0 || n >= (int)sizeof(body)) return;

  uint8_t cs = 0;
  for (int i = 0; i < n; i++) cs ^= (uint8_t)body[i];     // XOR seluruh isi antara '$' dan '*'

  const int m = snprintf(commLine, sizeof(commLine), "$%s*%02X\n", body, cs);
  if (m <= 0 || m >= (int)sizeof(commLine)) return;

  commSeq++;                                              // naik juga bila dilewati
  if (espSerial.availableForWrite() < m) { commDropped++; return; }
  espSerial.write((const uint8_t *)commLine, (size_t)m);
  commSent++;
#endif
}

#endif  // COMMUNICATION_H
