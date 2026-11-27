// =============================================================================
// Communication.h  -  ESP32C3_Communication
// Terima telemetri dari STM32 (satu arah). Format: docs/uart_protocol.md
//   $T,2,seq,state,reason,pitch,rate,kp,ki,kd,sp,out,mL,mR,rpmL,rpmR,vbat,flags,P,I,D*CS\n
// Pesan dengan checksum/format salah dibuang (mis. log boot, kabel mengambang).
// Parser memakai buffer tetap, tanpa String, tanpa blocking.
// =============================================================================
#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>
#include "config.h"

static const int TLM_FIELD_COUNT = 21;

struct Telemetry {
  uint32_t seq;
  uint8_t  state;      // 0 DISARMED, 1 ARMED, 2 TRIPPED
  uint8_t  reason;     // alasan pemutusan terakhir
  float    pitchDeg, rateDps;
  float    kp, ki, kd;
  float    setpointDeg;
  float    outPct;
  float    motorL, motorR;
  float    rpmL, rpmR;
  int32_t  vbatMv;     // -1 = monitor baterai dimatikan
  uint16_t flags;
  float    pTerm, iTerm, dTerm;   // sumbangan suku PID (% duty)
};

static HardwareSerial stmSerial(1);                      // UART1 lewat GPIO matrix
static portMUX_TYPE   telemetryMux = portMUX_INITIALIZER_UNLOCKED;
static Telemetry      telemetry    = {};
static bool           telemetryHave = false;
static uint32_t       telemetryRxMs = 0;
static uint32_t       commGood = 0, commBad = 0;

static char   rxLine[180];
static size_t rxLen     = 0;
static bool   rxInFrame = false;

inline int commHexValue(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

// s = isi setelah '$' tanpa newline, mis. "T,1,...*5A". Isi s diubah (tokenisasi).
inline bool commParseFrame(char *s, Telemetry &t) {
  char *star = strchr(s, '*');
  if (star == nullptr) return false;
  const int hi = commHexValue(star[1]);
  const int lo = (hi < 0) ? -1 : commHexValue(star[2]);
  if (hi < 0 || lo < 0 || star[3] != '\0') return false;

  uint8_t cs = 0;
  for (const char *p = s; p < star; ++p) cs ^= (uint8_t)*p;
  if (cs != (uint8_t)((hi << 4) | lo)) return false;
  *star = '\0';

  char *tok[TLM_FIELD_COUNT];
  int n = 0;
  char *p = s;
  while (true) {
    if (n >= TLM_FIELD_COUNT) return false;                // terlalu banyak field
    tok[n++] = p;
    char *comma = strchr(p, ',');
    if (comma == nullptr) break;
    *comma = '\0';
    p = comma + 1;
  }
  if (n != TLM_FIELD_COUNT) return false;
  if (strcmp(tok[0], "T") != 0 || strcmp(tok[1], "2") != 0) return false;   // jenis + versi

  char *end = nullptr;
  const unsigned long seq = strtoul(tok[2], &end, 10);
  if (end == tok[2] || *end != '\0') return false;

  long v[TLM_FIELD_COUNT] = {0};
  for (int i = 3; i < TLM_FIELD_COUNT; i++) {
    v[i] = strtol(tok[i], &end, 10);
    if (end == tok[i] || *end != '\0') return false;
  }
  if (v[3] < 0 || v[3] > 2 || v[4] < 0 || v[4] > 255) return false;

  t.seq         = (uint32_t)seq;
  t.state       = (uint8_t)v[3];
  t.reason      = (uint8_t)v[4];
  t.pitchDeg    = v[5]  / 100.0f;
  t.rateDps     = v[6]  / 10.0f;
  t.kp          = v[7]  / 100.0f;
  t.ki          = v[8]  / 100.0f;
  t.kd          = v[9]  / 1000.0f;
  t.setpointDeg = v[10] / 100.0f;
  t.outPct      = v[11] / 10.0f;
  t.motorL      = v[12] / 10.0f;
  t.motorR      = v[13] / 10.0f;
  t.rpmL        = v[14] / 10.0f;
  t.rpmR        = v[15] / 10.0f;
  t.vbatMv      = (int32_t)v[16];
  t.flags       = (uint16_t)v[17];
  t.pTerm       = v[18] / 10.0f;
  t.iTerm       = v[19] / 10.0f;
  t.dTerm       = v[20] / 10.0f;
  return true;
}

// Persen baterai perkiraan dari tegangan pack; -1 bila tidak diketahui.
// Dipakai web dashboard dan display.
inline int batteryPercent(int32_t packMv) {
  if (packMv < BATTERY_MIN_VALID_MV) return -1;
  const int cell = (int)(packMv / BATTERY_CELLS);
  if (cell <= BATTERY_TABLE_MV[0]) return 0;
  for (int i = 1; i < BATTERY_TABLE_LEN; i++) {
    if (cell <= BATTERY_TABLE_MV[i]) {
      const int v0 = BATTERY_TABLE_MV[i - 1],  v1 = BATTERY_TABLE_MV[i];
      const int p0 = BATTERY_TABLE_PCT[i - 1], p1 = BATTERY_TABLE_PCT[i];
      return p0 + (p1 - p0) * (cell - v0) / (v1 - v0);
    }
  }
  return 100;
}

inline void commInit() {
  stmSerial.setRxBufferSize(512);                         // sebelum begin()
  stmSerial.begin(STM_UART_BAUD, SERIAL_8N1, PIN_UART_RX, PIN_UART_TX);
}

// Panggil tiap loop()
inline void commUpdate() {
  int budget = 256;
  while (budget-- > 0 && stmSerial.available() > 0) {
    const char c = (char)stmSerial.read();
    if (c == '$') { rxLen = 0; rxInFrame = true; continue; }
    if (!rxInFrame) continue;

    if (c == '\n' || c == '\r') {
      rxLine[rxLen] = '\0';
      rxInFrame = false;
      Telemetry t = {};
      if (commParseFrame(rxLine, t)) {
        const uint32_t now = millis();
        portENTER_CRITICAL(&telemetryMux);                // dibaca juga oleh task web
        telemetry     = t;
        telemetryHave = true;
        telemetryRxMs = now;
        portEXIT_CRITICAL(&telemetryMux);
        commGood++;
      } else {
        commBad++;
      }
    } else if (rxLen < sizeof(rxLine) - 1) {
      rxLine[rxLen++] = c;
    } else {
      rxInFrame = false;                                  // terlalu panjang: buang
      commBad++;
    }
  }
}

// Salinan aman data terakhir. Return false bila belum pernah ada pesan valid.
inline bool commSnapshot(Telemetry &out, uint32_t &ageMs) {
  portENTER_CRITICAL(&telemetryMux);
  const bool     have = telemetryHave;
  const uint32_t rx   = telemetryRxMs;
  out = telemetry;
  portEXIT_CRITICAL(&telemetryMux);
  ageMs = have ? (uint32_t)(millis() - rx) : 0;
  return have;
}

#endif  // COMMUNICATION_H
