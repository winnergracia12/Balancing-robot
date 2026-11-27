// =============================================================================
// Communication.h  -  STM32_Balancing
// TAHAP 7 (satu arah): kirim telemetri ke ESP32-C3 lewat USART1 (PA9 TX, PA10 RX).
// Format pesan: docs/uart_protocol.md
//
// KESELAMATAN:
//  - STM32 TIDAK menerima perintah apa pun. Byte yang masuk (mis. log boot ESP32)
//    dibaca lalu dibuang. ESP32/web tidak bisa ARM, DISARM, atau mengubah PID.
//  - Tidak pernah menunggu: bila buffer kirim tidak cukup, pesan DILEWATI.
//    (Uart::write() akan memblokir bila buffer penuh, karena itu diperiksa dulu.)
//  - ESP32 mati atau kabel lepas tidak memengaruhi loop balancing.
//
// Buffer kirim diperbesar lewat build_opt.h (-DSERIAL_TX_BUFFER_SIZE=256).
// =============================================================================
#ifndef COMMUNICATION_H
#define COMMUNICATION_H

#include <Arduino.h>
#include "config.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "BalanceControl.h"
#include "Safety.h"

#if SERIAL_TX_BUFFER_SIZE < 200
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

static Uart     espSerial(PIN_ESP_UART_RX, PIN_ESP_UART_TX);   // USART1
static uint32_t commSeq     = 0;
static uint32_t commSent    = 0;
static uint32_t commDropped = 0;
static uint32_t commLastMs  = 0;
static char     commLine[180] = "";       // pesan terakhir (untuk perintah UART)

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

inline uint16_t commFlags() {
  uint16_t f = 0;
  if (imuReady && imuValid && safetyImuAgeUs() <= (uint32_t)IMU_FAULT_TIMEOUT_US) f |= TLM_FLAG_IMU_OK;
  if (balFilterReady)          f |= TLM_FLAG_FILTER_READY;
  if (BALANCE_OUTPUT_ENABLE)   f |= TLM_FLAG_PID_OUTPUT;
  if (imuCalibrated)           f |= TLM_FLAG_CALIBRATED;
  if (encReady)                f |= TLM_FLAG_ENCODER_OK;
  if (VBAT_CUTOFF_V > 0.0f)    f |= TLM_FLAG_VBAT_CUTOFF;
  if (vbatLow)                 f |= TLM_FLAG_VBAT_LOW;
  return f;
}

// Panggil tiap loop().
inline void commUpdate() {
#if ESP_TELEMETRY_ENABLE
  // Buang byte masuk: tidak ada perintah yang diterima.
  uint8_t budget = 32;
  while (budget-- > 0 && espSerial.available() > 0) (void)espSerial.read();

  const uint32_t now = millis();
  if ((uint32_t)(now - commLastMs) < (uint32_t)ESP_TELEMETRY_PERIOD_MS) return;
  commLastMs = now;

  const long vbatMv = VBAT_MONITOR_ENABLE ? commScale(vbatV, 1000.0f) : -1L;

  char body[170];
  const int n = snprintf(body, sizeof(body),
      "T,2,%lu,%u,%u,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%ld,%u,%ld,%ld,%ld",
      (unsigned long)commSeq,
      (unsigned)safetyState, (unsigned)safetyTripReason,
      commScale(balPitchDeg, 100.0f), commScale(balPitchRateDps, 10.0f),
      commScale(pidKp, 100.0f), commScale(pidKi, 100.0f), commScale(pidKd, 1000.0f),
      commScale(pidSetpointDeg, 100.0f), commScale(pidOutputPct, 10.0f),
      commScale(motorsCmdPct[MOTOR_LEFT], 10.0f), commScale(motorsCmdPct[MOTOR_RIGHT], 10.0f),
      commScale(encRpm[ENC_LEFT], 10.0f), commScale(encRpm[ENC_RIGHT], 10.0f),
      vbatMv, (unsigned)commFlags(),
      commScale(pidPTerm, 10.0f), commScale(pidITerm, 10.0f), commScale(pidDTerm, 10.0f));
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
