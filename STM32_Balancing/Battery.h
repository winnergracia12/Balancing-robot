// =============================================================================
// Battery.h  -  STM32_Balancing
// Tegangan baterai lewat pembagi ke PIN_ADC_VBAT. Dibaca periodik, di-low-pass, lalu
// dibandingkan dengan VBAT_WARN_V / VBAT_CUTOFF_V. Ambang 0.0 = fungsi itu nonaktif.
//   vbatLow : di bawah cutoff terus-menerus selama VBAT_CUTOFF_DELAY_MS; baru
//             hilang bila tegangan >= cutoff + VBAT_HYST_V.
// =============================================================================
#ifndef BATTERY_H
#define BATTERY_H

#include <Arduino.h>
#include "config.h"

static float    vbatV            = 0.0f;    // tegangan pack setelah filter
static bool     vbatWarn         = false;
static bool     vbatLow          = false;
static bool     vbatBelow        = false;
static uint32_t vbatBelowSinceMs = 0;
static uint32_t vbatLastMs       = 0;

// Satu pembacaan (rata-rata 4 sampel) dalam volt pack
inline float vbatReadNow() {
  uint32_t sum = 0;
  for (uint8_t i = 0; i < 4; i++) sum += (uint32_t)analogRead(PIN_ADC_VBAT);
  const float pinV = ((float)sum / 4.0f) / 4095.0f * VBAT_ADC_REF_V;
  return pinV * (VBAT_R_TOP_OHM + VBAT_R_BOTTOM_OHM) / VBAT_R_BOTTOM_OHM * VBAT_CAL_FACTOR;
}

inline void vbatInit() {
#if VBAT_MONITOR_ENABLE
  analogReadResolution(12);
  vbatV      = vbatReadNow();
  vbatLow    = (VBAT_CUTOFF_V > 0.0f) && (vbatV < VBAT_CUTOFF_V);
  vbatWarn   = (VBAT_WARN_V   > 0.0f) && (vbatV < VBAT_WARN_V);
  vbatBelow  = false;
  vbatLastMs = millis();
#endif
}

// Panggil tiap loop()
inline void vbatUpdate() {
#if VBAT_MONITOR_ENABLE
  const uint32_t now = millis();
  if ((uint32_t)(now - vbatLastMs) < (uint32_t)VBAT_READ_PERIOD_MS) return;
  vbatLastMs = now;
  vbatV += VBAT_FILTER_ALPHA * (vbatReadNow() - vbatV);

  vbatWarn = (VBAT_WARN_V > 0.0f) && (vbatV < VBAT_WARN_V);

  if (VBAT_CUTOFF_V > 0.0f) {
    if (vbatV < VBAT_CUTOFF_V) {
      if (!vbatBelow) { vbatBelow = true; vbatBelowSinceMs = now; }
      else if ((uint32_t)(now - vbatBelowSinceMs) >= (uint32_t)VBAT_CUTOFF_DELAY_MS) vbatLow = true;
    } else {
      vbatBelow = false;
      if (vbatV >= VBAT_CUTOFF_V + VBAT_HYST_V) vbatLow = false;
    }
  }
#endif
}

// ARM ditolak bila true
inline bool vbatBlocksArm() {
#if VBAT_MONITOR_ENABLE
  return (VBAT_CUTOFF_V > 0.0f) && (vbatLow || vbatV < VBAT_CUTOFF_V);
#else
  return false;
#endif
}

#endif  // BATTERY_H
