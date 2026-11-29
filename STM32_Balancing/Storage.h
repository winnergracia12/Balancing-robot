// =============================================================================
// Storage.h  -  STM32_Balancing
// Menyimpan titik seimbang (SP) dan koreksi titik 0 di flash agar tidak hilang saat reset.
//
// STM32F411 tidak punya EEPROM. Library <EEPROM.h> bawaan core meniru EEPROM pada
// SEKTOR FLASH TERAKHIR (sektor 7, 128 KB). Setiap penyimpanan MENGHAPUS sektor itu:
//   - CPU berhenti selama kira-kira 1-2 detik (bisa lebih), jadi HANYA boleh saat
//     motor TIDAK aktif. Bila SP diubah saat ARMED, penyimpanan ditunda.
//   - Watchdog diperpanjang sementara agar tidak mereset di tengah penghapusan.
//   - Siklus hapus flash terbatas (orde 10 ribu); jangan menyimpan otomatis berulang.
//
// Fungsi buffered dipakai (satu kali hapus per simpan); EEPROM.put() TIDAK dipakai
// karena menghapus sektor untuk setiap byte.
// =============================================================================
#ifndef STORAGE_H
#define STORAGE_H

#include <Arduino.h>
#include <EEPROM.h>
#include <string.h>
#include "config.h"
#include "Watchdog.h"
#include "MotorControl.h"
#include "BalanceControl.h"

static const uint32_t STORE_MAGIC = 0x42414C32;   // "BAL2"; ganti bila format berubah

struct StoredData {
  uint32_t magic;
  float    setpointDeg;
  float    pitchZeroDeg;
  uint32_t check;
};

enum StoreResult : uint8_t { STORE_IDLE = 0, STORE_SAVED, STORE_FAILED };

static bool  storeHasData  = false;    // ada data valid di flash
static float storeSavedSp   = 0.0f;    // nilai yang ada di flash
static float storeSavedZero = 0.0f;
static bool  storePending  = false;    // menunggu saat aman untuk menyimpan

inline uint32_t storeChecksum(const StoredData &d) {
  uint32_t sp = 0, zero = 0;
  memcpy(&sp,   &d.setpointDeg,  sizeof(sp));
  memcpy(&zero, &d.pitchZeroDeg, sizeof(zero));
  return d.magic ^ sp ^ (zero * 31u) ^ 0xA5A5A5A5u;
}

// Baca dari flash; true bila tanda pengenal, checksum dan rentang nilai benar
inline bool storeRead(StoredData &d) {
#if SP_SAVE_ENABLE
  uint8_t raw[sizeof(StoredData)];
  eeprom_buffer_fill();
  for (uint32_t i = 0; i < sizeof(raw); i++) raw[i] = eeprom_buffered_read_byte(i);
  memcpy(&d, raw, sizeof(d));
  return d.magic == STORE_MAGIC && d.check == storeChecksum(d) &&
         isfinite(d.setpointDeg) && fabsf(d.setpointDeg) <= PID_SETPOINT_LIMIT_DEG &&
         isfinite(d.pitchZeroDeg) && fabsf(d.pitchZeroDeg) <= ZERO_CAL_MAX_OFFSET_DEG;
#else
  (void)d;
  return false;
#endif
}

// Panggil sekali di setup(): pakai nilai tersimpan bila ada
inline void storeLoad() {
  StoredData d = {};
  storeHasData = storeRead(d);
  storePending = false;
  if (storeHasData) {
    storeSavedSp    = d.setpointDeg;
    storeSavedZero  = d.pitchZeroDeg;
    pidSetpointDeg  = d.setpointDeg;
    imuPitchZeroDeg = d.pitchZeroDeg;
  }
}

inline void storeRequestSave() {
#if SP_SAVE_ENABLE
  storePending = true;
#endif
}

// Panggil tiap loop(). Menyimpan hanya bila diminta DAN motor tidak aktif.
inline StoreResult storeService() {
#if SP_SAVE_ENABLE
  if (!storePending || motorsArmed) return STORE_IDLE;
  storePending = false;
  if (storeHasData && storeSavedSp == pidSetpointDeg &&
      storeSavedZero == imuPitchZeroDeg) return STORE_IDLE;               // tidak berubah

  StoredData d = {STORE_MAGIC, pidSetpointDeg, imuPitchZeroDeg, 0};
  d.check = storeChecksum(d);
  uint8_t raw[sizeof(StoredData)];
  memcpy(raw, &d, sizeof(d));

  wdgSetTimeout(STORE_WDG_TIMEOUT_US);       // penghapusan sektor lama
  eeprom_buffer_fill();
  for (uint32_t i = 0; i < sizeof(raw); i++) eeprom_buffered_write_byte(i, raw[i]);
  eeprom_buffer_flush();                     // hapus + tulis; CPU berhenti di sini
  wdgSetTimeout(WDG_TIMEOUT_US);

  StoredData r = {};                          // verifikasi dengan membaca ulang
  storeHasData = storeRead(r);
  if (!storeHasData) return STORE_FAILED;
  storeSavedSp   = r.setpointDeg;
  storeSavedZero = r.pitchZeroDeg;
  return (r.setpointDeg == d.setpointDeg && r.pitchZeroDeg == d.pitchZeroDeg) ? STORE_SAVED
                                                                             : STORE_FAILED;
#else
  return STORE_IDLE;
#endif
}

#endif  // STORAGE_H
