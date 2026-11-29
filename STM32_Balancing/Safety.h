// =============================================================================
// Safety.h  -  STM32_Balancing
// Bagian dari TAHAP 6: aturan pemutusan motor dan ARM lewat tombol.
// Termasuk pemutusan karena baterai rendah (pembacaan di Sensors.h). Watchdog ada di
// Watchdog.h. Fault driver aktif hanya bila USE_DRV_FAULT_PIN = 1. Deteksi encoder
// macet belum ada.
//
// Aturan file (header-only, tanpa .cpp): hanya di-include SEKALI dari .ino,
// fungsi "inline", variabel "static". Tanpa delay() dan tanpa alokasi dinamis.
//
// Keputusan pengguna:
//   - |pitch| > FALL_ANGLE_DEG (40 derajat) saat ARM -> motor MATI dan TERKUNCI.
//   - Menyalakan kembali HANYA dengan tombol fisik (PIN_BUTTON): tekan minimal
//     BUTTON_HOLD_MS lalu lepas. Ditahan >= BUTTON_ZERO_HOLD_MS = kalibrasi titik 0.
//     Serial/ESP/dashboard tidak boleh ARM (kecuali ARM_FROM_SERIAL = 1, uji bangku).
//
// Keadaan:
//   DISARMED : motor mati. Belum pernah ARM, atau dimatikan manual (DISARM / X).
//   ARMED    : motor boleh digerakkan.
//   TRIPPED  : dimatikan otomatis oleh safety (jatuh, data IMU basi, fault driver,
//              sudut tidak valid, baterai rendah). Alasan di safetyTripReason.
// Dari DISARMED maupun TRIPPED, jalan keluar satu-satunya adalah ARM yang lolos syarat.
//
// Tambahan keselamatan tombol:
//   - Tombol harus terlihat DILEPAS dulu setelah boot. Tombol yang tertahan/korslet
//     ke GND saat boot tidak pernah memicu ARM.
//   - Kabel tombol putus = terbaca "lepas" (pull-up internal) -> tidak bisa ARM.
//   - Satu penekanan hanya memicu SATU aksi (ARM atau kalibrasi titik 0).
// =============================================================================
#ifndef SAFETY_H
#define SAFETY_H

#include <Arduino.h>
#include "config.h"
#include "MotorControl.h"
#include "Sensors.h"
#include "BalanceControl.h"

enum SafetyState : uint8_t { SAFETY_DISARMED = 0, SAFETY_ARMED, SAFETY_TRIPPED };

enum SafetyReason : uint8_t {
  SAFE_REASON_NONE = 0,
  SAFE_REASON_MANUAL,        // DISARM / X lewat Serial
  SAFE_REASON_FALL,          // |pitch| > FALL_ANGLE_DEG
  SAFE_REASON_IMU_STALE,     // sampel IMU layak terakhir terlalu lama
  SAFE_REASON_ANGLE_INVALID, // pitch bukan angka (NaN/inf)
  SAFE_REASON_DRIVER_FAULT,  // nFAULT driver (hanya bila USE_DRV_FAULT_PIN = 1)
  SAFE_REASON_BATTERY        // baterai di bawah VBAT_CUTOFF_V
};

enum ArmResult : uint8_t {
  ARM_OK = 0,
  ARM_NO_PWM,                // timer motor gagal diinisialisasi
  ARM_IMU_NOT_READY,         // imuInit() gagal
  ARM_IMU_STALE,             // tidak ada sampel IMU layak yang baru
  ARM_FILTER_NOT_READY,      // sudut belum tersedia
  ARM_NOT_CALIBRATED,        // bias gyro belum dikalibrasi
  ARM_CAL_RUNNING,           // kalibrasi sedang berjalan
  ARM_ANGLE_TOO_LARGE,       // |pitch| > ARM_MAX_ANGLE_DEG
  ARM_DRIVER_FAULT,          // nFAULT aktif
  ARM_BATTERY_LOW,           // baterai di bawah cutoff
  ARM_FAILED                // motorsArm() gagal
};

static SafetyState  safetyState      = SAFETY_DISARMED;
static SafetyReason safetyTripReason = SAFE_REASON_NONE;
static float        safetyTripAngle  = 0.0f;     // pitch saat trip
static uint32_t     safetyTripCount  = 0;
static bool         safetyTripNew    = false;    // ada trip yang belum dilaporkan ke Serial

// Keadaan tombol
static bool     btnRawPressed   = false;
static bool     btnStable       = false;         // tertekan (setelah debounce)
static uint32_t btnChangeMs     = 0;
static bool     btnSeenReleased = false;         // pernah terlihat dilepas sejak boot
static bool     btnHolding      = false;
static bool     btnFired        = false;
static uint32_t btnPressStartMs = 0;
enum ButtonEvent : uint8_t { BTN_NONE = 0, BTN_ARM, BTN_ZERO };

inline bool safetyButtonRaw() {
#if BUTTON_ACTIVE_LOW
  return digitalRead(PIN_BUTTON) == LOW;
#else
  return digitalRead(PIN_BUTTON) == HIGH;
#endif
}

inline void safetyInit() {
#if BUTTON_ACTIVE_LOW
  pinMode(PIN_BUTTON, INPUT_PULLUP);
#else
  pinMode(PIN_BUTTON, INPUT_PULLDOWN);
#endif
  btnRawPressed   = safetyButtonRaw();
  btnStable       = btnRawPressed;
  btnChangeMs     = millis();
  btnSeenReleased = !btnStable;
  btnHolding      = false;
  btnFired        = false;
  safetyState     = SAFETY_DISARMED;
  safetyTripReason = SAFE_REASON_NONE;
}

// Panggil tiap loop. BTN_ARM muncul SEKALI saat tombol dilepas; BTN_ZERO muncul
// SEKALI saat tombol sudah ditahan cukup lama (penekanan itu tidak lagi memicu ARM).
inline ButtonEvent safetyButtonPoll() {
  const uint32_t now = millis();
  const bool raw = safetyButtonRaw();
  if (raw != btnRawPressed) { btnRawPressed = raw; btnChangeMs = now; }
  if ((uint32_t)(now - btnChangeMs) >= (uint32_t)BUTTON_DEBOUNCE_MS) btnStable = btnRawPressed;

  if (!btnStable) {                       // dilepas
    const bool arm = btnHolding && !btnFired &&
                     (uint32_t)(now - btnPressStartMs) >= (uint32_t)BUTTON_HOLD_MS;
    btnSeenReleased = true;
    btnHolding = false;
    btnFired   = false;
    return arm ? BTN_ARM : BTN_NONE;
  }
  if (!btnSeenReleased) return BTN_NONE;  // sudah tertekan sejak boot: abaikan

  if (!btnHolding) { btnHolding = true; btnPressStartMs = now; }
  if (!btnFired && (uint32_t)(now - btnPressStartMs) >= (uint32_t)BUTTON_ZERO_HOLD_MS) {
    btnFired = true;
    return BTN_ZERO;
  }
  return BTN_NONE;
}

// Umur sampel IMU layak terakhir (mikrodetik)
inline uint32_t safetyImuAgeUs() {
  return (uint32_t)(micros() - balLastValidUs);
}

// Periksa semua syarat ARM. Tidak mengubah apa pun. Urutan = prioritas pesan.
inline ArmResult safetyCheckArm(bool pwmReady) {
  if (!pwmReady)                         return ARM_NO_PWM;
  if (!imuReady)                         return ARM_IMU_NOT_READY;
  if (imuCalActive || zeroActive)        return ARM_CAL_RUNNING;
  if (!balFilterReady)                   return ARM_FILTER_NOT_READY;
  if (!imuValid || safetyImuAgeUs() > (uint32_t)IMU_FAULT_TIMEOUT_US) return ARM_IMU_STALE;
#if ARM_REQUIRE_CAL
  if (!imuCalibrated)                    return ARM_NOT_CALIBRATED;
#endif
  if (!isfinite(balPitchDeg) || fabsf(balPitchDeg) > ARM_MAX_ANGLE_DEG) return ARM_ANGLE_TOO_LARGE;
  if (motorsFaultActive())               return ARM_DRIVER_FAULT;
  if (vbatBlocksArm())                   return ARM_BATTERY_LOW;
  return ARM_OK;
}

// Coba ARM (dari tombol, atau dari Serial bila ARM_FROM_SERIAL = 1).
inline ArmResult safetyTryArm(bool pwmReady) {
  const ArmResult r = safetyCheckArm(pwmReady);
  if (r != ARM_OK) return r;
  if (!motorsArm()) return ARM_FAILED;
  safetyState      = SAFETY_ARMED;
  safetyTripReason = SAFE_REASON_NONE;
  return ARM_OK;
}

// Pemutusan manual (perintah DISARM / X). Selalu diizinkan.
inline void safetyManualDisarm() {
  motorsDisarm();
  safetyState      = SAFETY_DISARMED;
  safetyTripReason = SAFE_REASON_MANUAL;
}

inline void safetyTrip(SafetyReason why) {
  motorsDisarm();                         // PERTAMA: matikan motor, baru catat
  safetyState      = SAFETY_TRIPPED;
  safetyTripReason = why;
  safetyTripAngle  = balPitchDeg;
  safetyTripCount++;
  safetyTripNew    = true;
}

// Panggil tiap loop SETELAH imuUpdate() dan balanceUpdate().
inline void safetyUpdate() {
  if (safetyState != SAFETY_ARMED) return;

  if (!isfinite(balPitchDeg))                                { safetyTrip(SAFE_REASON_ANGLE_INVALID); return; }
  if (fabsf(balPitchDeg) > FALL_ANGLE_DEG)                   { safetyTrip(SAFE_REASON_FALL);          return; }
  if (safetyImuAgeUs() > (uint32_t)IMU_FAULT_TIMEOUT_US)     { safetyTrip(SAFE_REASON_IMU_STALE);     return; }
  if (motorsFaultActive())                                   { safetyTrip(SAFE_REASON_DRIVER_FAULT);  return; }
  if (vbatLow)                                               { safetyTrip(SAFE_REASON_BATTERY);       return; }
}

// Dipakai pelapor: true SEKALI setelah trip baru.
inline bool safetyConsumeTrip() {
  const bool n = safetyTripNew;
  safetyTripNew = false;
  return n;
}

#endif  // SAFETY_H
