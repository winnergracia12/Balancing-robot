// =============================================================================
// MotorControl.h  -  STM32_Balancing
// Kendali HW-627 (DRV8833): arah + PWM untuk motor kiri dan kanan.
//
// Aturan file (proyek header-only, tanpa .cpp):
//  - File ini hanya di-include SEKALI dari STM32_Balancing.ino, jadi seluruh
//    fungsi diberi "inline" dan variabel "static" (tidak ada multiple-definition).
//
// Keselamatan:
//  - Saat boot motor NONAKTIF (duty 0, kedua input LOW = coast).
//  - motorsSet() tidak berefek sebelum motorsArm() dipanggil.
//  - Duty dibatasi motorsMaxDutyPct (awal MOTOR_MAX_DUTY_PCT).
//  - motorsCheckTimeout() mematikan motor bila tidak ada perintah baru.
//  - motorsStop() / motorsDisarm() = fungsi shutdown yang jelas.
//
// PWM: TIM3 CH1..CH4 pada PA6, PA7, PB0, PB1 (lihat config.h, akhiran _ALT1).
// Resolusi duty 12-bit (0..4095), 4095 = 100 % (output terus HIGH).
// =============================================================================
#ifndef MOTOR_CONTROL_H
#define MOTOR_CONTROL_H

#include <Arduino.h>
#include "config.h"

enum MotorSide : uint8_t { MOTOR_LEFT = 0, MOTOR_RIGHT = 1 };

static const uint16_t MOTOR_DUTY_MAX = 4095;

static HardwareTimer *motorTimer = nullptr;   // dibuat sekali di motorsInit()
static bool     motorsReady      = false;     // hasil motorsInit() (diisi di setup)
static uint32_t motorChannel[4]  = {0, 0, 0, 0};  // [0]=IN1 [1]=IN2 [2]=IN3 [3]=IN4
static uint32_t motorPwmHz       = 0;         // frekuensi PWM aktual
static bool     motorsArmed      = false;
static bool     motorsLive       = false;     // true = ada perintah L/R yang aktif
static uint32_t motorsLastCmdMs  = 0;
static float    motorsCmdPct[2]  = {0.0f, 0.0f};

static float motorsMaxDutyPct = MOTOR_MAX_DUTY_PCT;   // batas yang sedang berlaku

// Ubah batas duty. Ditolak saat ARMED atau di luar rentang.
inline bool motorsSetMaxDuty(float pct) {
  const float lowest = max((float)MOTOR_MIN_DUTY_LIMIT_PCT, (float)MOTOR_DEADBAND_PCT);
  if (motorsArmed || !(pct >= lowest && pct <= 100.0f)) return false;
  motorsMaxDutyPct = pct;
  return true;
}

// ---------------------------------------------------------------------------
// Pin fault driver (USE_DRV_FAULT_PIN)
// ---------------------------------------------------------------------------
inline bool motorsFaultActive() {
#if USE_DRV_FAULT_PIN
  return digitalRead(PIN_DRV_NFAULT) == LOW;   // nFAULT aktif LOW
#else
  return false;
#endif
}

// ---------------------------------------------------------------------------
// Penulisan duty mentah ke satu kanal (0..4095)
// ---------------------------------------------------------------------------
inline void motorsWriteDuty(uint8_t idx, uint16_t duty) {
  motorTimer->setCaptureCompare(motorChannel[idx], duty, RESOLUTION_12B_COMPARE_FORMAT);
}

// ---------------------------------------------------------------------------
// Inisialisasi. Panggil PERTAMA di setup() agar pin cepat berada di kondisi aman.
// Return false bila konfigurasi timer tidak sesuai harapan (motor tidak bisa di-ARM).
// ---------------------------------------------------------------------------
inline bool motorsInit() {
  static_assert(sizeof(pin_size_t) >= 2, "pin_size_t terlalu kecil untuk pin _ALT1");

#if USE_DRV_SLEEP_PIN
  pinMode(PIN_DRV_NSLEEP, OUTPUT);
  digitalWrite(PIN_DRV_NSLEEP, LOW);            // driver tidur
#endif
#if USE_DRV_FAULT_PIN
  pinMode(PIN_DRV_NFAULT, INPUT_PULLUP);
#endif

  const pin_size_t pins[4] = {PIN_DRV_AIN1, PIN_DRV_AIN2, PIN_DRV_BIN1, PIN_DRV_BIN2};

  // 1) Paksa semua input driver LOW (coast) sebelum timer disiapkan
  for (uint8_t i = 0; i < 4; i++) {
    pinMode(pins[i], OUTPUT);
    digitalWrite(pins[i], LOW);
  }

  // 2) Pastikan keempat pin berada pada timer yang SAMA dengan kanal 1..4 berbeda
  TIM_TypeDef *instance = nullptr;
  uint8_t usedMask = 0;
  for (uint8_t i = 0; i < 4; i++) {
    PinName pn = digitalPinToPinName(pins[i]);
    if (pn == NC) return false;
    TIM_TypeDef *inst = (TIM_TypeDef *)pinmap_peripheral(pn, PinMap_TIM);
    if (inst == nullptr) return false;
    if (instance == nullptr) instance = inst;
    if (inst != instance) return false;          // bukan satu timer -> frekuensi bisa berbeda
    uint32_t ch = STM_PIN_CHANNEL(pinmap_function(pn, PinMap_TIM));
    if (ch < 1 || ch > 4 || (usedMask & (1u << ch))) return false;
    usedMask |= (1u << ch);
    motorChannel[i] = ch;
  }

  // 3) Timer PWM (alokasi dinamis hanya sekali di sini, tidak pernah di loop)
  motorTimer = new HardwareTimer(instance);
  motorTimer->setOverflow(MOTOR_PWM_FREQ_HZ, HERTZ_FORMAT);
  for (uint8_t i = 0; i < 4; i++) {
    motorTimer->setCaptureCompare(motorChannel[i], 0, RESOLUTION_12B_COMPARE_FORMAT);
    motorTimer->setMode(motorChannel[i], TIMER_OUTPUT_COMPARE_PWM1, digitalPinToPinName(pins[i]));
  }
  motorTimer->resume();
  motorPwmHz = motorTimer->getOverflow(HERTZ_FORMAT);
#if USE_DRV_SLEEP_PIN
  digitalWrite(PIN_DRV_NSLEEP, HIGH);           // bangun setelah semua input motor 0
  delay(DRV_WAKE_TIME_MS);
#endif

  motorsArmed = false;
  motorsLive  = false;
  return true;
}

// ---------------------------------------------------------------------------
// Shutdown output motor (tetap boleh dalam keadaan armed).
// MOTOR_STOP_BRAKE = 0 -> coast (semua input LOW), 1 -> rem (semua input HIGH).
// ---------------------------------------------------------------------------
inline void motorsStop() {
  if (motorTimer != nullptr) {
#if MOTOR_STOP_BRAKE
    const uint16_t v = MOTOR_DUTY_MAX;
#else
    const uint16_t v = 0;
#endif
    for (uint8_t i = 0; i < 4; i++) motorsWriteDuty(i, v);
  }
  motorsCmdPct[0] = 0.0f;
  motorsCmdPct[1] = 0.0f;
  motorsLive = false;
}

// ---------------------------------------------------------------------------
// ARM / DISARM
// ---------------------------------------------------------------------------
inline bool motorsArm() {
  if (motorTimer == nullptr) return false;
  if (motorsFaultActive()) return false;
  motorsStop();
  motorsArmed     = true;
  motorsLastCmdMs = millis();
  return true;
}

inline void motorsDisarm() {
  motorsStop();
  motorsArmed = false;                           // EEP tetap HIGH; output 0 dari PWM
}

// ---------------------------------------------------------------------------
// Set satu motor, persen -100..+100 (dibatasi motorsMaxDutyPct).
// Return: persen yang benar-benar diterapkan (0 bila belum armed / tidak valid).
// Catatan: pada slow decay, duty 0 = rem; pada fast decay, duty 0 = coast.
// ---------------------------------------------------------------------------
inline float motorsSet(MotorSide side, float pct) {
  if (motorTimer == nullptr || !motorsArmed) return 0.0f;
  if (!isfinite(pct)) pct = 0.0f;
  if (pct >  motorsMaxDutyPct) pct =  motorsMaxDutyPct;
  if (pct < -motorsMaxDutyPct) pct = -motorsMaxDutyPct;

  const bool invert = (side == MOTOR_LEFT) ? (MOTOR_L_INVERT != 0) : (MOTOR_R_INVERT != 0);
  const float eff   = invert ? -pct : pct;

  uint32_t m = (uint32_t)(fabsf(eff) * (float)MOTOR_DUTY_MAX / 100.0f + 0.5f);
  if (m > MOTOR_DUTY_MAX) m = MOTOR_DUTY_MAX;

  uint16_t in1, in2;
#if MOTOR_SLOW_DECAY
  // Maju : IN1 = HIGH tetap, IN2 = PWM terbalik. Mundur: kebalikannya.
  if (eff >= 0.0f) { in1 = MOTOR_DUTY_MAX;           in2 = MOTOR_DUTY_MAX - m; }
  else             { in1 = MOTOR_DUTY_MAX - m;       in2 = MOTOR_DUTY_MAX;     }
#else
  // Maju : IN1 = PWM, IN2 = LOW. Mundur: IN1 = LOW, IN2 = PWM.
  if (eff >= 0.0f) { in1 = m;  in2 = 0; }
  else             { in1 = 0;  in2 = m; }
#endif

  const uint8_t base = (side == MOTOR_LEFT) ? 0 : 2;
  motorsWriteDuty(base,     in1);
  motorsWriteDuty(base + 1, in2);

  motorsCmdPct[side] = pct;
  motorsLastCmdMs    = millis();
  motorsLive         = true;
  return pct;
}

// ---------------------------------------------------------------------------
// Rem aktif kedua motor (hanya bila armed). Tidak memicu timeout.
// ---------------------------------------------------------------------------
inline void motorsBrake() {
  if (motorTimer == nullptr || !motorsArmed) return;
  for (uint8_t i = 0; i < 4; i++) motorsWriteDuty(i, MOTOR_DUTY_MAX);
  motorsCmdPct[0] = 0.0f;
  motorsCmdPct[1] = 0.0f;
  motorsLive = false;
}

// ---------------------------------------------------------------------------
// Timeout perintah. Panggil tiap loop. Return true sekali saat motor dihentikan.
// ---------------------------------------------------------------------------
inline bool motorsCheckTimeout() {
  if (!motorsArmed || !motorsLive) return false;
  if ((uint32_t)(millis() - motorsLastCmdMs) < (uint32_t)MOTOR_CMD_TIMEOUT_MS) return false;
  motorsStop();
  return true;
}

#endif  // MOTOR_CONTROL_H
