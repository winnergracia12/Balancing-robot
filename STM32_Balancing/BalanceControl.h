// =============================================================================
// BalanceControl.h  -  STM32_Balancing
// TAHAP 4: estimasi sudut pitch dengan complementary filter.
// TAHAP 5: PID keseimbangan, gain dari 3 potensiometer ATAU web (bagian bawah file ini).
//
// Aturan file (header-only, tanpa .cpp): hanya di-include SEKALI dari .ino,
// fungsi "inline", variabel "static". Tanpa alokasi dinamis, tanpa delay().
//
// Model:
//   prediksi = pitch + gyroRate * dt
//   galat    = pitchAccel - prediksi          (dibungkus ke -180..+180)
//   pitch    = prediksi + (1 - alpha) * galat, alpha = tau / (tau + dt)
// dt memakai waktu nyata antar sampel IMU (imu.dtUs), bukan angka tetap.
//
// Kerangka robot (lihat config.h bagian 7): pitch positif = bagian atas robot
// condong ke DEPAN; gyro pitch rate = rotasi di sekitar sumbu Y robot (kiri).
// =============================================================================
#ifndef BALANCE_CONTROL_H
#define BALANCE_CONTROL_H

#include <Arduino.h>
#include "config.h"
#include "Sensors.h"
#include "MotorControl.h"

static float    balPitchDeg      = 0.0f;    // sudut pitch hasil filter (derajat)
static float    balPitchRateDps  = 0.0f;    // laju pitch dari gyro (derajat/detik)
static bool     balFilterReady   = false;   // sudah diinisialisasi dari accel
static bool     balAccTrusted    = false;   // accel dipakai pada sampel terakhir
static uint32_t balLastValidUs   = 0;       // micros() saat sampel layak terakhir diproses
static uint32_t balUpdates       = 0;
static uint32_t balAccRejected   = 0;       // jumlah sampel saat accel tidak dipercaya
static uint32_t balDtClamped     = 0;       // jumlah dt yang dipotong (celah pembacaan)

// Wrap sudut ke rentang -180..+180
inline float balWrapDeg(float a) {
  while (a >  180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// Buang keadaan filter (dipanggil saat reinit IMU, setelah kalibrasi, dll.).
// Filter akan diinisialisasi ulang dari accel pada sampel layak berikutnya.
inline void balanceReset() {
  balFilterReady  = false;
  balAccTrusted   = false;
  balPitchDeg     = 0.0f;
  balPitchRateDps = 0.0f;
}

inline void balanceResetStats() {
  balUpdates     = 0;
  balAccRejected = 0;
  balDtClamped   = 0;
}

// Panggil SEKALI untuk setiap sampel IMU baru (saat imuUpdate() mengembalikan true).
// Sampel tidak layak (imuValid = false) diabaikan: sudut tidak diubah dan
// balLastValidUs tidak maju, sehingga Safety.h bisa mendeteksi data basi.
// Return true bila sudut diperbarui.
inline bool balanceUpdate() {
  if (!imuValid) return false;

  const float accMag = imuAccelMagnitudeG();
  const bool  accOk  = isfinite(accMag) && fabsf(accMag - 1.0f) <= FILTER_ACC_TRUST_G &&
                       isfinite(imu.pitchAccDeg);

  if (!balFilterReady) {
    // Inisialisasi dari accel; tunggu sampai accel layak dipercaya.
    if (!accOk) return false;
    balPitchDeg     = imu.pitchAccDeg;
    balPitchRateDps = imu.pitchRateDps;
    balAccTrusted   = true;
    balFilterReady  = true;
    balLastValidUs  = micros();
    balUpdates++;
    return true;
  }

  uint32_t dtUs = imu.dtUs;
  if (dtUs > (uint32_t)FILTER_MAX_DT_US) { dtUs = (uint32_t)FILTER_MAX_DT_US; balDtClamped++; }
  const float dt = (float)dtUs * 1.0e-6f;

  const float rate = imu.pitchRateDps;
  float pred = balPitchDeg + rate * dt;

  if (accOk) {
    const float alpha = FILTER_TAU_S / (FILTER_TAU_S + dt);
    const float err   = balWrapDeg(imu.pitchAccDeg - pred);
    pred += (1.0f - alpha) * err;
  } else {
    balAccRejected++;                       // hanya gyro selama accel tidak dipercaya
  }

  balAccTrusted   = accOk;
  balPitchDeg     = balWrapDeg(pred);
  balPitchRateDps = rate;
  balLastValidUs  = micros();
  balUpdates++;
  return true;
}

// =============================================================================
// KALIBRASI TITIK 0: posisi robot saat ini dijadikan pitch = 0. Non-blocking.
// =============================================================================
enum ZeroResult : uint8_t { ZERO_NONE = 0, ZERO_OK, ZERO_MOVING, ZERO_TOO_LARGE,
                            ZERO_NO_DATA, ZERO_ABORTED };
static bool     zeroActive  = false;
static uint32_t zeroStartMs = 0;
static float    zeroSum = 0.0f, zeroMin = 0.0f, zeroMax = 0.0f;
static uint16_t zeroCount = 0;

inline bool zeroCalStart() {
  if (motorsArmed || !imuReady || !balFilterReady || imuCalActive) return false;
  zeroActive  = true;
  zeroStartMs = millis();
  zeroCount   = 0;
  zeroSum     = 0.0f;
  return true;
}

// Panggil tiap loop(). Pengukuran baru dihitung setelah tombol dilepas.
inline ZeroResult zeroCalUpdate(bool newAngle, bool buttonDown) {
  if (!zeroActive) return ZERO_NONE;
  if (motorsArmed) { zeroActive = false; return ZERO_ABORTED; }
  if (buttonDown) {
    zeroStartMs = millis();
    zeroCount = 0;
    zeroSum = 0.0f;
    return ZERO_NONE;
  }

  const uint32_t t = (uint32_t)(millis() - zeroStartMs);
  if (t < (uint32_t)ZERO_CAL_SETTLE_MS) return ZERO_NONE;
  if (t < (uint32_t)(ZERO_CAL_SETTLE_MS + ZERO_CAL_SAMPLE_MS)) {
    if (newAngle) {
      if (zeroCount == 0 || balPitchDeg < zeroMin) zeroMin = balPitchDeg;
      if (zeroCount == 0 || balPitchDeg > zeroMax) zeroMax = balPitchDeg;
      zeroSum += balPitchDeg;
      zeroCount++;
    }
    return ZERO_NONE;
  }

  zeroActive = false;
  if (zeroCount < ZERO_CAL_MIN_SAMPLES)           return ZERO_NO_DATA;
  if (zeroMax - zeroMin > ZERO_CAL_MAX_RANGE_DEG) return ZERO_MOVING;
  const float mean   = zeroSum / (float)zeroCount;
  const float offset = imuPitchZeroDeg + mean;
  if (!(fabsf(offset) <= ZERO_CAL_MAX_OFFSET_DEG)) return ZERO_TOO_LARGE;

  imuPitchZeroDeg = offset;
  balPitchDeg     = balWrapDeg(balPitchDeg - mean);
  return ZERO_OK;
}

// =============================================================================
// PID KESEIMBANGAN  -  TAHAP 5
//   error  = pitch - setpoint
//   output = Kp*error + iTerm + Kd*pitchRate        (% duty, positif = maju)
//   iTerm += Ki*error*dt                            (disimpan sebagai suku, bukan
//            integral mentah, supaya memutar pot Ki tidak membuat keluaran melompat)
// Suku D memakai laju gyro langsung (tanpa menurunkan error, tanpa "kick" setpoint).
// Anti-windup: iTerm dibatasi PID_I_LIMIT_PCT dan tidak ditambah saat keluaran jenuh.
// Integral direset selama tidak aktif (tidak ARMED).
// =============================================================================
static float    potPos[3]      = {0.0f, 0.0f, 0.0f};   // 0..1 setelah filter: Kp, Ki, Kd
static uint8_t  potIndex       = 0;
static uint32_t potLastMs      = 0;
static float    pidKp = 0.0f, pidKi = 0.0f, pidKd = 0.0f;   // gain yang DIPAKAI PID
static float    potKp = 0.0f, potKi = 0.0f, potKd = 0.0f;   // dari potensiometer
static float    webKp = 0.0f, webKi = 0.0f, webKd = 0.0f;   // dari web
enum PidSource : uint8_t { PID_SRC_POT = 0, PID_SRC_WEB = 1 };
static PidSource pidSource    = PID_SRC_POT;                // selalu POT setelah boot
static uint32_t  pidGainLastUs = 0;
// Hasil perintah gain/sumber (dikirim balik ke ESP32 sebagai konfirmasi)
enum PidCmdResult : uint8_t { PID_CMD_NONE = 0, PID_CMD_OK = 1, PID_CMD_RANGE = 2,
                              PID_CMD_NOT_WEB = 3, PID_CMD_BAD = 4 };
static float    pidSetpointDeg = PID_SETPOINT_DEG;
static float    pidErrorDeg    = 0.0f;
static float    pidPTerm = 0.0f, pidITerm = 0.0f, pidDTerm = 0.0f;
static float    pidOutputPct   = 0.0f;   // hasil PID (setelah batas dan soft-start)
static float    pidDrivePct    = 0.0f;   // yang dikirim ke motor (setelah deadband); 0 bila tidak digerakkan
static bool     pidActive      = false;
static uint32_t pidStartMs     = 0;

inline float potReadNorm(uint8_t i) {
  const uint32_t pins[3] = {PIN_ADC_KP, PIN_ADC_KI, PIN_ADC_KD};
  float v = (float)analogRead(pins[i]) / 4095.0f;
#if POT_INVERT
  v = 1.0f - v;
#endif
  if (v < 0.0f) v = 0.0f;
  if (v > 1.0f) v = 1.0f;
  return v;
}

// Posisi pot (0..1) -> gain (0..maks), dengan zona nol di awal putaran
inline float potToGain(float pos, float maxGain) {
  if (pos <= POT_ZERO_BAND) return 0.0f;
  float g = (pos - POT_ZERO_BAND) / (1.0f - POT_ZERO_BAND);
  if (g > 1.0f) g = 1.0f;
  return g * maxGain;
}

inline void potApplyGains() {
  potKp = potToGain(potPos[0], PID_KP_MAX);
  potKi = potToGain(potPos[1], PID_KI_MAX);
  potKd = potToGain(potPos[2], PID_KD_MAX);
}

inline void pidInit() {
  analogReadResolution(12);
  for (uint8_t i = 0; i < 3; i++) potPos[i] = potReadNorm(i);   // mulai dari posisi nyata
  potApplyGains();
  pidSource = PID_SRC_POT;
  pidKp = potKp; pidKi = potKi; pidKd = potKd;
  potLastMs = millis();
  pidGainLastUs = micros();
}

inline float pidSlew(float current, float target, float maxStep) {
  if (target > current + maxStep) return current + maxStep;
  if (target < current - maxStep) return current - maxStep;
  return target;
}

// Panggil tiap loop(): gain yang dipakai PID bergerak BERTAHAP menuju sumber aktif,
// sehingga ganti sumber atau nilai baru tidak menyentak motor.
inline void pidGainUpdate() {
  const uint32_t now = micros();
  float dt = (float)(uint32_t)(now - pidGainLastUs) * 1.0e-6f;
  pidGainLastUs = now;
  if (dt > 0.05f) dt = 0.05f;                       // setelah jeda panjang tetap bertahap
  const float part = dt / PID_GAIN_RAMP_S;
  const bool web = (pidSource == PID_SRC_WEB);
  pidKp = pidSlew(pidKp, web ? webKp : potKp, PID_KP_MAX * part);
  pidKi = pidSlew(pidKi, web ? webKi : potKi, PID_KI_MAX * part);
  pidKd = pidSlew(pidKd, web ? webKd : potKd, PID_KD_MAX * part);
}

// Ganti sumber gain. Saat masuk ke WEB, nilai web diawali dari gain yang sedang
// dipakai (tidak ada lompatan).
inline PidCmdResult pidSetSource(PidSource src) {
  if (src == PID_SRC_WEB) {
#if PID_WEB_CONTROL_ENABLE
    if (pidSource != PID_SRC_WEB) { webKp = pidKp; webKi = pidKi; webKd = pidKd; }
#else
    return PID_CMD_BAD;
#endif
  }
  pidSource = src;
  return PID_CMD_OK;
}

// Nilai gain dari web: hanya diterima dalam mode WEB dan dalam rentang
inline PidCmdResult pidSetWebGains(float kp, float ki, float kd) {
  if (pidSource != PID_SRC_WEB) return PID_CMD_NOT_WEB;
  if (!isfinite(kp) || !isfinite(ki) || !isfinite(kd)) return PID_CMD_RANGE;
  if (kp < 0.0f || kp > PID_KP_MAX || ki < 0.0f || ki > PID_KI_MAX ||
      kd < 0.0f || kd > PID_KD_MAX) return PID_CMD_RANGE;
  webKp = kp; webKi = ki; webKd = kd;
  return PID_CMD_OK;
}

// Panggil tiap loop(): membaca SATU pot per periode (bergiliran) agar loop tetap ringan.
inline void potUpdate() {
  const uint32_t now = millis();
  if ((uint32_t)(now - potLastMs) < (uint32_t)POT_READ_PERIOD_MS) return;
  potLastMs = now;
  potPos[potIndex] += POT_FILTER_ALPHA * (potReadNorm(potIndex) - potPos[potIndex]);
  potIndex = (uint8_t)((potIndex + 1) % 3);
  potApplyGains();
}

inline void pidReset() {
  pidITerm     = 0.0f;
  pidOutputPct = 0.0f;
  pidDrivePct  = 0.0f;
  pidActive    = false;
}

// Panggil SEKALI untuk setiap sampel sudut baru (balanceUpdate() == true).
// armed = status safety. Bila tidak armed, P dan D tetap dihitung (untuk dilihat),
// integral ditahan nol, dan motor tidak disentuh.
inline void pidUpdate(bool armed, float dt) {
  if (!(dt > 0.0f)) return;
  if (dt > (float)FILTER_MAX_DT_US * 1.0e-6f) dt = (float)FILTER_MAX_DT_US * 1.0e-6f;

  if (armed && !pidActive) { pidITerm = 0.0f; pidStartMs = millis(); }
  pidActive = armed;

  pidErrorDeg = balPitchDeg - pidSetpointDeg;
  pidPTerm    = pidKp * pidErrorDeg;
  pidDTerm    = pidKd * balPitchRateDps;

  if (!armed || pidKi <= 0.0f) {
    pidITerm = 0.0f;
  } else {
    const float step  = pidKi * pidErrorDeg * dt;
    const float trial = pidPTerm + pidITerm + step + pidDTerm;
    const bool  pushesSaturation = (trial >  motorsMaxDutyPct && step > 0.0f) ||
                                   (trial < -motorsMaxDutyPct && step < 0.0f);
    if (!pushesSaturation) pidITerm += step;
    pidITerm = constrain(pidITerm, -PID_I_LIMIT_PCT, PID_I_LIMIT_PCT);
  }

  float out = (float)PID_OUTPUT_SIGN * (pidPTerm + pidITerm + pidDTerm);
  if (!isfinite(out)) out = 0.0f;
  out = constrain(out, -motorsMaxDutyPct, motorsMaxDutyPct);

  if (armed) {
    const uint32_t since = (uint32_t)(millis() - pidStartMs);
    if (since < (uint32_t)PID_SOFTSTART_MS) out *= (float)since / (float)PID_SOFTSTART_MS;
  }
  pidOutputPct = out;

#if BALANCE_OUTPUT_ENABLE
  if (armed) {
    float drive = out;
    // Kompensasi deadband: petakan 0..maks menjadi deadband..maks
    if (MOTOR_DEADBAND_PCT > 0.0f && fabsf(out) > 0.5f) {
      const float mag = MOTOR_DEADBAND_PCT +
                        fabsf(out) * (motorsMaxDutyPct - MOTOR_DEADBAND_PCT) / motorsMaxDutyPct;
      drive = (out > 0.0f) ? mag : -mag;
    }
    motorsSet(MOTOR_LEFT,  drive);    // motorsSet() sendiri menolak bila belum ARM
    motorsSet(MOTOR_RIGHT, drive);
    pidDrivePct = drive;
    return;
  }
#endif
  pidDrivePct = 0.0f;
}

#endif  // BALANCE_CONTROL_H
