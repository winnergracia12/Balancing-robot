// =============================================================================
// Sensors.h  -  STM32_Balancing
// Antarmuka sensor.
//  - TAHAP 3: IMU GY-LSM6DS3 lewat I2C1 (PB8 SCL, PB9 SDA).
//  - TAHAP 2: Hall encoder lewat TIM4 (kiri) dan TIM2 (kanan), mode encoder hardware
//    (bagian paling bawah file ini).
//
// Aturan file (header-only, tanpa .cpp):
//  - Hanya di-include SEKALI dari STM32_Balancing.ino; fungsi "inline",
//    variabel "static".
//  - Library: "SparkFun LSM6DS3 Breakout" (diuji kompilasi dengan 1.0.3) dan <Wire.h>.
//    Data dibaca lewat readRegisterRegion(), BUKAN readFloatAccelX() dkk., karena
//    fungsi itu tidak melaporkan kegagalan I2C ke pemanggil.
//
// Ringkasan perilaku:
//  - imuInit()   : cek chip di IMU_I2C_ADDR, cek WHO_AM_I, reset, konfigurasi, verifikasi.
//  - imuUpdate() : dipanggil tiap loop; membaca BILA waktunya (periode tetap dengan
//                  micros(), dt dihitung dari waktu nyata). Tanpa delay().
//  - Validasi    : kegagalan I2C, data macet (identik berturut-turut), saturasi.
//  - Pemulihan   : bus I2C tersangkut ditangani imuBusRecover().
//  - Kalibrasi   : bias gyro non-blocking (imuCalStart / imuCalPoll).
//
// Register LSM6DS3 yang dipakai (TODO: VERIFIKASI terhadap datasheet):
//   0x0F WHO_AM_I | 0x10 CTRL1_XL | 0x11 CTRL2_G | 0x12 CTRL3_C
//   0x20..0x21 OUT_TEMP | 0x22..0x27 gyro XYZ | 0x28..0x2D accel XYZ (little-endian)
// =============================================================================
#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <SparkFunLSM6DS3.h>
#include <string.h>
#include "config.h"
#include "Watchdog.h"       // imuInit() lama (REINIT): watchdog perlu diberi makan

// ---------------------------------------------------------------------------
// Register
// ---------------------------------------------------------------------------
static const uint8_t LSM_REG_WHO_AM_I = 0x0F;
static const uint8_t LSM_REG_CTRL1_XL = 0x10;
static const uint8_t LSM_REG_CTRL2_G  = 0x11;
static const uint8_t LSM_REG_CTRL3_C  = 0x12;
static const uint8_t LSM_REG_OUT_TEMP = 0x20;   // awal blok 14 byte: temp, gyro, accel

static const uint8_t LSM_CTRL3_SW_RESET = 0x01;
static const uint8_t LSM_CTRL3_BDU      = 0x40;  // block data update
static const uint8_t LSM_CTRL3_IF_INC   = 0x04;  // auto-increment alamat

static const uint8_t LSM_WHOAMI_LSM6DS3     = 0x69;
static const uint8_t LSM_WHOAMI_LSM6DS3TR_C = 0x6A;

// ---------------------------------------------------------------------------
// Konversi pilihan config -> bit register dan sensitivitas
// ---------------------------------------------------------------------------
#if   IMU_ODR_HZ == 104
  #define IMU_ODR_BITS 0x4
#elif IMU_ODR_HZ == 208
  #define IMU_ODR_BITS 0x5
#elif IMU_ODR_HZ == 416
  #define IMU_ODR_BITS 0x6
#elif IMU_ODR_HZ == 833
  #define IMU_ODR_BITS 0x7
#elif IMU_ODR_HZ == 1660
  #define IMU_ODR_BITS 0x8
#else
  #error "IMU_ODR_HZ harus 104, 208, 416, 833 atau 1660"
#endif

// FS_XL: 00 = 2 g, 01 = 16 g, 10 = 4 g, 11 = 8 g
#if   IMU_ACCEL_FS_G == 2
  #define IMU_ACCEL_FS_BITS 0x0
  #define IMU_ACCEL_G_PER_LSB 0.000061f
#elif IMU_ACCEL_FS_G == 4
  #define IMU_ACCEL_FS_BITS 0x2
  #define IMU_ACCEL_G_PER_LSB 0.000122f
#elif IMU_ACCEL_FS_G == 8
  #define IMU_ACCEL_FS_BITS 0x3
  #define IMU_ACCEL_G_PER_LSB 0.000244f
#elif IMU_ACCEL_FS_G == 16
  #define IMU_ACCEL_FS_BITS 0x1
  #define IMU_ACCEL_G_PER_LSB 0.000488f
#else
  #error "IMU_ACCEL_FS_G harus 2, 4, 8 atau 16"
#endif

// FS_G: 00 = 245 dps, 01 = 500, 10 = 1000, 11 = 2000
#if   IMU_GYRO_FS_DPS == 245
  #define IMU_GYRO_FS_BITS 0x0
  #define IMU_GYRO_DPS_PER_LSB 0.00875f
#elif IMU_GYRO_FS_DPS == 500
  #define IMU_GYRO_FS_BITS 0x1
  #define IMU_GYRO_DPS_PER_LSB 0.0175f
#elif IMU_GYRO_FS_DPS == 1000
  #define IMU_GYRO_FS_BITS 0x2
  #define IMU_GYRO_DPS_PER_LSB 0.035f
#elif IMU_GYRO_FS_DPS == 2000
  #define IMU_GYRO_FS_BITS 0x3
  #define IMU_GYRO_DPS_PER_LSB 0.070f
#else
  #error "IMU_GYRO_FS_DPS harus 245, 500, 1000 atau 2000"
#endif

#if IMU_I2C_ADDR != 0x6A && IMU_I2C_ADDR != 0x6B
  #error "IMU_I2C_ADDR harus 0x6A atau 0x6B (library SparkFun butuh alamat tetap)"
#endif

static LSM6DS3 lsm(I2C_MODE, IMU_I2C_ADDR);

// ---------------------------------------------------------------------------
// Tipe dan status
// ---------------------------------------------------------------------------
enum ImuInitStatus : uint8_t {
  IMU_INIT_NOT_RUN = 0,
  IMU_INIT_OK,
  IMU_INIT_NO_DEVICE,    // tidak ada respons di IMU_I2C_ADDR (kabel, daya, CS, pull-up)
  IMU_INIT_BAD_ID,       // ada respons, tetapi WHO_AM_I tidak dikenal
  IMU_INIT_CFG_FAIL,     // konfigurasi gagal ditulis / readback tidak cocok
  IMU_INIT_BAD_MAPPING   // IMU_ROBOT_*_SRC/SIGN tidak valid
};

static const uint8_t IMU_FLAG_STUCK     = 0x01;
static const uint8_t IMU_FLAG_SATURATED = 0x02;
static const uint8_t IMU_FLAG_ZERO      = 0x04;   // accel nol semua (chip reset / keluaran mati)

struct ImuSample {
  int16_t  rawG[3];        // gyro mentah, kerangka SENSOR
  int16_t  rawA[3];        // accel mentah, kerangka SENSOR
  int16_t  rawT;
  float    gyroDps[3];     // kerangka SENSOR, bias sudah dikurangi
  float    accG[3];        // kerangka SENSOR
  float    gyroRobot[3];   // kerangka ROBOT (dps)
  float    accRobot[3];    // kerangka ROBOT (g)
  float    tempC;
  float    pitchAccDeg;    // HANYA diagnostik tahap 3 (accel saja); filter di tahap 4
  float    pitchRateDps;   // = gyroRobot[1]
  uint32_t timeUs;         // micros() saat awal pembacaan
  uint32_t dtUs;           // selisih waktu nyata dari sampel sebelumnya (0 = sampel pertama)
};

static ImuSample     imu;
static float         imuPitchZeroDeg = 0.0f;   // koreksi titik 0 (dikurangkan dari sudut accel)
static ImuInitStatus imuInitStatus = IMU_INIT_NOT_RUN;
static uint8_t       imuAddr       = 0;
static uint8_t       imuWhoAmI     = 0;
static bool          imuReady      = false;   // init berhasil
static bool          imuValid      = false;   // sampel terakhir layak pakai
static uint8_t       imuFlags      = 0;       // IMU_FLAG_* untuk sampel terakhir

static uint32_t imuReadCount = 0, imuErrTotal = 0, imuErrConsecutive = 0;
static uint32_t imuStuckEvents = 0, imuSatEvents = 0, imuOverruns = 0, imuRecoveries = 0;
static uint32_t imuDtMinUs = 0xFFFFFFFFu, imuDtMaxUs = 0, imuReadMaxUs = 0;
static uint32_t imuNextUs = 0;
static bool     imuHaveFirst = false;
static uint32_t imuStuckRun = 0;
static uint8_t  imuPrevBytes[12];

// Kalibrasi bias gyro
static float    imuGyroBias[3] = {0.0f, 0.0f, 0.0f};   // kerangka sensor, dps
static bool     imuCalibrated  = false;
static bool     imuCalActive   = false;
static uint16_t imuCalCount    = 0;
static int32_t  imuCalSum[3]   = {0, 0, 0};
static int16_t  imuCalMin[3]   = {0, 0, 0};
static int16_t  imuCalMax[3]   = {0, 0, 0};
static uint8_t  imuCalResult   = 0;   // 0 = tidak ada hasil baru, 1 = sukses, 2 = gagal (bergerak)
static float    imuCalRangeDps = 0.0f;
static float    imuCalAccFirst[2] = {0.0f, 0.0f};      // jumlah accel robot (x, z) di awal
static float    imuCalAccLast[2]  = {0.0f, 0.0f};      // ... dan di akhir kalibrasi
static float    imuCalPitchChangeDeg = 0.0f;
static float    imuCalMeanDps  = 0.0f;                 // rata-rata gyro terbesar (nilai mutlak)
static uint8_t  imuCalFail     = 0;   // 1 = maks-min, 2 = sudut berubah, 3 = rata-rata terlalu besar

// ---------------------------------------------------------------------------
// I2C tingkat rendah
// ---------------------------------------------------------------------------
inline void imuWireBegin() {
  Wire.setSCL(PIN_IMU_SCL);     // default core PB6/PB7 bentrok dengan encoder kiri
  Wire.setSDA(PIN_IMU_SDA);
  Wire.begin();
  Wire.setClock(IMU_I2C_CLOCK_HZ);
}

// Bus tersangkut (SDA ditahan LOW oleh slave): 9 pulsa SCL + kondisi STOP, lalu mulai ulang.
inline void imuBusRecover() {
  Wire.end();
  pinMode(PIN_IMU_SDA, INPUT_PULLUP);
  pinMode(PIN_IMU_SCL, OUTPUT_OPEN_DRAIN);
  digitalWrite(PIN_IMU_SCL, HIGH);
  for (uint8_t i = 0; i < 9 && digitalRead(PIN_IMU_SDA) == LOW; i++) {
    digitalWrite(PIN_IMU_SCL, LOW);  delayMicroseconds(5);
    digitalWrite(PIN_IMU_SCL, HIGH); delayMicroseconds(5);
  }
  pinMode(PIN_IMU_SDA, OUTPUT_OPEN_DRAIN);                // kondisi STOP
  digitalWrite(PIN_IMU_SDA, LOW);  delayMicroseconds(5);
  digitalWrite(PIN_IMU_SCL, HIGH); delayMicroseconds(5);
  digitalWrite(PIN_IMU_SDA, HIGH); delayMicroseconds(5);
  imuWireBegin();
  imuRecoveries++;
}

// ---------------------------------------------------------------------------
// Pemetaan sumbu
// ---------------------------------------------------------------------------
inline bool imuMappingValid() {
  const uint8_t src[3] = {IMU_ROBOT_X_SRC, IMU_ROBOT_Y_SRC, IMU_ROBOT_Z_SRC};
  const int8_t  sg[3]  = {IMU_ROBOT_X_SIGN, IMU_ROBOT_Y_SIGN, IMU_ROBOT_Z_SIGN};
  uint8_t used = 0;
  for (uint8_t i = 0; i < 3; i++) {
    if (src[i] > 2 || (sg[i] != 1 && sg[i] != -1)) return false;
    used |= (uint8_t)(1u << src[i]);
  }
  if (used != 0x07) return false;                         // harus permutasi {0,1,2}
  int m[3][3] = {{0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
  for (uint8_t i = 0; i < 3; i++) m[i][src[i]] = sg[i];
  const int det = m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
                - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
                + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
  return det == 1;                                        // bukan cermin
}

inline void imuMapToRobot(const float s[3], float r[3]) {
  r[0] = (float)IMU_ROBOT_X_SIGN * s[IMU_ROBOT_X_SRC];
  r[1] = (float)IMU_ROBOT_Y_SIGN * s[IMU_ROBOT_Y_SRC];
  r[2] = (float)IMU_ROBOT_Z_SIGN * s[IMU_ROBOT_Z_SRC];
}

// ---------------------------------------------------------------------------
// Statistik
// ---------------------------------------------------------------------------
inline void imuResetTimingStats() {
  imuDtMinUs   = 0xFFFFFFFFu;
  imuDtMaxUs   = 0;
  imuReadMaxUs = 0;
  imuOverruns  = 0;
}

// ---------------------------------------------------------------------------
// Inisialisasi. Boleh dipanggil ulang (perintah REINIT). Memakai delay() HANYA di sini.
// ---------------------------------------------------------------------------
inline bool imuInit() {
  imuReady = false;
  imuValid = false;
  imuFlags = 0;
  imuAddr = 0;
  imuWhoAmI = 0;
  imuHaveFirst = false;
  imuStuckRun = 0;
  imuErrConsecutive = 0;
  imuCalActive = false;

  if (!imuMappingValid()) { imuInitStatus = IMU_INIT_BAD_MAPPING; return false; }

  wdgKick();
  imuWireBegin();

  // 1) Cek chip menjawab
  uint8_t who = 0;
  if (lsm.readRegister(&who, LSM_REG_WHO_AM_I) != IMU_SUCCESS) {
    imuInitStatus = IMU_INIT_NO_DEVICE;
    return false;
  }
  imuAddr = IMU_I2C_ADDR;
  imuWhoAmI = who;

  // 2) Cek identitas
  if (imuWhoAmI != LSM_WHOAMI_LSM6DS3 && imuWhoAmI != LSM_WHOAMI_LSM6DS3TR_C) {
    imuInitStatus = IMU_INIT_BAD_ID;
    return false;
  }

  // 3) Reset perangkat lunak, tunggu bit SW_RESET kembali 0 (maks ~50 ms)
  if (lsm.writeRegister(LSM_REG_CTRL3_C, LSM_CTRL3_SW_RESET) != IMU_SUCCESS) { imuInitStatus = IMU_INIT_CFG_FAIL; return false; }
  const uint32_t t0 = millis();
  uint8_t c3 = LSM_CTRL3_SW_RESET;
  while ((uint32_t)(millis() - t0) < 50) {
    delay(1);
    if (lsm.readRegister(&c3, LSM_REG_CTRL3_C) == IMU_SUCCESS && (c3 & LSM_CTRL3_SW_RESET) == 0) break;
  }
  if (c3 & LSM_CTRL3_SW_RESET) { imuInitStatus = IMU_INIT_CFG_FAIL; return false; }

  // 4) Konfigurasi lewat library, lalu verifikasi readback
  lsm.settings.accelRange      = IMU_ACCEL_FS_G;
  lsm.settings.accelSampleRate = IMU_ODR_HZ;
  lsm.settings.accelBandWidth  = 400;     // bit BW = 00
  lsm.settings.accelODROff     = 0;       // bandwidth mengikuti ODR
  lsm.settings.gyroRange       = IMU_GYRO_FS_DPS;
  lsm.settings.gyroSampleRate  = IMU_ODR_HZ;
  // Hasil begin() diabaikan: ia menolak WHO_AM_I 0x6A (sudah dicek di atas) dan tidak
  // memeriksa penulisan register (diperiksa lewat readback di bawah).
  lsm.begin();
  Wire.setClock(IMU_I2C_CLOCK_HZ);        // begin() memanggil Wire.begin() lagi

  const uint8_t ctrl3 = LSM_CTRL3_BDU | LSM_CTRL3_IF_INC;
  const uint8_t ctrl1 = (uint8_t)((IMU_ODR_BITS << 4) | (IMU_ACCEL_FS_BITS << 2));
  const uint8_t ctrl2 = (uint8_t)((IMU_ODR_BITS << 4) | (IMU_GYRO_FS_BITS << 2));
  uint8_t r3 = 0, r1 = 0, r2 = 0;
  const bool okW = lsm.writeRegister(LSM_REG_CTRL3_C, ctrl3) == IMU_SUCCESS;
  const bool okR = lsm.readRegister(&r3, LSM_REG_CTRL3_C)  == IMU_SUCCESS &&
                   lsm.readRegister(&r1, LSM_REG_CTRL1_XL) == IMU_SUCCESS &&
                   lsm.readRegister(&r2, LSM_REG_CTRL2_G)  == IMU_SUCCESS;
  if (!okW || !okR || r3 != ctrl3 || r1 != ctrl1 || r2 != ctrl2) {
    imuInitStatus = IMU_INIT_CFG_FAIL;
    return false;
  }

  wdgKick();
  delay(IMU_STARTUP_MS);                // sensor perlu waktu stabil setelah dinyalakan
  wdgKick();

  imuResetTimingStats();
  imuNextUs = micros() + (uint32_t)IMU_READ_PERIOD_US;
  imuInitStatus = IMU_INIT_OK;
  imuReady = true;
  return true;
}

// ---------------------------------------------------------------------------
// Kalibrasi bias gyro (robot HARUS diam). Non-blocking: butuh imuUpdate() berjalan.
// ---------------------------------------------------------------------------
inline bool imuCalStart() {
  if (!imuReady) return false;
  imuCalActive = true;
  imuCalCount  = 0;
  for (uint8_t i = 0; i < 3; i++) { imuCalSum[i] = 0; imuCalMin[i] = 32767; imuCalMax[i] = -32768; }
  imuCalAccFirst[0] = imuCalAccFirst[1] = 0.0f;
  imuCalAccLast[0]  = imuCalAccLast[1]  = 0.0f;
  imuCalResult = 0;
  imuCalFail   = 0;
  return true;
}

// Kembalikan hasil SEKALI: 0 = belum ada, 1 = sukses, 2 = gagal (robot bergerak)
inline uint8_t imuCalPoll() {
  const uint8_t r = imuCalResult;
  imuCalResult = 0;
  return r;
}

inline void imuCalAccumulate() {
  for (uint8_t i = 0; i < 3; i++) {
    const int16_t v = imu.rawG[i];
    imuCalSum[i] += v;
    if (v < imuCalMin[i]) imuCalMin[i] = v;
    if (v > imuCalMax[i]) imuCalMax[i] = v;
  }
  // Arah gravitasi di awal dan di akhir (kerangka robot, bidang x-z = pitch)
  if (imuCalCount < IMU_CAL_ANGLE_WINDOW) {
    imuCalAccFirst[0] += imu.accRobot[0];
    imuCalAccFirst[1] += imu.accRobot[2];
  }
  if (imuCalCount >= IMU_CAL_SAMPLES - IMU_CAL_ANGLE_WINDOW) {
    imuCalAccLast[0] += imu.accRobot[0];
    imuCalAccLast[1] += imu.accRobot[2];
  }
  if (++imuCalCount < IMU_CAL_SAMPLES) return;

  float maxRange = 0.0f, maxMean = 0.0f, mean[3];
  for (uint8_t i = 0; i < 3; i++) {
    const float rng = (float)(imuCalMax[i] - imuCalMin[i]) * IMU_GYRO_DPS_PER_LSB;
    if (rng > maxRange) maxRange = rng;
    mean[i] = ((float)imuCalSum[i] / (float)IMU_CAL_SAMPLES) * IMU_GYRO_DPS_PER_LSB;
    if (fabsf(mean[i]) > maxMean) maxMean = fabsf(mean[i]);
  }
  float change = (atan2f(-imuCalAccLast[0],  imuCalAccLast[1]) -
                  atan2f(-imuCalAccFirst[0], imuCalAccFirst[1])) * RAD_TO_DEG;
  while (change >  180.0f) change -= 360.0f;
  while (change < -180.0f) change += 360.0f;

  imuCalRangeDps       = maxRange;
  imuCalMeanDps        = maxMean;
  imuCalPitchChangeDeg = fabsf(change);
  imuCalActive         = false;

  if      (maxRange > IMU_CAL_MAX_RANGE_DPS)                    imuCalFail = 1;
  else if (imuCalPitchChangeDeg > IMU_CAL_MAX_PITCH_CHANGE_DEG) imuCalFail = 2;
  else if (maxMean > IMU_CAL_MAX_MEAN_DPS)                      imuCalFail = 3;
  else                                                          imuCalFail = 0;

  if (imuCalFail == 0) {
    for (uint8_t i = 0; i < 3; i++) imuGyroBias[i] = mean[i];
    imuCalibrated = true;
    imuCalResult = 1;
  } else {
    imuCalResult = 2;                    // bias lama dipertahankan
  }
}

// ---------------------------------------------------------------------------
// Pembacaan terjadwal. Panggil tiap loop(). Return true bila ada sampel BARU yang
// berhasil dibaca (periksa imuValid untuk kelayakan).
// ---------------------------------------------------------------------------
inline bool imuUpdate() {
  if (!imuReady) return false;

  const uint32_t now = micros();
  if ((int32_t)(now - imuNextUs) < 0) return false;

  if ((uint32_t)(now - imuNextUs) > (uint32_t)IMU_READ_PERIOD_US) {   // terlewat >1 periode
    imuOverruns++;
    imuNextUs = now + (uint32_t)IMU_READ_PERIOD_US;
  } else {
    imuNextUs += (uint32_t)IMU_READ_PERIOD_US;
  }

  uint8_t b[14] = {0};
  const uint32_t t0 = micros();
  bool ok = lsm.readRegisterRegion(b, LSM_REG_OUT_TEMP, 14) == IMU_SUCCESS;
  // Library melapor sukses walau data tidak sampai: buffer tetap nol = gagal baca
  uint8_t any = 0;
  for (uint8_t i = 0; i < 14; i++) any |= b[i];
  if (any == 0) ok = false;
  const uint32_t readUs = (uint32_t)(micros() - t0);
  if (readUs > imuReadMaxUs) imuReadMaxUs = readUs;

  if (!ok) {
    imuErrTotal++;
    imuErrConsecutive++;
    imuValid = false;
    if (imuErrConsecutive % IMU_ERR_RECOVER_COUNT == 0) imuBusRecover();
    return false;
  }
  imuErrConsecutive = 0;
  imuReadCount++;

  // Parse (little-endian)
  imu.rawT = (int16_t)((uint16_t)b[1] << 8 | b[0]);
  for (uint8_t i = 0; i < 3; i++) {
    imu.rawG[i] = (int16_t)((uint16_t)b[3 + 2 * i] << 8 | b[2 + 2 * i]);
    imu.rawA[i] = (int16_t)((uint16_t)b[9 + 2 * i] << 8 | b[8 + 2 * i]);
  }

  // Waktu nyata
  imu.dtUs   = imuHaveFirst ? (uint32_t)(t0 - imu.timeUs) : 0;
  imu.timeUs = t0;
  if (imuHaveFirst) {
    if (imu.dtUs < imuDtMinUs) imuDtMinUs = imu.dtUs;
    if (imu.dtUs > imuDtMaxUs) imuDtMaxUs = imu.dtUs;
  }
  imuHaveFirst = true;

  // Validasi: data macet dan saturasi
  imuFlags = 0;
  if (memcmp(&b[2], imuPrevBytes, 12) == 0) imuStuckRun++; else imuStuckRun = 0;
  memcpy(imuPrevBytes, &b[2], 12);
  if (imuStuckRun >= IMU_STUCK_SAMPLES) {
    imuFlags |= IMU_FLAG_STUCK;
    if (imuStuckRun == IMU_STUCK_SAMPLES) imuStuckEvents++;
  }
  bool sat = false;
  for (uint8_t i = 0; i < 3; i++) {
    if (imu.rawG[i] == 32767 || imu.rawG[i] == -32768 ||
        imu.rawA[i] == 32767 || imu.rawA[i] == -32768) sat = true;
  }
  if (sat) { imuFlags |= IMU_FLAG_SATURATED; imuSatEvents++; }
  // Accel nol di ketiga sumbu tidak mungkin dalam gravitasi 1 g: tolak seketika
  if (imu.rawA[0] == 0 && imu.rawA[1] == 0 && imu.rawA[2] == 0) imuFlags |= IMU_FLAG_ZERO;
  imuValid = (imuFlags == 0);

  // Konversi satuan
  for (uint8_t i = 0; i < 3; i++) {
    imu.gyroDps[i] = (float)imu.rawG[i] * IMU_GYRO_DPS_PER_LSB - imuGyroBias[i];
    imu.accG[i]    = (float)imu.rawA[i] * IMU_ACCEL_G_PER_LSB;
  }
  imu.tempC = 25.0f + (float)imu.rawT / 16.0f;          // TODO: VERIFIKASI (16 LSB/derajat C, 0 = 25 C)

  // Kerangka robot + sudut kasar dari accel (diagnostik)
  imuMapToRobot(imu.gyroDps, imu.gyroRobot);
  imuMapToRobot(imu.accG,    imu.accRobot);
  float pitchAcc = atan2f(-imu.accRobot[0], imu.accRobot[2]) * RAD_TO_DEG - imuPitchZeroDeg;
  if (pitchAcc >  180.0f) pitchAcc -= 360.0f;
  if (pitchAcc < -180.0f) pitchAcc += 360.0f;
  imu.pitchAccDeg  = pitchAcc;
  imu.pitchRateDps = imu.gyroRobot[1];

  // Hanya sampel layak: data macet (identik) akan terlihat "diam" dan lolos kalibrasi
  if (imuCalActive && imuValid) imuCalAccumulate();
  return true;
}

inline float imuAccelMagnitudeG() {
  return sqrtf(imu.accG[0] * imu.accG[0] + imu.accG[1] * imu.accG[1] + imu.accG[2] * imu.accG[2]);
}

// =============================================================================
// ENCODER  -  TAHAP 2
// Hall encoder quadrature dibaca oleh mode encoder HARDWARE timer (tanpa interupsi,
// tanpa beban CPU): kiri = TIM4, kanan = TIM2, hitung x4 (kedua kanal, kedua tepi).
// Counter timer 16-bit dijaga tetap kecil dengan membaca tiap loop() lalu
// diakumulasi ke int32. Selisih int16 aman terhadap wrap selama < 32768 hitungan
// antar pembacaan (pada 300 rpm hanya ~7000 hitungan/detik).
// Tanda positif = roda berputar MAJU (atur ENC_*_INVERT di config.h).
// =============================================================================
#define ENC_COUNTS_PER_WHEEL_REV  ((float)ENC_PPR * 4.0f * ENC_GEAR_RATIO)
#define ENC_MM_PER_COUNT          (WHEEL_DIAMETER_MM * 3.14159265f / ENC_COUNTS_PER_WHEEL_REV)

enum EncSide : uint8_t { ENC_LEFT = 0, ENC_RIGHT = 1 };

static TIM_HandleTypeDef encHandle[2];
static bool     encReady             = false;
static int32_t  encCount[2]          = {0, 0};     // akumulasi hitungan (x4), sudah dikali tanda
static uint16_t encLastRaw[2]        = {0, 0};
static float    encRpm[2]            = {0.0f, 0.0f};        // rpm RODA
static float    encSpeedMmS[2]       = {0.0f, 0.0f};        // kecepatan linear roda
static uint32_t encWindowStartUs     = 0;
static int32_t  encWindowStartCount[2] = {0, 0};
static uint32_t encWindowDtUs        = 0;          // lama jendela terakhir (diagnostik)

// Siapkan dua pin (A, B) sebagai input alternate function timer, lalu timer encoder.
inline bool encInitOne(EncSide side, TIM_TypeDef *inst, uint32_t af, uint8_t pinA, uint8_t pinB) {
  const uint8_t pins[2] = {pinA, pinB};
  for (uint8_t i = 0; i < 2; i++) {
    const PinName pn = digitalPinToPinName(pins[i]);
    if (pn == NC) return false;
    set_GPIO_Port_Clock(STM_PORT(pn));
    GPIO_InitTypeDef g;
    memset(&g, 0, sizeof(g));
    g.Pin       = digitalPinToBitMask(pins[i]);
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = ENC_PULLUP ? GPIO_PULLUP : GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_LOW;
    g.Alternate = af;
    HAL_GPIO_Init(digitalPinToPort(pins[i]), &g);
  }

  if (inst == TIM2) __HAL_RCC_TIM2_CLK_ENABLE();
  else              __HAL_RCC_TIM4_CLK_ENABLE();

  TIM_HandleTypeDef &h = encHandle[side];
  memset(&h, 0, sizeof(h));
  h.Instance               = inst;
  h.Init.Prescaler         = 0;
  h.Init.CounterMode       = TIM_COUNTERMODE_UP;
  h.Init.Period            = 0xFFFF;                 // 16-bit juga untuk TIM2 (seragam)
  h.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  h.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  TIM_Encoder_InitTypeDef e;
  memset(&e, 0, sizeof(e));
  e.EncoderMode = TIM_ENCODERMODE_TI12;                // x4
  e.IC1Polarity = TIM_ICPOLARITY_RISING;
  e.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC1Prescaler = TIM_ICPSC_DIV1;
  e.IC1Filter   = ENC_INPUT_FILTER;
  e.IC2Polarity = TIM_ICPOLARITY_RISING;
  e.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  e.IC2Prescaler = TIM_ICPSC_DIV1;
  e.IC2Filter   = ENC_INPUT_FILTER;

  if (HAL_TIM_Encoder_Init(&h, &e) != HAL_OK) return false;
  __HAL_TIM_SET_COUNTER(&h, 0);
  if (HAL_TIM_Encoder_Start(&h, TIM_CHANNEL_ALL) != HAL_OK) return false;
  encLastRaw[side] = 0;
  return true;
}

inline bool encInit() {
  encReady = false;
  encCount[0] = encCount[1] = 0;
  encRpm[0] = encRpm[1] = 0.0f;
  encSpeedMmS[0] = encSpeedMmS[1] = 0.0f;
  encWindowStartCount[0] = encWindowStartCount[1] = 0;

  if (!encInitOne(ENC_LEFT,  TIM4, GPIO_AF2_TIM4, PIN_ENC_L_A, PIN_ENC_L_B)) return false;
  if (!encInitOne(ENC_RIGHT, TIM2, GPIO_AF1_TIM2, PIN_ENC_R_A, PIN_ENC_R_B)) return false;

  encWindowStartUs = micros();
  encReady = true;
  return true;
}

// Panggil tiap loop(). Murah: dua pembacaan register + aritmetika bilangan bulat.
inline void encUpdate() {
  if (!encReady) return;

  for (uint8_t i = 0; i < 2; i++) {
    const uint16_t raw = (uint16_t)__HAL_TIM_GET_COUNTER(&encHandle[i]);
    int16_t d = (int16_t)(uint16_t)(raw - encLastRaw[i]);
    encLastRaw[i] = raw;
    const bool inv = (i == ENC_LEFT) ? (ENC_L_INVERT != 0) : (ENC_R_INVERT != 0);
    encCount[i] += inv ? -(int32_t)d : (int32_t)d;
  }

  const uint32_t now = micros();
  const uint32_t dtUs = (uint32_t)(now - encWindowStartUs);
  if (dtUs >= (uint32_t)ENC_RPM_WINDOW_MS * 1000u) {
    const float dtS = (float)dtUs * 1.0e-6f;
    for (uint8_t i = 0; i < 2; i++) {
      const float cps = (float)(encCount[i] - encWindowStartCount[i]) / dtS;   // hitungan/detik
      encRpm[i]      = cps / ENC_COUNTS_PER_WHEEL_REV * 60.0f;
      encSpeedMmS[i] = cps * ENC_MM_PER_COUNT;
      encWindowStartCount[i] = encCount[i];
    }
    encWindowStartUs = now;
    encWindowDtUs    = dtUs;
  }
}

// Nol-kan hitungan (tidak mengubah arah/tanda). Dipakai perintah ENCZERO.
inline void encZero() {
  if (!encReady) return;
  encUpdate();                                 // serap hitungan yang tertunda
  encCount[0] = encCount[1] = 0;
  encWindowStartCount[0] = encWindowStartCount[1] = 0;
  encWindowStartUs = micros();
  encRpm[0] = encRpm[1] = 0.0f;
  encSpeedMmS[0] = encSpeedMmS[1] = 0.0f;
}

inline float encWheelTurns(EncSide s) {
  return (float)encCount[s] / ENC_COUNTS_PER_WHEEL_REV;
}

// =============================================================================
// BATERAI (VBAT)  -  TAHAP 6
// Pembagi tegangan ke PIN_ADC_VBAT (PA2). Dibaca periodik, di-low-pass, lalu dibandingkan dengan
// VBAT_WARN_V / VBAT_CUTOFF_V. Nilai 0.0 pada ambang = fungsi itu nonaktif.
//   vbatLow : di bawah cutoff terus-menerus selama VBAT_CUTOFF_DELAY_MS; baru
//             hilang bila tegangan >= cutoff + VBAT_HYST_V.
// =============================================================================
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

#endif  // SENSORS_H
