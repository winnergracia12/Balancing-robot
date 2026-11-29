// =============================================================================
// Display.h  -  ESP32C3_Communication
// TAHAP 8: layar ST7789 240x240 (tanpa CS), hanya menampilkan data telemetri.
//
//   +------------------------------+
//   | ARMED            PID:OFF     |  status safety, keluaran PID aktif/tidak
//   | BATERAI                      |
//   | 48%   [#######        ]      |  persen + batang
//   |        7.62V                 |
//   | POT    P      I      D       |  sumber gain: POT atau WEB
//   |  K    8.40   1.20  0.215     |  gain yang dipakai
//   |  %    12.3    0.0    4.1     |  sumbangan suku ke keluaran
//   | RPM RODA   KIRI      KANAN   |
//   |   123.4        -118.0        |
//   | Sudut  -1.5deg               |
//   | alasan trip / info hotspot   |
//   +------------------------------+
//
// Agar tidak berkedip, hanya teks yang BERUBAH yang digambar ulang.
// Library: Adafruit ST7735 and ST7789 + Adafruit GFX.
// =============================================================================
#ifndef DISPLAY_H
#define DISPLAY_H

#include <Arduino.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7789.h>
#include <math.h>
#include <string.h>
#include "config.h"
#include "Communication.h"

static Adafruit_ST7789 tft(&SPI, -1, PIN_TFT_DC, PIN_TFT_RST);   // cs = -1 (tidak ada)

// Warna RGB565
static const uint16_t COL_BG     = 0x0000;
static const uint16_t COL_TEXT   = 0xFFFF;
static const uint16_t COL_DIM    = 0x8410;
static const uint16_t COL_OK     = 0x07E0;
static const uint16_t COL_WARN   = 0xFD20;
static const uint16_t COL_BAD    = 0xF800;
static const uint16_t COL_ACCENT = 0x5D9F;
static const uint16_t COL_LINE   = 0x4208;

// Satu bidang teks berlebar tetap; digambar ulang hanya bila isi/warna berubah.
struct DisplayField {
  int16_t  x, y;
  uint8_t  size;       // skala font 6x8
  uint8_t  width;      // jumlah karakter (sisa diisi spasi untuk menghapus teks lama)
  char     prev[41];
  uint16_t prevColor;
};

static DisplayField fState  = {  4,   5, 3,  8, "", 0};
static DisplayField fPidOut = {154,   9, 2,  7, "", 0};
static DisplayField fSrc    = {  4, 104, 2,  3, "", 0};   // sumber gain: POT / WEB
static DisplayField fPct    = {  4,  48, 4,  4, "", 0};
static DisplayField fVolt   = {110,  76, 2, 10, "", 0};
static DisplayField fKp     = { 36, 124, 2,  5, "", 0};
static DisplayField fKi     = {104, 124, 2,  5, "", 0};
static DisplayField fKd     = {172, 124, 2,  5, "", 0};
static DisplayField fP      = { 36, 146, 2,  5, "", 0};
static DisplayField fI      = {104, 146, 2,  5, "", 0};
static DisplayField fD      = {172, 146, 2,  5, "", 0};
static DisplayField fRpmL   = {  4, 184, 3,  6, "", 0};
static DisplayField fRpmR   = {126, 184, 3,  6, "", 0};
static DisplayField fPitch  = {  4, 213, 2, 19, "", 0};
static DisplayField fInfo   = {  4, 231, 1, 39, "", 0};

static const int BAR_X = 110, BAR_Y = 48, BAR_W = 122, BAR_H = 22;
static int      barPrevFill  = -1;
static uint16_t barPrevColor = 0;
static uint32_t displayLastMs = 0;

inline void displayPut(DisplayField &f, const char *text, uint16_t color) {
  char buf[41];
  snprintf(buf, sizeof(buf), "%-*.*s", (int)f.width, (int)f.width, text);
  if (color == f.prevColor && strcmp(buf, f.prev) == 0) return;
  tft.setTextSize(f.size);
  tft.setTextColor(color, COL_BG);      // latar ikut digambar: menghapus teks lama
  tft.setCursor(f.x, f.y);
  tft.print(buf);
  strcpy(f.prev, buf);
  f.prevColor = color;
}

// Angka selebar 5 karakter: satu desimal, atau tanpa desimal bila besar
inline void displayPutTerm(DisplayField &f, float v, uint16_t color) {
  char s[12];
  if (fabsf(v) >= 99.95f) snprintf(s, sizeof(s), "%5.0f", v);
  else                    snprintf(s, sizeof(s), "%5.1f", v);
  displayPut(f, s, color);
}

inline void displayBar(int pct, uint16_t color) {
  const int fill = (pct < 0) ? 0 : (BAR_W - 4) * pct / 100;
  if (fill == barPrevFill && color == barPrevColor) return;
  tft.fillRect(BAR_X + 2, BAR_Y + 2, fill, BAR_H - 4, color);
  tft.fillRect(BAR_X + 2 + fill, BAR_Y + 2, BAR_W - 4 - fill, BAR_H - 4, COL_BG);
  barPrevFill  = fill;
  barPrevColor = color;
}

inline void displayLabel(int16_t x, int16_t y, uint8_t size, const char *text, uint16_t color) {
  tft.setTextSize(size);
  tft.setTextColor(color, COL_BG);
  tft.setCursor(x, y);
  tft.print(text);
}

// Panggil sekali di setup()
inline void displayInit() {
#if TFT_ENABLE
  pinMode(PIN_TFT_BLK, OUTPUT);
  SPI.begin(PIN_TFT_SCK, -1, PIN_TFT_MOSI, -1);   // lebih dulu agar pin tidak memakai default
  tft.init(240, 240, SPI_MODE3);                  // modul tanpa CS: mode 3   TODO: VERIFIKASI
  tft.setSPISpeed(TFT_SPI_HZ);
  tft.setRotation(TFT_ROTATION);
  tft.setTextWrap(false);
  tft.fillScreen(COL_BG);
  analogWrite(PIN_TFT_BLK, TFT_BRIGHTNESS);

  // Bagian tetap (digambar sekali)
  tft.drawFastHLine(0, 32,  240, COL_LINE);
  displayLabel(4, 36, 1, "BATERAI", COL_DIM);
  tft.drawRect(BAR_X, BAR_Y, BAR_W, BAR_H, COL_DIM);
  tft.drawFastHLine(0, 98,  240, COL_LINE);
  displayLabel(54, 104, 2, "P", COL_ACCENT);
  displayLabel(122, 104, 2, "I", COL_ACCENT);
  displayLabel(190, 104, 2, "D", COL_ACCENT);
  displayLabel(8, 124, 2, "K", COL_DIM);
  displayLabel(8, 146, 2, "%", COL_DIM);
  tft.drawFastHLine(0, 168, 240, COL_LINE);
  displayLabel(4, 173, 1, "RPM RODA KIRI", COL_DIM);
  displayLabel(126, 173, 1, "RPM RODA KANAN", COL_DIM);
  tft.drawFastHLine(0, 209, 240, COL_LINE);
#endif
}

// Panggil tiap loop()
inline void displayUpdate() {
#if TFT_ENABLE
  const uint32_t now = millis();
  if ((uint32_t)(now - displayLastMs) < (uint32_t)TFT_REFRESH_MS) return;
  displayLastMs = now;

  static const char *const REASONS[] = {"", "DIMATIKAN MANUAL", "JATUH (miring melebihi batas)",
                                        "DATA IMU BASI", "SUDUT TIDAK VALID", "FAULT DRIVER",
                                        "BATERAI RENDAH"};
  Telemetry t = {};
  uint32_t age = 0;
  const bool have = commSnapshot(t, age);
  const bool link = have && age <= LINK_TIMEOUT_MS;

  // Tanpa sambungan: angka lama ditampilkan redup agar tidak dikira data baru
  const uint16_t val = link ? COL_TEXT : COL_DIM;
  char s[48];

  // Status
  if (!link)              displayPut(fState, "NO LINK",  COL_BAD);
  else if (t.state == 1)  displayPut(fState, "ARMED",    COL_OK);
  else if (t.state == 2)  displayPut(fState, "TRIPPED",  COL_BAD);
  else                    displayPut(fState, "DISARMED", COL_DIM);

  if (!link)              displayPut(fPidOut, "PID:--",  COL_DIM);
  else if (t.flags & 4)   displayPut(fPidOut, "PID:ON",  COL_OK);
  else                    displayPut(fPidOut, "PID:OFF", COL_WARN);

  // Baterai
  const int pct = (have && t.vbatMv >= BATTERY_MIN_VALID_MV) ? batteryPercent(t.vbatMv) : -1;
  const bool vbatLowFlag = have && (t.flags & 64);
  uint16_t batCol = (pct < 0) ? COL_DIM : (pct > 40) ? COL_OK : (pct > 20) ? COL_WARN : COL_BAD;
  if (vbatLowFlag) batCol = COL_BAD;
  if (!link) batCol = COL_DIM;

  if (pct < 0) snprintf(s, sizeof(s), " --");
  else         snprintf(s, sizeof(s), "%3d%%", pct);
  displayPut(fPct, s, batCol);
  displayBar(pct, batCol);
  if (pct < 0)          snprintf(s, sizeof(s), "--.--V");
  else if (vbatLowFlag) snprintf(s, sizeof(s), "%.2fV LOW", t.vbatMv / 1000.0f);
  else                  snprintf(s, sizeof(s), "%.2fV", t.vbatMv / 1000.0f);
  displayPut(fVolt, s, vbatLowFlag ? COL_BAD : val);

  if (!have) {
    displayPut(fKp, "   --", val); displayPut(fKi, "   --", val); displayPut(fKd, "   --", val);
    displayPut(fP,  "   --", val); displayPut(fI,  "   --", val); displayPut(fD,  "   --", val);
    displayPut(fRpmL, "    --", val);
    displayPut(fRpmR, "    --", val);
    displayPut(fPitch, "Menunggu STM32...", COL_WARN);
    snprintf(s, sizeof(s), "WiFi %s  192.168.4.1", WIFI_AP_SSID);
    displayPut(fInfo, s, COL_DIM);
    return;
  }

  // PID: sumber gain, gain, dan sumbangan suku
  if (t.flags & TLM_BIT_PID_WEB) displayPut(fSrc, "WEB", link ? COL_WARN : COL_DIM);
  else                           displayPut(fSrc, "POT", link ? COL_OK : COL_DIM);
  snprintf(s, sizeof(s), "%5.2f", t.kp); displayPut(fKp, s, val);
  snprintf(s, sizeof(s), "%5.2f", t.ki); displayPut(fKi, s, val);
  snprintf(s, sizeof(s), "%5.3f", t.kd); displayPut(fKd, s, val);
  displayPutTerm(fP, t.pTerm, val);
  displayPutTerm(fI, t.iTerm, val);
  displayPutTerm(fD, t.dTerm, val);

  // RPM roda
  if (t.flags & 16) {
    snprintf(s, sizeof(s), "%6.1f", t.rpmL); displayPut(fRpmL, s, val);
    snprintf(s, sizeof(s), "%6.1f", t.rpmR); displayPut(fRpmR, s, val);
  } else {
    displayPut(fRpmL, "    --", COL_BAD);
    displayPut(fRpmR, "    --", COL_BAD);
  }

  // Sudut
  if (t.flags & 2) snprintf(s, sizeof(s), "Sudut %6.1f deg", t.pitchDeg);
  else             snprintf(s, sizeof(s), "Sudut   --");
  displayPut(fPitch, s, val);

  // Baris info: hal terpenting lebih dulu
  if (!link)                      displayPut(fInfo, "STM32 tidak terhubung", COL_BAD);
  else if (!(t.flags & 1))        displayPut(fInfo, "IMU BERMASALAH", COL_BAD);
  else if (t.state != 1 && t.reason >= 1 && t.reason <= 6)
                                  displayPut(fInfo, REASONS[t.reason], t.state == 2 ? COL_BAD : COL_DIM);
  else if (!(t.flags & 8))        displayPut(fInfo, "Gyro belum dikalibrasi", COL_WARN);
  else if (!(t.flags & 32))       displayPut(fInfo, "Cutoff baterai belum diatur", COL_WARN);
  else {
    snprintf(s, sizeof(s), "WiFi %s  192.168.4.1", WIFI_AP_SSID);
    displayPut(fInfo, s, COL_DIM);
  }
#endif
}

#endif  // DISPLAY_H
