// =============================================================================
// ESP32C3_Communication.ino  -  ESP32-C3 SuperMini Plus (V2)
// Communication.h : UART dengan STM32 (telemetri, perintah PID, konsol).
// Display.h       : layar ST7789 240x240 tanpa pin CS.
// WiFiWeb.h       : hotspot + web dashboard (gain PID, kalibrasi, terminal serial).
//                   Web tidak bisa ARM atau menggerakkan motor (bisa mematikan
//                   lewat X / DISARM).
//
// Arduino IDE:
//   Board             : ESP32C3 Dev Module
//   USB CDC On Boot   : Enabled        (WAJIB; bila tidak, Serial memakai GPIO20/21)
//   Library           : "ESP Async WebServer" dan "Async TCP" (penerbit ESP32Async),
//                       "Adafruit ST7735 and ST7789 Library", "Adafruit GFX Library"
//   Serial Monitor    : 115200
//
// Pemakaian: sambungkan ponsel ke Wi-Fi WIFI_AP_SSID, buka http://192.168.4.1
//
// Kabel: STM32 PA9 -> GPIO20, STM32 PA10 <- GPIO21, GND bersama (level 3,3 V).
// Baca docs/hardware_guide.md bagian 4 sebelum mencolok USB saat baterai menyala.
// =============================================================================
#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>

#include "config.h"
#include "Communication.h"
#include "WiFiWeb.h"
#include "Display.h"

#if !ARDUINO_USB_CDC_ON_BOOT
  #error "Aktifkan Tools > USB CDC On Boot: Enabled (GPIO20/21 dipakai untuk UART ke STM32)"
#endif

static bool webOk = false;

void setup() {
  commInit();                          // lebih dulu, agar data tidak terlewat

  Serial.setTxBufferSize(2048);        // teks dari STM32 bisa datang beruntun
  Serial.begin(115200);
  // JANGAN 0: di core 3.3.2 penghitung di HWCDC::write() meluap bila USB tersambung
  // tetapi tidak dibaca dan buffer penuh, sehingga loop() macet.
  Serial.setTxTimeoutMs(1);
  delay(500);

  Serial.println();
  Serial.println("=== ESP32C3_Communication - UART + display + web dashboard ===");

  displayInit();

  webOk = webInit();
  if (webOk) {
    Serial.print("Hotspot: ");  Serial.println(WIFI_AP_SSID);
    Serial.print("Buka   : http://"); Serial.println(WiFi.softAPIP());
  } else {
    Serial.println("[ERROR] hotspot gagal dibuat");
  }
}

void loop() {
  commUpdate();
  displayUpdate();

  static uint32_t lastPrintMs = 0;
  const uint32_t now = millis();
  if (DEBUG_PRINT_PERIOD_MS > 0 && (uint32_t)(now - lastPrintMs) >= (uint32_t)DEBUG_PRINT_PERIOD_MS) {
    lastPrintMs = now;
    Telemetry t = {};
    uint32_t age = 0;
    const bool have = commSnapshot(t, age);
    Serial.printf("[UART] link=%d seq=%lu baik=%lu rusak=%lu | pitch=%.2f state=%u | klien Wi-Fi=%u web=%d\n",
                  (have && age <= LINK_TIMEOUT_MS) ? 1 : 0,
                  (unsigned long)t.seq, (unsigned long)commGood, (unsigned long)commBad,
                  t.pitchDeg, (unsigned)t.state,
                  (unsigned)WiFi.softAPgetStationNum(), webOk ? 1 : 0);
  }

  delay(1);                            // beri waktu task Wi-Fi
}
