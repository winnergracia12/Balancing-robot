// =============================================================================
// WiFiWeb.h  -  ESP32C3_Communication
// Hotspot ESP32 + web server asinkron. HANYA MENAMPILKAN DATA:
// semua rute GET ("/", "/style.css", "/script.js", "/data"); tidak ada yang mengubah apa pun.
// Library: "ESP Async WebServer" dan "Async TCP" (penerbit ESP32Async).
//
// Halaman web:
//   sumber (diedit)  : data/index.html, data/style.css, data/script.js
//   hasil generate   : web_assets_gz.h  (gzip, jangan diedit manual)
//   perintah         : node preview/gen-gzip.js   (setiap kali sumber berubah)
// ESP32 mengirim byte gzip apa adanya; browser yang membukanya.
// =============================================================================
#ifndef WIFI_WEB_H
#define WIFI_WEB_H

#include <Arduino.h>
#include <WiFi.h>
#include <ESPmDNS.h>
#include <ESPAsyncWebServer.h>
#include <string.h>
#include "config.h"
#include "Communication.h"
#include "web_assets_gz.h"

static AsyncWebServer webServer(WEB_PORT);

// Sajikan aset gzip langsung dari flash (tidak disalin ke RAM).
// contentType = jenis isi ASLI; "Content-Encoding: gzip" WAJIB agar browser membukanya.
// beginResponse() dipakai karena beginResponse_P() sudah usang di library 3.12.1.
inline void webSendAsset(AsyncWebServerRequest *request, const char *contentType,
                         const uint8_t *data, size_t len) {
  AsyncWebServerResponse *res = request->beginResponse(200, contentType, data, len);
  res->addHeader("Content-Encoding", "gzip");
  res->addHeader("Cache-Control", "no-cache");   // halaman baru langsung terlihat setelah upload
  request->send(res);
}

inline void webSendData(AsyncWebServerRequest *request) {
  Telemetry t = {};
  uint32_t age = 0;
  const bool have = commSnapshot(t, age);
  const bool link = have && age <= LINK_TIMEOUT_MS;

  char json[520];
  if (!have) {
    snprintf(json, sizeof(json), "{\"have\":false,\"link\":false,\"bad\":%lu}", (unsigned long)commBad);
  } else {
    char vbat[16] = "null";
    char pct[8]   = "null";
    if (t.vbatMv >= BATTERY_MIN_VALID_MV) {
      snprintf(vbat, sizeof(vbat), "%.2f", t.vbatMv / 1000.0);
      snprintf(pct, sizeof(pct), "%d", batteryPercent(t.vbatMv));
    }
    snprintf(json, sizeof(json),
      "{\"have\":true,\"link\":%s,\"age\":%lu,\"seq\":%lu,\"bad\":%lu,"
      "\"state\":%u,\"reason\":%u,\"pitch\":%.2f,\"rate\":%.1f,"
      "\"kp\":%.2f,\"ki\":%.2f,\"kd\":%.3f,\"sp\":%.2f,\"out\":%.1f,"
      "\"mL\":%.1f,\"mR\":%.1f,\"rpmL\":%.1f,\"rpmR\":%.1f,"
      "\"vbat\":%s,\"pct\":%s,\"flags\":%u}",
      link ? "true" : "false", (unsigned long)age, (unsigned long)t.seq, (unsigned long)commBad,
      (unsigned)t.state, (unsigned)t.reason, t.pitchDeg, t.rateDps,
      t.kp, t.ki, t.kd, t.setpointDeg, t.outPct,
      t.motorL, t.motorR, t.rpmL, t.rpmR,
      vbat, pct, (unsigned)t.flags);
  }

  AsyncWebServerResponse *res = request->beginResponse(200, "application/json", json);  // disalin
  res->addHeader("Cache-Control", "no-store");
  request->send(res);
}

// Return false bila hotspot gagal dibuat
inline bool webInit() {
  static_assert(sizeof(WIFI_AP_PASSWORD) == 1 || sizeof(WIFI_AP_PASSWORD) >= 9,
                "WIFI_AP_PASSWORD harus kosong atau minimal 8 karakter");

  WiFi.mode(WIFI_AP);
  const char *pass = (strlen(WIFI_AP_PASSWORD) > 0) ? WIFI_AP_PASSWORD : nullptr;
  const bool ok = WiFi.softAP(WIFI_AP_SSID, pass, WIFI_AP_CHANNEL, 0, WIFI_AP_MAX_CLIENTS);
#if WIFI_LOW_TX_POWER
  WiFi.setTxPower(WIFI_POWER_8_5dBm);
#endif
  if (!ok) return false;

  if (MDNS.begin(MDNS_HOSTNAME)) MDNS.addService("http", "tcp", WEB_PORT);

  webServer.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    webSendAsset(request, "text/html; charset=utf-8", index_html_gz, index_html_gz_len);
  });
  webServer.on("/style.css", HTTP_GET, [](AsyncWebServerRequest *request) {
    webSendAsset(request, "text/css; charset=utf-8", style_css_gz, style_css_gz_len);
  });
  webServer.on("/script.js", HTTP_GET, [](AsyncWebServerRequest *request) {
    webSendAsset(request, "application/javascript; charset=utf-8", script_js_gz, script_js_gz_len);
  });
  webServer.on("/data", HTTP_GET, [](AsyncWebServerRequest *request) { webSendData(request); });
  webServer.onNotFound([](AsyncWebServerRequest *request) {
    request->send(404, "text/plain", "tidak ditemukan");
  });
  webServer.begin();
  return true;
}

#endif  // WIFI_WEB_H
