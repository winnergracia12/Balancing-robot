// =============================================================================
// WiFiWeb.h  -  ESP32C3_Communication
// Hotspot ESP32 + web server asinkron.
//   GET  "/", "/style.css", "/script.js", "/data"  : tampilan
//   POST "/pid/source" (web=0|1)                   : pilih sumber gain
//   POST "/pid/gains"  (kp, ki, kd)                : nilai gain dari web
//   GET  "/term?from=N"                            : teks konsol STM32
//   POST "/term"       (cmd)                       : perintah konsol / kalibrasi
// Web tidak bisa ARM, menggerakkan motor, atau mengubah setpoint: STM32 menyaring
// perintah dari web (webCommandAllowed). Web BISA mematikan motor (X / DISARM).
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

  char json[720];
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
      "\"vbat\":%s,\"pct\":%s,\"flags\":%u,"
      "\"pkp\":%.2f,\"pki\":%.2f,\"pkd\":%.3f,\"cmd\":%u}",
      link ? "true" : "false", (unsigned long)age, (unsigned long)t.seq, (unsigned long)commBad,
      (unsigned)t.state, (unsigned)t.reason, t.pitchDeg, t.rateDps,
      t.kp, t.ki, t.kd, t.setpointDeg, t.outPct,
      t.motorL, t.motorR, t.rpmL, t.rpmR,
      vbat, pct, (unsigned)t.flags,
      t.potKp, t.potKi, t.potKd, (unsigned)cmdState);
  }

  AsyncWebServerResponse *res = request->beginResponse(200, "application/json", json);  // disalin
  res->addHeader("Cache-Control", "no-store");
  request->send(res);
}

// ---------------------------------------------------------------------------
// Perintah PID dari web
// ---------------------------------------------------------------------------
inline bool webLinkUp() {
  Telemetry t = {};
  uint32_t age = 0;
  return commSnapshot(t, age) && age <= LINK_TIMEOUT_MS;
}

// Angka dari form: seluruh teks harus angka, terbatas, tidak negatif.
// Batas atas sebenarnya (PID_K*_MAX) diperiksa STM32.
inline bool webGainParam(AsyncWebServerRequest *request, const char *name, float &out) {
  if (!request->hasParam(name, true)) return false;
  const String value = request->getParam(name, true)->value();
  char *end = nullptr;
  const double v = strtod(value.c_str(), &end);
  if (end == value.c_str() || *end != '\0') return false;
  if (!isfinite(v) || v < 0.0 || v > 1000.0) return false;
  out = (float)v;
  return true;
}

inline void webQueueAndReply(AsyncWebServerRequest *request, char cmd, long a, long b, long c) {
  if (!webLinkUp()) { request->send(503, "text/plain", "STM32 tidak terhubung"); return; }
  if (!commQueueCommand(cmd, a, b, c)) { request->send(409, "text/plain", "perintah sebelumnya belum selesai"); return; }
  request->send(202, "text/plain", "dikirim");
}

inline void webSetSource(AsyncWebServerRequest *request) {
  if (!request->hasParam("web", true)) { request->send(400, "text/plain", "parameter web=0|1"); return; }
  const String v = request->getParam("web", true)->value();
  if (v != "0" && v != "1") { request->send(400, "text/plain", "parameter web=0|1"); return; }
  webQueueAndReply(request, 'S', v == "1" ? 1 : 0, 0, 0);
}

inline void webSetGains(AsyncWebServerRequest *request) {
  float kp, ki, kd;
  if (!webGainParam(request, "kp", kp) || !webGainParam(request, "ki", ki) ||
      !webGainParam(request, "kd", kd)) {
    request->send(400, "text/plain", "kp, ki, kd harus angka tidak negatif");
    return;
  }
  webQueueAndReply(request, 'G', lroundf(kp * 100.0f), lroundf(ki * 100.0f), lroundf(kd * 1000.0f));
}

// ---------------------------------------------------------------------------
// Terminal serial
// ---------------------------------------------------------------------------
inline void webTermRead(AsyncWebServerRequest *request) {
  uint32_t from = 0;
  if (request->hasParam("from")) from = strtoul(request->getParam("from")->value().c_str(), nullptr, 10);
  char text[1025];
  const uint32_t next = webLogRead(from, text, sizeof(text));
  AsyncWebServerResponse *res = request->beginResponse(200, "text/plain; charset=utf-8", text);  // disalin
  res->addHeader("Cache-Control", "no-store");
  res->addHeader("X-Next", String(next));
  request->send(res);
}

inline void webTermSend(AsyncWebServerRequest *request) {
  if (!request->hasParam("cmd", true)) { request->send(400, "text/plain", "parameter cmd"); return; }
  if (!webLinkUp()) { request->send(503, "text/plain", "STM32 tidak terhubung"); return; }
  const uint8_t r = commQueueConsole(request->getParam("cmd", true)->value().c_str());
  if (r == 1) request->send(400, "text/plain", "perintah kosong, terlalu panjang, atau ada karakter tidak sah");
  else if (r == 2) request->send(409, "text/plain", "perintah sebelumnya belum terkirim");
  else request->send(202, "text/plain", "dikirim");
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
  webServer.on("/pid/source", HTTP_POST, [](AsyncWebServerRequest *request) { webSetSource(request); });
  webServer.on("/pid/gains", HTTP_POST, [](AsyncWebServerRequest *request) { webSetGains(request); });
  webServer.on("/term", HTTP_GET,  [](AsyncWebServerRequest *request) { webTermRead(request); });
  webServer.on("/term", HTTP_POST, [](AsyncWebServerRequest *request) { webTermSend(request); });
  webServer.onNotFound([](AsyncWebServerRequest *request) {
    request->send(404, "text/plain", "tidak ditemukan");
  });
  webServer.begin();
  return true;
}

#endif  // WIFI_WEB_H
