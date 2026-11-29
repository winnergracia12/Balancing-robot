// =============================================================================
// config.h  -  ESP32C3_Communication (ESP32-C3 SuperMini Plus V2)
// =============================================================================
#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// -----------------------------------------------------------------------------
// UART dengan STM32: telemetri masuk; keluar hanya perintah PID. Format: docs/uart_protocol.md
// -----------------------------------------------------------------------------
#define PIN_UART_RX         20       // <- STM32 PA9 (TX)
#define PIN_UART_TX         21       // -> STM32 PA10 (RX): perintah sumber PID dan gain
#define STM_UART_BAUD       115200   // harus sama dengan ESP_UART_BAUD di STM32
#define LINK_TIMEOUT_MS     1000     // tanpa pesan valid selama ini = "STM32 tidak terhubung"
#define CMD_RETRY_MS        200      // perintah dikirim ulang bila belum dibalas
#define CMD_MAX_TRIES       5        // setelah ini dilaporkan "tidak ada balasan"

// -----------------------------------------------------------------------------
// Hotspot (access point) milik ESP32 sendiri
// -----------------------------------------------------------------------------
#define WIFI_AP_SSID        "BalancingRobot"
// PLACEHOLDER: GANTI sebelum dipakai. Minimal 8 karakter; "" = hotspot tanpa password.
// PENTING: siapa pun yang tersambung ke hotspot bisa mengubah gain PID dari web.
#define WIFI_AP_PASSWORD    "balancing123"
#define WIFI_AP_CHANNEL     1
#define WIFI_AP_MAX_CLIENTS 4
// 1 = turunkan daya pancar. Coba bila hotspot tidak terlihat / sering putus
// (sebagian board SuperMini punya masalah antena).   TODO: VERIFIKASI
#define WIFI_LOW_TX_POWER   0

#define MDNS_HOSTNAME       "balancing"   // http://balancing.local (tidak semua ponsel mendukung)
#define WEB_PORT            80
// Selang pembaruan halaman web ada di data/script.js (POLL_MS, bawaan 200 ms).
// Setelah mengubah file di data/, jalankan: node preview/gen-gzip.js

// Ringkasan [UART] berkala di Serial Monitor. 0 = mati, agar jembatan serial ke STM32
// mudah dibaca (ketik "ESP" untuk status sekali).
#define DEBUG_PRINT_PERIOD_MS 0

// -----------------------------------------------------------------------------
// Display ST7789 240x240 TANPA pin CS (SPI hardware, mode 3)
// -----------------------------------------------------------------------------
#define TFT_ENABLE          1
#define PIN_TFT_SCK         4        // label modul sering "SCL"
#define PIN_TFT_MOSI        6        // label modul sering "SDA"
#define PIN_TFT_DC          10
#define PIN_TFT_RST         3        // "RES"
#define PIN_TFT_BLK         1        // backlight
#define TFT_SPI_HZ          20000000 // bisa dinaikkan ke 40000000 setelah layar terbukti jalan
#define TFT_ROTATION        0        // 0..3, sesuai arah pemasangan   TODO: VERIFIKASI
#define TFT_BRIGHTNESS      255      // 0..255 (anggapan: BLK aktif HIGH)   TODO: VERIFIKASI
#define TFT_REFRESH_MS      200      // selang pembaruan layar

// -----------------------------------------------------------------------------
// Baterai (persen dihitung di ESP32 dari tegangan pack yang dikirim STM32)
// -----------------------------------------------------------------------------
#define BATTERY_CELLS         2        // 2S
#define BATTERY_MIN_VALID_MV  5000     // di bawah ini dianggap tidak tersambung

// Tabel PERKIRAAN umum Li-ion (mV per sel -> persen). Bukan data sel Anda; tegangan
// turun saat motor menarik arus, jadi persen hanya indikasi kasar.   TODO: VERIFIKASI
static const int BATTERY_TABLE_MV[]  = {3300, 3450, 3680, 3740, 3770, 3790, 3820, 3870, 3920, 3980, 4060, 4200};
static const int BATTERY_TABLE_PCT[] = {   0,    5,   10,   20,   30,   40,   50,   60,   70,   80,   90,  100};
static const int BATTERY_TABLE_LEN   = sizeof(BATTERY_TABLE_MV) / sizeof(BATTERY_TABLE_MV[0]);

#endif  // CONFIG_H
