// =============================================================================
// Console.h  -  STM32_Balancing
// Keluaran teks ke DUA tempat: USB Serial dan antrian untuk ESP32 (jembatan serial).
// Teks untuk ESP32 ditampung di buffer melingkar lalu dikirim sedikit demi sedikit
// oleh Communication.h, jadi mencetak TIDAK PERNAH menunggu UART. Bila buffer penuh,
// karakter berlebih dibuang.
// =============================================================================
#ifndef CONSOLE_H
#define CONSOLE_H

#include <Arduino.h>
#include "config.h"

class DualConsole : public Print {
 public:
  size_t write(uint8_t c) override {
    Serial.write(c);
#if UART_CONSOLE_ENABLE
    const uint16_t next = (uint16_t)((head + 1) % SIZE);
    if (next != tail) { buf[head] = (char)c; head = next; }
    else dropped++;
#endif
    return 1;
  }
  using Print::write;

  // Ambil potongan berikutnya: sampai akhir baris atau maxLen karakter.
  // lineEnd = true bila potongan menutup baris. Return 0 bila belum ada yang utuh.
  uint16_t peekChunk(char *out, uint16_t maxLen, bool &lineEnd, uint16_t &consume) const {
    uint16_t i = tail, n = 0, used = 0;
    lineEnd = false;
    while (i != head && n < maxLen) {
      const char c = buf[i];
      i = (uint16_t)((i + 1) % SIZE);
      used++;
      if (c == '\n') { lineEnd = true; break; }
      if (c != '\r') out[n++] = c;
    }
    consume = used;
    return (lineEnd || n >= maxLen) ? n : 0;
  }
  void consumeBytes(uint16_t n) { tail = (uint16_t)((tail + n) % SIZE); }

  uint32_t dropped = 0;

 private:
  static const uint16_t SIZE = 3072;
  char     buf[SIZE];
  uint16_t head = 0, tail = 0;
};

static DualConsole con;

#endif  // CONSOLE_H
