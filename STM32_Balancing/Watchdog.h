// =============================================================================
// Watchdog.h  -  STM32_Balancing
// TAHAP 6: watchdog independen (IWDG).
//
// Alasan: PWM dibuat oleh timer hardware, jadi motor TETAP berputar walaupun CPU
// macet. IWDG mereset MCU bila wdgKick() tidak dipanggil tepat waktu; setelah reset
// pin motor dibawa LOW oleh motorsInit() dan keadaan kembali DISARMED.
//
// Aturan:
//  - wdgKick() hanya dipanggil dari alur utama (loop() dan operasi panjang yang
//    diketahui), JANGAN dari interupsi.
//  - Setelah dimulai, IWDG tidak bisa dihentikan sampai reset.
//
// Memakai <IWatchdog.h>, pustaka bawaan core STM32duino (tidak perlu instalasi).
// =============================================================================
#ifndef WATCHDOG_H
#define WATCHDOG_H

#include <Arduino.h>
#include <IWatchdog.h>
#include "config.h"

static bool wdgRunning       = false;
static bool wdgResetDetected = false;   // reset sebelumnya disebabkan watchdog

// Panggil sekali di awal setup(): catat dan bersihkan penanda reset.
inline void wdgBootCheck() {
  wdgResetDetected = IWatchdog.isReset(true);
}

// Panggil di AKHIR setup(), setelah semua inisialisasi yang lama selesai.
inline void wdgStart() {
#if WDG_ENABLE
  IWatchdog.begin(WDG_TIMEOUT_US);
  wdgRunning = IWatchdog.isEnabled();
#endif
}

inline void wdgKick() {
  if (wdgRunning) IWatchdog.reload();
}

// Ubah batas waktu saat berjalan (juga memberi makan watchdog). Dipakai HANYA untuk
// operasi lama saat motor tidak aktif (penghapusan flash); segera kembalikan.
inline void wdgSetTimeout(uint32_t timeoutUs) {
  if (wdgRunning) IWatchdog.set(timeoutUs);
}

#endif  // WATCHDOG_H
