// =============================================================================
// Encoder.h  -  STM32_Balancing
// Hall encoder quadrature dibaca oleh mode encoder HARDWARE timer (tanpa interupsi,
// tanpa beban CPU): kiri = TIM4, kanan = TIM2, hitung x4 (kedua kanal, kedua tepi).
// Counter timer 16-bit dibaca tiap loop() lalu diakumulasi ke int32. Selisih int16
// aman terhadap wrap selama < 32768 hitungan antar pembacaan (pada 300 rpm hanya
// sekitar 7000 hitungan/detik).
// Tanda positif = roda berputar MAJU (atur ENC_*_INVERT di config.h).
// =============================================================================
#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>
#include <string.h>
#include "config.h"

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

#endif  // ENCODER_H
