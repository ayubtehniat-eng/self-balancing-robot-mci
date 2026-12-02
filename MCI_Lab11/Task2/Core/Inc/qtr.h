/**
  ******************************************************************************
  * @file    qtr.h
  * @brief   Pololu QTR-8A reflectance array (8 analog outputs) on ADC3.
  *
  * Wiring (QTR VCC on 3V, not 5V: the outputs swing up to VCC and the ADC
  * pins only take 3.3 V; LEDON left unconnected = LEDs always on):
  *
  *     QTR  1    2    3     4     5     6     7     8
  *     STM  PB1  PB0  PB13  PD10  PD11  PD12  PD13  PD14
  *
  * Readings are 0..4095. White reflects (low reading), black does not
  * (high reading): at or above QTR_BLACK_FROM (3900) = black.
  ******************************************************************************
  */
#ifndef QTR_H
#define QTR_H

#include "main.h"
#include "config.h"

#define QTR_COUNT 8

/* Clocks, pins, ADC3 calibration and enable. Call once at start-up. */
void Qtr_Init(void);

/* Read all 8 sensors (blocking, about 50 us). Main loop only. */
void Qtr_ReadAll(uint16_t out[QTR_COUNT]);

/* Black/white decision, threshold from config.h (QTR_BLACK_FROM):
   at or above the threshold = black, below = white. */
static inline uint8_t Qtr_IsBlack(uint16_t v) { return v >= QTR_BLACK_FROM; }

#endif /* QTR_H */
