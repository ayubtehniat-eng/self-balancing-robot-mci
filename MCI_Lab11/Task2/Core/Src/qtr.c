/**
  ******************************************************************************
  * @file    qtr.c
  * @brief   QTR-8A on ADC3, register level (the project has no HAL ADC driver).
  *
  * Each read converts one channel at a time: write the channel into SQR1,
  * start, wait for end-of-conversion, read DR. Eight of those take about
  * 50 us, which is fine in the main loop.
  ******************************************************************************
  */
#include "qtr.h"

/* Sensor n is on this ADC3 channel / pin (STM32F303xC datasheet) */
static const uint8_t qtr_channel[QTR_COUNT] = {
    1,   /* QTR 1 : PB1  = ADC3_IN1  */
    12,  /* QTR 2 : PB0  = ADC3_IN12 */
    5,   /* QTR 3 : PB13 = ADC3_IN5  */
    7,   /* QTR 4 : PD10 = ADC3_IN7  */
    8,   /* QTR 5 : PD11 = ADC3_IN8  */
    9,   /* QTR 6 : PD12 = ADC3_IN9  */
    10,  /* QTR 7 : PD13 = ADC3_IN10 */
    11,  /* QTR 8 : PD14 = ADC3_IN11 */
};

static void delay_us(uint32_t us)
{
    /* Rough busy-wait; only used once at start-up. 72 MHz core. */
    for (volatile uint32_t i = 0; i < us * 18U; i++) { }
}

void Qtr_Init(void)
{
    /* Clocks: GPIOB, GPIOD and the ADC3/4 block */
    RCC->AHBENR |= RCC_AHBENR_GPIOBEN | RCC_AHBENR_GPIODEN | RCC_AHBENR_ADC34EN;
    (void)RCC->AHBENR;

    /* Pins to analog mode (MODER = 11), no pull */
    const uint32_t pb_pins[] = { 0, 1, 13 };
    for (int i = 0; i < 3; i++)
    {
        GPIOB->MODER |= (3UL << (2U * pb_pins[i]));
        GPIOB->PUPDR &= ~(3UL << (2U * pb_pins[i]));
    }
    for (uint32_t p = 10; p <= 14; p++)
    {
        GPIOD->MODER |= (3UL << (2U * p));
        GPIOD->PUPDR &= ~(3UL << (2U * p));
    }

    /* ADC clock: synchronous, HCLK / 2 = 36 MHz (needs the RCC ADC34
       prescaler left at its reset value "off", which it is) */
    ADC34_COMMON->CCR = (ADC34_COMMON->CCR & ~ADC_CCR_CKMODE) | ADC_CCR_CKMODE_1;

    /* Voltage regulator: 00 -> 01, then wait at least 10 us */
    ADC3->CR &= ~ADC_CR_ADVREGEN;
    ADC3->CR |= ADC_CR_ADVREGEN_0;
    delay_us(20);

    /* Calibrate (single-ended), ADC must be disabled */
    ADC3->CR &= ~ADC_CR_ADCALDIF;
    ADC3->CR |= ADC_CR_ADCAL;
    uint32_t t0 = HAL_GetTick();
    while ((ADC3->CR & ADC_CR_ADCAL) && (HAL_GetTick() - t0 < 10U)) { }

    /* Sampling time 61.5 cycles (code 5) on every channel we use. The QTR
       outputs have a fairly high impedance, so a long sample is safer. */
    for (int i = 0; i < QTR_COUNT; i++)
    {
        uint32_t ch = qtr_channel[i];
        if (ch <= 9) ADC3->SMPR1 = (ADC3->SMPR1 & ~(7UL << (3U * ch)))        | (5UL << (3U * ch));
        else         ADC3->SMPR2 = (ADC3->SMPR2 & ~(7UL << (3U * (ch - 10)))) | (5UL << (3U * (ch - 10)));
    }

    /* 12-bit, right aligned, single conversion, software trigger
       (CFGR reset value), overrun: keep the newest */
    ADC3->CFGR |= ADC_CFGR_OVRMOD;

    /* Enable and wait until ready */
    ADC3->ISR = ADC_ISR_ADRDY;
    ADC3->CR |= ADC_CR_ADEN;
    t0 = HAL_GetTick();
    while (!(ADC3->ISR & ADC_ISR_ADRDY) && (HAL_GetTick() - t0 < 10U)) { }
}

void Qtr_ReadAll(uint16_t out[QTR_COUNT])
{
    for (int i = 0; i < QTR_COUNT; i++)
    {
        ADC3->SQR1 = ((uint32_t)qtr_channel[i] << ADC_SQR1_SQ1_Pos);  /* L = 0: 1 conversion */
        ADC3->ISR  = ADC_ISR_EOC | ADC_ISR_EOS | ADC_ISR_OVR;
        ADC3->CR  |= ADC_CR_ADSTART;

        uint32_t guard = 0;
        while (!(ADC3->ISR & ADC_ISR_EOC) && ++guard < 20000U) { }
        out[i] = (uint16_t)(ADC3->DR & 0xFFFU);
    }
}
