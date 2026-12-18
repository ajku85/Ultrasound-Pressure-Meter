/**
 * @file board_pinout.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.1.0
 * @brief Hardware pinout and peripheral bus definitions aligned 1:1 with
 *        EasyEDA Schematic (UltrasonicSensorv) and SPICE Simulation Report.
 */

#ifndef BOARD_PINOUT_H
#define BOARD_PINOUT_H

#ifdef __cplusplus
extern "C" {
#endif

/* 1. EXTERNAL ADC STAGE (ADS7042IDCUR - 12-bit SAR ADC on SPI2 / FSPI)      */
/*    SPICE Spec: Ts = 1 us (1 MSPS), tacq = 300 ns, SCLK = 20 MHz           */
#define BOARD_ADC_SPI_HOST              (1)         /* SPI2_HOST */
#define BOARD_ADC_PIN_CS                (10)        /* Net: ADC_CS */
#define BOARD_ADC_PIN_SCLK              (12)        /* Net: ADC_SCLK */
#define BOARD_ADC_PIN_MISO              (13)        /* Net: ADC_MISO */
#define BOARD_ADC_SPI_CLOCK_HZ          (20000000U) /* 20 MHz SCLK (16 clks = 800 ns) */
#define BOARD_ADC_SAMPLE_RATE_HZ        (1000000U)  /* 1.0 MSPS (Ts = 1 us) */

/* 2. ANALOG FRONT-END GAIN COMPENSATION (IM73A135V01 + OPA2392DR)           */
#define BOARD_AFE_PASSBAND_GAIN_DB      (5.56f)

/* 3. DISPLAY STAGE (ILI9341 TFT LCD on SPI3 - No touch to prevent noise)    */
#define BOARD_TFT_SPI_HOST              (2)         /* SPI3_HOST */
#define BOARD_TFT_PIN_CS                (5)         /* Net: TFT_CS */
#define BOARD_TFT_PIN_SCLK              (6)         /* Net: TFT_SCLK */
#define BOARD_TFT_PIN_MOSI              (7)         /* Net: TFT_MOSI */
#define BOARD_TFT_PIN_DC                (4)         /* Net: TFT_DC */
#define BOARD_TFT_PIN_RST               (15)        /* Net: TFT_RST */
#define BOARD_TFT_PIN_BL_PWM            (16)        /* Net: TFT_BL_PWM */
#define BOARD_TFT_SPI_CLOCK_HZ          (26000000U) /* 26 MHz SPI pixel clock */

/* 4. USER CONTROLS (Rotary Encoder + Back Button with external RC filters)  */
#define BOARD_CTRL_PIN_ENC_A            (1)         /* Net: ENC_A */
#define BOARD_CTRL_PIN_ENC_B            (2)         /* Net: ENC_B */
#define BOARD_CTRL_PIN_ENC_SW           (3)         /* Net: ENC_SW */
#define BOARD_CTRL_PIN_BTN_BACK         (14)        /* Net: BTN_BACK */

/* 5. RTC & BACKUP STAGE (DS3231MZ on I2C0 with 4.7k external pull-ups)      */
#define BOARD_I2C_PORT                  (0)         /* I2C_NUM_0 */
#define BOARD_I2C_PIN_SDA               (8)         /* Net: I2C_SDA */
#define BOARD_I2C_PIN_SCL               (9)         /* Net: I2C_SCL */
#define BOARD_RTC_PIN_INT               (11)        /* Net: RTC_INT */
#define BOARD_I2C_CLOCK_HZ              (400000U)   /* 400 kHz Fast-Mode I2C */

/* 6. AUDIO OUTPUT STAGE (PWM LEDC -> Analog RC Filter -> Headphone Amp)     */
#define BOARD_AUDIO_PWM_GPIO            (17)        /* Net: AUD_PWM */
#define BOARD_AUDIO_PWM_CARRIER_HZ      (62500U)    /* 62.5 kHz 10-bit PWM carrier */

#ifdef __cplusplus
}
#endif

#endif /* BOARD_PINOUT_H */