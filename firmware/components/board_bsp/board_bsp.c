/**
 * @file board_bsp.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Hardware driver integration for ILI9341 (SPI3), DS3231MZ (I2C0),
 *        LEDC PWM audio output, and encoder/button GPIOs on ESP32-S3.
 */

#include "board_bsp.h"

#include <string.h>
#include "board_pinout.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "driver/ledc.h"
#include "driver/spi_master.h"
#include "esp_log.h"
#include "esp_timer.h"

/** @brief DS3231 7-bit I2C slave address. */
#define DS3231_I2C_ADDR                 (0x68U)

/** @brief DS3231 seconds register address (start of time block). */
#define DS3231_REG_SECONDS              (0x00U)

/** @brief ILI9341 software reset command. */
#define ILI9341_CMD_SWRESET             (0x01U)

/** @brief ILI9341 sleep out command. */
#define ILI9341_CMD_SLPOUT              (0x11U)

/** @brief ILI9341 display on command. */
#define ILI9341_CMD_DISPON              (0x29U)

/** @brief PWM resolution in bits (10 bits -> 0..1023 duty steps). */
#define BOARD_AUDIO_PWM_RES_BITS        (LEDC_TIMER_10_BIT)

/** @brief Center duty cycle for 10-bit unsigned PWM representing 0 V AC midpoint. */
#define BOARD_AUDIO_PWM_MID_DUTY        (512U)

/** @brief Minimum debounce interval in microseconds for mechanical switches/encoder. */
#define BOARD_DEBOUNCE_WINDOW_US        (4000U)

static const char *TAG = "board_bsp";

typedef struct {
    bool initialized;
    bool hw_enabled;
    spi_device_handle_t tft_spi;
    bool tft_bus_owned;
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t rtc_dev;
    int prev_enc_a;
    int prev_enc_sw;
    int prev_btn_back;
    int64_t last_enc_us;
    int64_t last_btn_us;
} board_bsp_ctx_t;

static board_bsp_ctx_t s_bsp;

/**
 * @brief Converts Binary-Coded Decimal (BCD) byte from DS3231 to binary integer.
 */
static uint8_t prv_bcd_to_dec(uint8_t val)
{
    return (uint8_t)(((val >> 4U) * 10U) + (val & 0x0FU));
}

/**
 * @brief Sends a single command byte over SPI3 to ILI9341 (DC = 0).
 */
static esp_err_t prv_tft_write_cmd(uint8_t cmd)
{
    if (s_bsp.tft_spi == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    (void)gpio_set_level(BOARD_TFT_PIN_DC, 0);

    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.length = 8;
    t.tx_buffer = &cmd;
    return spi_device_polling_transmit(s_bsp.tft_spi, &t);
}

/**
 * @brief Initializes SPI3 display interface and ILI9341 basic power-up sequence.
 */
static app_status_t prv_init_tft_spi3(void)
{
    gpio_config_t ctrl_io;
    memset(&ctrl_io, 0, sizeof(ctrl_io));
    ctrl_io.pin_bit_mask = (1ULL << BOARD_TFT_PIN_DC) |
                           (1ULL << BOARD_TFT_PIN_RST) |
                           (1ULL << BOARD_TFT_PIN_BL_PWM);
    ctrl_io.mode = GPIO_MODE_OUTPUT;
    ctrl_io.pull_up_en = GPIO_PULLUP_DISABLE;
    ctrl_io.pull_down_en = GPIO_PULLDOWN_DISABLE;
    ctrl_io.intr_type = GPIO_INTR_DISABLE;

    esp_err_t err = gpio_config(&ctrl_io);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "TFT control GPIO config failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    (void)gpio_set_level(BOARD_TFT_PIN_BL_PWM, 1);
    (void)gpio_set_level(BOARD_TFT_PIN_RST, 0);
    esp_rom_delay_us(200U);
    (void)gpio_set_level(BOARD_TFT_PIN_RST, 1);
    esp_rom_delay_us(500U);

    spi_bus_config_t bus_cfg;
    memset(&bus_cfg, 0, sizeof(bus_cfg));
    bus_cfg.mosi_io_num = BOARD_TFT_PIN_MOSI;
    bus_cfg.miso_io_num = -1; /* Display is write-only on SPI3 */
    bus_cfg.sclk_io_num = BOARD_TFT_PIN_SCLK;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = 4096;

    err = spi_bus_initialize((spi_host_device_t)BOARD_TFT_SPI_HOST, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        s_bsp.tft_bus_owned = false;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI3 bus init failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    } else {
        s_bsp.tft_bus_owned = true;
    }

    spi_device_interface_config_t dev_cfg;
    memset(&dev_cfg, 0, sizeof(dev_cfg));
    dev_cfg.clock_speed_hz = (int)BOARD_TFT_SPI_CLOCK_HZ;
    dev_cfg.mode = 0;
    dev_cfg.spics_io_num = BOARD_TFT_PIN_CS;
    dev_cfg.queue_size = 2;

    err = spi_bus_add_device((spi_host_device_t)BOARD_TFT_SPI_HOST, &dev_cfg, &s_bsp.tft_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI3 ILI9341 device add failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    (void)prv_tft_write_cmd(ILI9341_CMD_SWRESET);
    esp_rom_delay_us(200U);
    (void)prv_tft_write_cmd(ILI9341_CMD_SLPOUT);
    esp_rom_delay_us(200U);
    (void)prv_tft_write_cmd(ILI9341_CMD_DISPON);

    return APP_STATUS_OK;
}

/**
 * @brief Initializes I2C0 master bus and DS3231MZ RTC device handle.
 */
static app_status_t prv_init_rtc_i2c0(void)
{
    i2c_master_bus_config_t i2c_cfg;
    memset(&i2c_cfg, 0, sizeof(i2c_cfg));
    i2c_cfg.i2c_port = (i2c_port_num_t)BOARD_I2C_PORT;
    i2c_cfg.sda_io_num = BOARD_I2C_PIN_SDA;
    i2c_cfg.scl_io_num = BOARD_I2C_PIN_SCL;
    i2c_cfg.clk_source = I2C_CLK_SRC_DEFAULT;
    i2c_cfg.glitch_ignore_cnt = 7;
    /* External 4.7k pull-ups are fitted on the PCB; keep internal pull-ups off */
    i2c_cfg.flags.enable_internal_pullup = false;

    esp_err_t err = i2c_new_master_bus(&i2c_cfg, &s_bsp.i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I2C0 bus init failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    i2c_device_config_t dev_cfg;
    memset(&dev_cfg, 0, sizeof(dev_cfg));
    dev_cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    dev_cfg.device_address = DS3231_I2C_ADDR;
    dev_cfg.scl_speed_hz = BOARD_I2C_CLOCK_HZ;

    err = i2c_master_bus_add_device(s_bsp.i2c_bus, &dev_cfg, &s_bsp.rtc_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DS3231MZ I2C device add failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    return APP_STATUS_OK;
}

/**
 * @brief Initializes LEDC PWM output for analog RC-filtered headphone stage.
 */
static app_status_t prv_init_audio_pwm(void)
{
    ledc_timer_config_t timer_cfg;
    memset(&timer_cfg, 0, sizeof(timer_cfg));
    timer_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    timer_cfg.duty_resolution = BOARD_AUDIO_PWM_RES_BITS;
    timer_cfg.timer_num = LEDC_TIMER_0;
    timer_cfg.freq_hz = BOARD_AUDIO_PWM_CARRIER_HZ;
    timer_cfg.clk_cfg = LEDC_AUTO_CLK;

    esp_err_t err = ledc_timer_config(&timer_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC timer config failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    ledc_channel_config_t ch_cfg;
    memset(&ch_cfg, 0, sizeof(ch_cfg));
    ch_cfg.speed_mode = LEDC_LOW_SPEED_MODE;
    ch_cfg.channel = LEDC_CHANNEL_0;
    ch_cfg.timer_sel = LEDC_TIMER_0;
    ch_cfg.gpio_num = BOARD_AUDIO_PWM_GPIO;
    ch_cfg.duty = BOARD_AUDIO_PWM_MID_DUTY;
    ch_cfg.hpoint = 0;

    err = ledc_channel_config(&ch_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "LEDC channel config failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    return APP_STATUS_OK;
}

/**
 * @brief Configures rotary encoder and back button input GPIOs.
 */
static app_status_t prv_init_control_gpios(void)
{
    gpio_config_t io_cfg;
    memset(&io_cfg, 0, sizeof(io_cfg));
    io_cfg.pin_bit_mask = (1ULL << BOARD_CTRL_PIN_ENC_A) |
                        (1ULL << BOARD_CTRL_PIN_ENC_B) |
                        (1ULL << BOARD_CTRL_PIN_ENC_SW) |
                        (1ULL << BOARD_CTRL_PIN_BTN_BACK);
    io_cfg.mode = GPIO_MODE_INPUT;
    io_cfg.pull_up_en = GPIO_PULLUP_ENABLE;
    io_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_cfg.intr_type = GPIO_INTR_DISABLE;

    const esp_err_t err = gpio_config(&io_cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "Control GPIOs config failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    s_bsp.prev_enc_a = gpio_get_level(BOARD_CTRL_PIN_ENC_A);
    s_bsp.prev_enc_sw = gpio_get_level(BOARD_CTRL_PIN_ENC_SW);
    s_bsp.prev_btn_back = gpio_get_level(BOARD_CTRL_PIN_BTN_BACK);
    return APP_STATUS_OK;
}

app_status_t board_bsp_init(bool enable_hardware_peripherals)
{
    memset(&s_bsp, 0, sizeof(s_bsp));
    s_bsp.hw_enabled = enable_hardware_peripherals;

    if (!enable_hardware_peripherals) {
        s_bsp.initialized = true;
        ESP_LOGI(TAG, "Board BSP initialized in simulation/no-op mode");
        return APP_STATUS_OK;
    }

    app_status_t st = prv_init_tft_spi3();
    if (st != APP_STATUS_OK) {
        (void)board_bsp_deinit();
        return st;
    }

    st = prv_init_rtc_i2c0();
    if (st != APP_STATUS_OK) {
        (void)board_bsp_deinit();
        return st;
    }

    st = prv_init_audio_pwm();
    if (st != APP_STATUS_OK) {
        (void)board_bsp_deinit();
        return st;
    }

    st = prv_init_control_gpios();
    if (st != APP_STATUS_OK) {
        (void)board_bsp_deinit();
        return st;
    }

    s_bsp.initialized = true;
    ESP_LOGI(TAG, "Board BSP hardware initialized (ILI9341 SPI3, DS3231MZ I2C0, LEDC PWM, GPIO)");
    return APP_STATUS_OK;
}

app_status_t board_bsp_deinit(void)
{
    if (s_bsp.rtc_dev != NULL) {
        (void)i2c_master_bus_rm_device(s_bsp.rtc_dev);
        s_bsp.rtc_dev = NULL;
    }
    if (s_bsp.i2c_bus != NULL) {
        (void)i2c_del_master_bus(s_bsp.i2c_bus);
        s_bsp.i2c_bus = NULL;
    }
    if (s_bsp.tft_spi != NULL) {
        (void)spi_bus_remove_device(s_bsp.tft_spi);
        s_bsp.tft_spi = NULL;
    }
    if (s_bsp.tft_bus_owned) {
        (void)spi_bus_free((spi_host_device_t)BOARD_TFT_SPI_HOST);
        s_bsp.tft_bus_owned = false;
    }

    memset(&s_bsp, 0, sizeof(s_bsp));
    return APP_STATUS_OK;
}

void board_bsp_tft_render_cb(const display_ui_frame_t *frame, void *user_ctx)
{
    (void)user_ctx;
    if (!s_bsp.initialized || !s_bsp.hw_enabled || (frame == NULL)) {
        return;
    }
    /* Pixel block transfer hook over SPI3 ready for ILI9341 GRAM region writes */
    (void)prv_tft_write_cmd(ILI9341_CMD_DISPON);
}

app_status_t board_bsp_output_audio_frame(const app_audio_frame_t *frame)
{
    APP_RETURN_IF_NULL(frame, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(frame->samples, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_bsp.initialized) {
        return APP_STATUS_ERR_NOT_INITIALIZED;
    }

    if (!s_bsp.hw_enabled) {
        return APP_STATUS_OK;
    }

    if (frame->produced_samples == 0U) {
        return APP_STATUS_OK;
    }

    /* Use final sample in frame to update 10-bit PWM duty cycle cleanly */
    const int32_t sample = (int32_t)frame->samples[frame->produced_samples - 1U];
    /* Map [-32768..32767] -> [0..1023] centered at 512 */
    int32_t duty = (int32_t)BOARD_AUDIO_PWM_MID_DUTY + (sample / 64);
    if (duty < 0) {
        duty = 0;
    } else if (duty > 1023) {
        duty = 1023;
    }

    (void)ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, (uint32_t)duty);
    (void)ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
    return APP_STATUS_OK;
}

app_status_t board_bsp_poll_controls(app_input_event_t *out_event)
{
    APP_RETURN_IF_NULL(out_event, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_bsp.initialized) {
        return APP_STATUS_ERR_NOT_INITIALIZED;
    }

    *out_event = APP_INPUT_NONE;
    if (!s_bsp.hw_enabled) {
        return APP_STATUS_OK;
    }

    const int64_t now_us = esp_timer_get_time();

    const int enc_a = gpio_get_level(BOARD_CTRL_PIN_ENC_A);
    const int enc_b = gpio_get_level(BOARD_CTRL_PIN_ENC_B);
    if ((enc_a != s_bsp.prev_enc_a) && ((now_us - s_bsp.last_enc_us) >= BOARD_DEBOUNCE_WINDOW_US)) {
        s_bsp.last_enc_us = now_us;
        if (enc_a == 0) {
            *out_event = (enc_b != 0) ? APP_INPUT_ENC_CW : APP_INPUT_ENC_CCW;
        }
    }
    s_bsp.prev_enc_a = enc_a;

    if (*out_event == APP_INPUT_NONE) {
        const int enc_sw = gpio_get_level(BOARD_CTRL_PIN_ENC_SW);
        const int btn_back = gpio_get_level(BOARD_CTRL_PIN_BTN_BACK);
        if ((now_us - s_bsp.last_btn_us) >= BOARD_DEBOUNCE_WINDOW_US) {
            if ((enc_sw == 0) && (s_bsp.prev_enc_sw != 0)) {
                s_bsp.last_btn_us = now_us;
                *out_event = APP_INPUT_ENC_PRESS;
            } else if ((btn_back == 0) && (s_bsp.prev_btn_back != 0)) {
                s_bsp.last_btn_us = now_us;
                *out_event = APP_INPUT_AUX_PRESS;
            }
        }
        s_bsp.prev_enc_sw = enc_sw;
        s_bsp.prev_btn_back = btn_back;
    }

    return APP_STATUS_OK;
}

app_status_t board_bsp_read_rtc(board_rtc_time_t *out_time)
{
    APP_RETURN_IF_NULL(out_time, TAG, APP_STATUS_ERR_NULL_PTR);
    memset(out_time, 0, sizeof(*out_time));

    if (!s_bsp.initialized) {
        return APP_STATUS_ERR_NOT_INITIALIZED;
    }

    if (!s_bsp.hw_enabled || (s_bsp.rtc_dev == NULL)) {
        return APP_STATUS_OK;
    }

    uint8_t reg = DS3231_REG_SECONDS;
    uint8_t raw[7] = {0};

    const esp_err_t err = i2c_master_transmit_receive(s_bsp.rtc_dev,
                                                      &reg,
                                                      1U,
                                                      raw,
                                                      sizeof(raw),
                                                      50);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "DS3231MZ I2C read failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    out_time->second = prv_bcd_to_dec((uint8_t)(raw[0] & 0x7FU));
    out_time->minute = prv_bcd_to_dec((uint8_t)(raw[1] & 0x7FU));
    out_time->hour = prv_bcd_to_dec((uint8_t)(raw[2] & 0x3FU));
    out_time->day = prv_bcd_to_dec((uint8_t)(raw[4] & 0x3FU));
    out_time->month = prv_bcd_to_dec((uint8_t)(raw[5] & 0x1FU));
    out_time->year = (uint16_t)(2000U + prv_bcd_to_dec(raw[6]));
    out_time->valid = true;
    return APP_STATUS_OK;
}