/**
* @file board_bsp.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Board Support Package integrating ILI9341 (SPI3), DS3231MZ (I2C0),
 *        LEDC PWM headphone audio output, and rotary encoder / button inputs.
 */

#ifndef BOARD_BSP_H
#define BOARD_BSP_H

#include <stdbool.h>
#include <stdint.h>
#include "app_types.h"
#include "display_ui.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief RTC date/time snapshot read from DS3231MZ over I2C0.
 */
typedef struct {
    uint16_t year;
    uint8_t month;
    uint8_t day;
    uint8_t hour;
    uint8_t minute;
    uint8_t second;
    bool valid;
} board_rtc_time_t;

/**
 * @brief Initializes physical board peripherals according to config.
 *        When enable_hardware_peripherals is false, operates in safe no-op mode.
 */
app_status_t board_bsp_init(bool enable_hardware_peripherals);

/**
 * @brief Deinitializes physical board peripherals and releases bus handles.
 */
app_status_t board_bsp_deinit(void);

/**
 * @brief Display render callback compatible with display_ui_config_t.render_cb.
 */
void board_bsp_tft_render_cb(const display_ui_frame_t *frame, void *user_ctx);
/**
 * @brief Outputs a synthesized audible PCM frame through the PWM headphone stage.
 */
app_status_t board_bsp_output_audio_frame(const app_audio_frame_t *frame);

/**
 * @brief Polls rotary encoder and back button GPIOs with time-based debounce.
 */
app_status_t board_bsp_poll_controls(app_input_event_t *out_event);

/**
 * @brief Reads current time from DS3231MZ over I2C0.
 */
app_status_t board_bsp_read_rtc(board_rtc_time_t *out_time);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_BSP_H */