/**
 * @file app_controller.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Top-level ultrasonic instrument orchestrator coordinating static
 *        FreeRTOS tasks, binary-semaphore acquisition, DSP, UI, and diagnostics.
 */

#ifndef APP_CONTROLLER_H
#define APP_CONTROLLER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"
#include "display_ui.h"
#include "sensor_acq.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief System-level configuration passed to @c app_controller_init.
 */
typedef struct {
    sensor_acq_hw_config_t acq_hw_cfg;  /**< ADC/SPI2 acquisition parameters. */
    display_ui_config_t ui_cfg;         /**< Display UI callback and refresh interval. */
    uint32_t audio_output_rate_hz;      /**< Audible headphone PCM output rate in Hz. */
    size_t burst_samples_per_tick;      /**< Number of ultrasonic samples processed per step. */
    uint32_t loop_period_ms;            /**< Worker loop period / semaphore wait timeout in ms. */
    bool enable_worker_task;            /**< True to launch the static FreeRTOS worker task. */
} app_controller_config_t;

/**
 * @brief Initializes all instrument subsystems (config, acquisition, DSP, UI, CLI)
 *        in deterministic dependency order.
 *
 * @param[in] app_cfg Pointer to controller configuration (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p app_cfg is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if configuration parameters are out of range.
 */
app_status_t app_controller_init(const app_controller_config_t *app_cfg);

/**
 * @brief Launches the static FreeRTOS worker task when @c enable_worker_task is true.
 *
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if controller is not initialized.
 * - @c APP_STATUS_ERR_NO_MEMORY if static task creation fails.
 */
app_status_t app_controller_start(void);

/**
 * @brief Executes one deterministic acquisition-DSP-UI-diagnostics control step.
 *
 * @param[out] out_audio_frame Optional PCM buffer populated with audible output.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if controller is not initialized.
 */
app_status_t app_controller_step(app_audio_frame_t *out_audio_frame);

/**
 * @brief Formats a compact key-value health telemetry line (heap, stack watermark,
 *        overruns, SPI errors) for local CLI or future remote support transport.
 *
 * @param[out] out_buf Destination character buffer (must not be NULL).
 * @param[in]  buf_len Size of @p out_buf in bytes (must be >= 64).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_buf is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if @p buf_len is too small.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if controller is not initialized.
 */
app_status_t app_controller_format_support_report(char *out_buf, size_t buf_len);

/**
 * @brief Stops the worker task cleanly and deinitializes all subsystems.
 *
 * @return @c APP_STATUS_OK on completion.
 */
app_status_t app_controller_deinit(void);

#ifdef __cplusplus
}
#endif

#endif /* APP_CONTROLLER_H */