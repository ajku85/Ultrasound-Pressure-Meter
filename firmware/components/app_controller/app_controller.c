/**
 * @file app_controller.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.3.0
 * @brief Top-level deterministic controller orchestrating ADS7042 acquisition,
 *        DSP/audio engine, display UI, CLI service, NVS config persistence,
 *        and board_bsp hardware peripherals on ESP32-S3.
 */

#include "app_controller.h"

#include <stdio.h>
#include <string.h>
#include "board_bsp.h"
#include "board_pinout.h"
#include "cli_service.h"
#include "config_manager.h"
#include "display_ui.h"
#include "dsp_audio_engine.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sensor_acq.h"

/** @brief Default acquisition sample rate (Hz) aligned with 1 MSPS design[cite: 5]. */
#define CTRL_DEFAULT_ACQ_SR_HZ          (BOARD_ADC_SAMPLE_RATE_HZ)

/** @brief Default audible synthesis output rate (Hz). */
#define CTRL_DEFAULT_AUDIO_SR_HZ        (16000U)

/** @brief Default samples processed per controller tick. */
#define CTRL_DEFAULT_BURST_SAMPLES      (256U)

/** @brief Default worker task loop period (ms). */
#define CTRL_DEFAULT_LOOP_PERIOD_MS     (20U)

/** @brief Worker task priority (above IDLE, below high-priority ISR/timer tasks). */
#define CTRL_WORKER_TASK_PRIORITY       (5U)

/** @brief Static stack size in words (4096 words = 16384 bytes on 32-bit Xtensa). */
#define CTRL_WORKER_STACK_WORDS         (4096U)

/** @brief Poll DS3231MZ RTC every 50 steps (~1 s at 20 ms tick) to avoid I2C overhead. */
#define CTRL_RTC_POLL_INTERVAL_STEPS    (50U)

static const char *TAG = "app_ctrl";

/**
 * @brief Private controller runtime state encapsulated with static linkage.
 */
typedef struct {
    app_controller_config_t cfg;
    app_config_t active_cfg;
    int16_t sample_scratch[APP_MAX_SAMPLE_BLOCK_SIZE];
    int16_t audio_scratch[APP_MAX_SAMPLE_BLOCK_SIZE];
    uint32_t step_counter;
    uint32_t last_overrun_count;
    uint32_t last_spi_error_count;
    uint32_t last_battery_mv;
    board_rtc_time_t last_rtc_time;
    bool initialized;
    volatile bool worker_running;
    TaskHandle_t worker_task;
    StaticTask_t worker_tcb;
    StackType_t worker_stack[CTRL_WORKER_STACK_WORDS];
} app_controller_ctx_t;

static app_controller_ctx_t s_ctrl = {0};

/**
 * @brief Tears down initialized subsystems in reverse dependency order.
 */
static void prv_teardown_partial(void)
{
    (void)cli_service_deinit();
    (void)display_ui_deinit();
    (void)dsp_audio_engine_deinit();
    (void)sensor_acq_deinit();
    (void)board_bsp_deinit();
    (void)config_manager_deinit();
}

/**
 * @brief Applies a validated configuration across config_manager, DSP, and UI,
 *        checking status codes so subsystems never silently desynchronize.
 */
static app_status_t prv_apply_config_internal(const app_config_t *new_cfg)
{
    APP_RETURN_IF_NULL(new_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    app_status_t st = config_manager_set(new_cfg);
    if (st != APP_STATUS_OK) {
        return st;
    }

    st = dsp_audio_engine_set_config(new_cfg);
    if (st != APP_STATUS_OK) {
        APP_LOG_ERR_RETURN(TAG, st, "Failed to apply configuration to DSP engine");
    }

    st = display_ui_sync_config(new_cfg);
    if (st != APP_STATUS_OK) {
        APP_LOG_ERR_RETURN(TAG, st, "Failed to synchronize configuration with Display UI");
    }

    s_ctrl.active_cfg = *new_cfg;
    return APP_STATUS_OK;
}

/**
 * @brief Default simulated display callback printing structured meter/menu lines.
 */
static void prv_sim_display_cb(const display_ui_frame_t *frame, void *user_ctx)
{
    (void)user_ctx;
    if (frame == NULL) {
        return;
    }

    ESP_LOGI(TAG, "=== SIM DISPLAY [%s | %u/%u] ===",
             app_condition_to_str(frame->condition),
             (unsigned)frame->filled_segments,
             (unsigned)DISPLAY_UI_BAR_SEGMENTS);
    for (size_t i = 0U; i < frame->line_count; ++i) {
        ESP_LOGI(TAG, "  %s", frame->lines[i]);
    }
}

/**
 * @brief Generates synthetic ultrasonic test samples when no physical ADC samples
 *        have been pushed in simulation mode.
 */
static void prv_fill_sim_samples(int16_t *dst, size_t count, uint32_t step_idx)
{
    const uint32_t phase_mod = step_idx % 32U;
    int32_t amp = 420;

    if (phase_mod < 8U) {
        amp = 120;
    } else if (phase_mod < 16U) {
        amp = 650;
    } else if (phase_mod < 24U) {
        amp = 1650;
    }

    for (size_t i = 0U; i < count; ++i) {
        const int32_t sq = ((i % 4U) < 2U) ? amp : -amp;
        dst[i] = (int16_t)sq;
    }
}

/**
 * @brief FreeRTOS static worker task driving periodic acquisition, DSP, audio,
 *        UI rendering, and CLI processing.
 */
static void prv_controller_worker_task(void *arg)
{
    (void)arg;
    const TickType_t period_ticks = pdMS_TO_TICKS(s_ctrl.cfg.loop_period_ms > 0U
                                                      ? s_ctrl.cfg.loop_period_ms
                                                      : CTRL_DEFAULT_LOOP_PERIOD_MS);
    TickType_t last_wake = xTaskGetTickCount();

    while (s_ctrl.worker_running) {
        app_audio_frame_t audio_frame = {0};
        audio_frame.samples = s_ctrl.audio_scratch;
        audio_frame.capacity_samples = s_ctrl.cfg.burst_samples_per_tick;
        audio_frame.sample_rate_hz = s_ctrl.cfg.audio_output_rate_hz;

        (void)app_controller_step(&audio_frame);
        vTaskDelayUntil(&last_wake, period_ticks);
    }

    s_ctrl.worker_task = NULL;
    vTaskDelete(NULL);
}

app_status_t app_controller_init(const app_controller_config_t *cfg)
{
    if (s_ctrl.initialized) {
        (void)app_controller_deinit();
    }

    memset(&s_ctrl, 0, sizeof(s_ctrl));

    if (cfg != NULL) {
        s_ctrl.cfg = *cfg;
    }

    if (s_ctrl.cfg.acq_hw_cfg.sample_rate_hz == 0U) {
        s_ctrl.cfg.acq_hw_cfg.sample_rate_hz = CTRL_DEFAULT_ACQ_SR_HZ;
    }
    if (s_ctrl.cfg.acq_hw_cfg.spi_clock_hz == 0U) {
        s_ctrl.cfg.acq_hw_cfg.spi_clock_hz = BOARD_ADC_SPI_CLOCK_HZ;
    }
    if (s_ctrl.cfg.audio_output_rate_hz == 0U) {
        s_ctrl.cfg.audio_output_rate_hz = CTRL_DEFAULT_AUDIO_SR_HZ;
    }
    if ((s_ctrl.cfg.burst_samples_per_tick == 0U) ||
        (s_ctrl.cfg.burst_samples_per_tick > APP_MAX_SAMPLE_BLOCK_SIZE)) {
        s_ctrl.cfg.burst_samples_per_tick = CTRL_DEFAULT_BURST_SAMPLES;
    }
    if (s_ctrl.cfg.loop_period_ms == 0U) {
        s_ctrl.cfg.loop_period_ms = CTRL_DEFAULT_LOOP_PERIOD_MS;
    }
    if (s_ctrl.cfg.ui_cfg.render_cb == NULL) {
        s_ctrl.cfg.ui_cfg.render_cb = s_ctrl.cfg.acq_hw_cfg.enable_hardware_spi
                                          ? (display_ui_render_cb_t)board_bsp_tft_render_cb
                                          : (display_ui_render_cb_t)prv_sim_display_cb;
    }

    app_status_t st = config_manager_init(&s_ctrl.active_cfg);
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    st = board_bsp_init(s_ctrl.cfg.acq_hw_cfg.enable_hardware_spi);
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    st = sensor_acq_init(&s_ctrl.cfg.acq_hw_cfg);
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    st = dsp_audio_engine_init(&s_ctrl.active_cfg,
                               s_ctrl.cfg.acq_hw_cfg.sample_rate_hz,
                               s_ctrl.cfg.audio_output_rate_hz);
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    st = display_ui_init(&s_ctrl.active_cfg, &s_ctrl.cfg.ui_cfg);
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    st = cli_service_init();
    if (st != APP_STATUS_OK) {
        prv_teardown_partial();
        return st;
    }

    s_ctrl.initialized = true;

    if (s_ctrl.cfg.enable_worker_task) {
        st = app_controller_start();
        if (st != APP_STATUS_OK) {
            prv_teardown_partial();
            memset(&s_ctrl, 0, sizeof(s_ctrl));
            return st;
        }
    }

    ESP_LOGI(TAG, "Ultrasonic controller initialized (static task + semaphore + BSP)");
    return APP_STATUS_OK;
}

app_status_t app_controller_start(void)
{
    if (!s_ctrl.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Controller not initialized");
    }

    if (s_ctrl.worker_running && (s_ctrl.worker_task != NULL)) {
        return APP_STATUS_OK;
    }

    s_ctrl.worker_running = true;
    s_ctrl.worker_task = xTaskCreateStatic(prv_controller_worker_task,
                                          "usm_ctrl_task",
                                          CTRL_WORKER_STACK_WORDS,
                                          NULL,
                                          CTRL_WORKER_TASK_PRIORITY,
                                          s_ctrl.worker_stack,
                                          &s_ctrl.worker_tcb);
    if (s_ctrl.worker_task == NULL) {
        s_ctrl.worker_running = false;
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NO_MEMORY,
                           "Failed to create static controller task");
    }

    return APP_STATUS_OK;
}

static app_status_t prv_controller_stop(void)
{
    if (!s_ctrl.initialized) {
        return APP_STATUS_ERR_NOT_INITIALIZED;
    }

    s_ctrl.worker_running = false;
    for (uint32_t i = 0U; (i < 50U) && (s_ctrl.worker_task != NULL); ++i) {
        vTaskDelay(pdMS_TO_TICKS(10U));
    }
    return APP_STATUS_OK;
}

app_status_t app_controller_deinit(void)
{
    (void)prv_controller_stop();
    prv_teardown_partial();
    memset(&s_ctrl, 0, sizeof(s_ctrl));
    return APP_STATUS_OK;
}

app_status_t app_controller_step(app_audio_frame_t *io_audio_frame)
{
    if (!s_ctrl.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Controller not initialized");
    }

    app_input_event_t hw_ev = APP_INPUT_NONE;
    bool hw_cfg_changed = false;
    if (board_bsp_poll_controls(&hw_ev) == APP_STATUS_OK) {
        if (hw_ev != APP_INPUT_NONE) {
            if (display_ui_handle_input(hw_ev, &hw_cfg_changed) == APP_STATUS_OK) {
                if (hw_cfg_changed) {
                    app_config_t updated_cfg = {0};
                    if (display_ui_get_working_config(&updated_cfg) == APP_STATUS_OK) {
                        (void)prv_apply_config_internal(&updated_cfg);
                    }
                }
            }
        }
    }

    if ((s_ctrl.step_counter % CTRL_RTC_POLL_INTERVAL_STEPS) == 0U) {
        board_rtc_time_t rtc_now = {0};
        if (board_bsp_read_rtc(&rtc_now) == APP_STATUS_OK && rtc_now.valid) {
            s_ctrl.last_rtc_time = rtc_now;
        }
    }

    const size_t target_burst = s_ctrl.cfg.burst_samples_per_tick;

    if (s_ctrl.cfg.acq_hw_cfg.enable_hardware_spi) {
        const app_status_t burst_st = sensor_acq_poll_hardware_burst(target_burst);
        if ((burst_st != APP_STATUS_OK) && (burst_st != APP_STATUS_ERR_NO_MEMORY)) {
            sensor_acq_stats_t err_stats = {0};
            if (sensor_acq_get_stats(&err_stats) == APP_STATUS_OK) {
                s_ctrl.last_spi_error_count = err_stats.spi_error_count;
            }
            return burst_st;
        }
    }

    size_t popped = 0U;
    const app_status_t pop_st = sensor_acq_pop_samples(s_ctrl.sample_scratch,
                                                       target_burst,
                                                       &popped);
    if (pop_st != APP_STATUS_OK) {
        return pop_st;
    }

    if (popped == 0U) {
        if (s_ctrl.cfg.acq_hw_cfg.enable_hardware_spi) {
            return APP_STATUS_OK;
        }
        prv_fill_sim_samples(s_ctrl.sample_scratch, target_burst, s_ctrl.step_counter);
        popped = target_burst;
    }

    sensor_acq_stats_t acq_stats = {0};
    (void)sensor_acq_get_stats(&acq_stats);
    s_ctrl.last_overrun_count = acq_stats.overrun_count;
    s_ctrl.last_spi_error_count = acq_stats.spi_error_count;

    app_measurement_snapshot_t snap = {0};
    app_status_t st = dsp_audio_engine_process_block(s_ctrl.sample_scratch,
                                                     popped,
                                                     acq_stats.overrun_count,
                                                     &snap);
    if (st != APP_STATUS_OK) {
        return st;
    }

    st = display_ui_update_measurement(&snap);
    if (st != APP_STATUS_OK) {
        return st;
    }

    display_ui_diag_info_t diag = {0};
    diag.ring_buffered_samples = (uint32_t)acq_stats.buffered_samples;
    diag.ring_overrun_count = acq_stats.overrun_count;
    diag.spi_error_count = acq_stats.spi_error_count;
    diag.battery_mv = s_ctrl.last_battery_mv;
    diag.nvs_ready = true;
    diag.audio_active = (s_ctrl.active_cfg.audio_mode != APP_AUDIO_MODE_MUTED) &&
                        (s_ctrl.active_cfg.headphone_gain_pct > 0U);
    (void)display_ui_update_diagnostics(&diag);

    display_ui_frame_t frame = {0};
    (void)display_ui_render(false, &frame);

    if (io_audio_frame != NULL) {
        st = dsp_audio_engine_render_audible_frame(s_ctrl.sample_scratch,
                                                   popped,
                                                   io_audio_frame);
        if (st != APP_STATUS_OK) {
            return st;
        }
        (void)board_bsp_output_audio_frame(io_audio_frame);
    }

    s_ctrl.step_counter++;
    return APP_STATUS_OK;
}

app_status_t app_controller_format_support_report(char *out_buf, size_t buf_len)
{
    APP_RETURN_IF_NULL(out_buf, TAG, APP_STATUS_ERR_NULL_PTR);
    if (buf_len == 0U) {
        return APP_STATUS_ERR_INVALID_ARG;
    }

    const uint32_t free_heap = (uint32_t)esp_get_free_heap_size();
    const uint32_t min_heap = (uint32_t)esp_get_minimum_free_heap_size();
    uint32_t stack_hwm_bytes = 0U;
    if (s_ctrl.worker_task != NULL) {
        stack_hwm_bytes = (uint32_t)(uxTaskGetStackHighWaterMark(s_ctrl.worker_task) * sizeof(StackType_t));
    }

    const int written = snprintf(out_buf,
                                 buf_len,
                                 "HEALTH: HEAP=%lu MIN_HEAP=%lu STK_HWM=%lu OVR=%lu SPI_ERR=%lu",
                                 (unsigned long)free_heap,
                                 (unsigned long)min_heap,
                                 (unsigned long)stack_hwm_bytes,
                                 (unsigned long)s_ctrl.last_overrun_count,
                                 (unsigned long)s_ctrl.last_spi_error_count);
    if ((written < 0) || ((size_t)written >= buf_len)) {
        return APP_STATUS_ERR_NO_MEMORY;
    }
    return APP_STATUS_OK;
}