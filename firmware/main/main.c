/**
 * @file main.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 2.1.0
 * @brief System entry point: runs deterministic 4-stage testbench (if enabled)
 *        and initializes the static FreeRTOS ultrasonic instrument controller.
 */

#include <string.h>
#include "app_controller.h"
#include "app_types.h"
#include "board_pinout.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"
#include "test_ultrasonic_suite.h"

/** @brief Default audible synthesis output rate (Hz). */
#define MAIN_AUDIO_OUTPUT_RATE_HZ       (16000U)

/** @brief Default sample block size processed per controller cycle. */
#define MAIN_BURST_SAMPLES_PER_TICK     (256U)

/** @brief Controller worker task period (ms). */
#define MAIN_LOOP_PERIOD_MS             (50U)

/** @brief Minimum UI refresh period (ms). */
#define MAIN_UI_REFRESH_MS              (100U)

static const char *TAG = "main";

/**
 * @brief Populates controller configuration aligned with board_pinout.h and
 *        no-PCB simulation/verification mode.
 */
static void prv_load_default_config(app_controller_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->acq_hw_cfg.spi_host = BOARD_ADC_SPI_HOST;
    cfg->acq_hw_cfg.pin_sclk = BOARD_ADC_PIN_SCLK;
    cfg->acq_hw_cfg.pin_miso = BOARD_ADC_PIN_MISO;
    cfg->acq_hw_cfg.pin_cs = BOARD_ADC_PIN_CS;
    cfg->acq_hw_cfg.spi_clock_hz = BOARD_ADC_SPI_CLOCK_HZ;
    cfg->acq_hw_cfg.sample_rate_hz = BOARD_ADC_SAMPLE_RATE_HZ;
    cfg->acq_hw_cfg.enable_hardware_spi = false;

    cfg->ui_cfg.min_refresh_interval_ms = MAIN_UI_REFRESH_MS;
    cfg->audio_output_rate_hz = MAIN_AUDIO_OUTPUT_RATE_HZ;
    cfg->burst_samples_per_tick = MAIN_BURST_SAMPLES_PER_TICK;
    cfg->loop_period_ms = MAIN_LOOP_PERIOD_MS;
    cfg->enable_worker_task = true;
}

void app_main(void)
{
#if defined(CONFIG_USM_RUN_TESTBENCH)
    if (!test_ultrasonic_run_all()) {
        ESP_LOGE(TAG, "Deterministic testbench failed; halting boot.");
        return;
    }
#endif

    app_controller_config_t cfg = {0};
    prv_load_default_config(&cfg);

    if (app_controller_init(&cfg) != APP_STATUS_OK) {
        ESP_LOGE(TAG, "Controller initialization failed; halting.");
        return;
    }

    /* Allow one tick so the static worker task records initial stack usage */
    vTaskDelay(pdMS_TO_TICKS(MAIN_LOOP_PERIOD_MS));

    char health_report[128] = {0};
    if (app_controller_format_support_report(health_report, sizeof(health_report)) == APP_STATUS_OK) {
        ESP_LOGI(TAG, "Post-boot telemetry | %s", health_report);
    }

    ESP_LOGI(TAG, "Boot complete; static FreeRTOS worker task running.");
}