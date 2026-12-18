/**
 * @file cli_service.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Safe command parser and diagnostic/configuration handler using a
 *        static FreeRTOS mutex with zero heap allocation.
 */

#include "cli_service.h"

#include <errno.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "config_manager.h"
#include "dsp_audio_engine.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "sensor_acq.h"

/** @brief Bounded timeout in milliseconds for acquiring the CLI mutex. */
#define CLI_MUTEX_TIMEOUT_MS            (500U)

static const char *TAG = "cli_svc";

/**
 * @brief Private CLI state encapsulated with static linkage.
 */
typedef struct {
    StaticSemaphore_t lock_buf;
    SemaphoreHandle_t lock;
    bool initialized;
} cli_service_ctx_t;

static cli_service_ctx_t s_cli_ctx;

/**
 * @brief Acquires the CLI mutex safely within @p wait_ticks.
 */
static bool prv_lock(TickType_t wait_ticks)
{
    if (s_cli_ctx.lock == NULL) {
        return false;
    }
    return (xSemaphoreTake(s_cli_ctx.lock, wait_ticks) == pdTRUE);
}

/**
 * @brief Releases the CLI mutex.
 */
static void prv_unlock(void)
{
    if (s_cli_ctx.lock != NULL) {
        (void)xSemaphoreGive(s_cli_ctx.lock);
    }
}

/**
 * @brief Writes a formatted string into @p buf safely and guarantees NUL termination.
 */
static void prv_write_resp(char *buf, size_t cap, const char *msg)
{
    if ((buf == NULL) || (cap == 0U)) {
        return;
    }
    if (msg == NULL) {
        buf[0] = '\0';
        return;
    }
    (void)snprintf(buf, cap, "%s", msg);
}

/**
 * @brief Parses a finite float argument strictly using strtof.
 */
static bool prv_parse_float_strict(const char *str, float *out_val)
{
    if ((str == NULL) || (str[0] == '\0') || (out_val == NULL)) {
        return false;
    }

    errno = 0;
    char *endptr = NULL;
    const float parsed = strtof(str, &endptr);

    if ((errno == ERANGE) || (endptr == str) || (*endptr != '\0')) {
        return false;
    }
    if (!app_is_finite_f(parsed)) {
        return false;
    }

    *out_val = parsed;
    return true;
}

/**
 * @brief Parses an unsigned integer in [min_v, max_v] strictly using strtoul.
 */
static bool prv_parse_uint32_range(const char *str,
                                   uint32_t min_v,
                                   uint32_t max_v,
                                   uint32_t *out_val)
{
    if ((str == NULL) || (str[0] == '\0') || (out_val == NULL)) {
        return false;
    }
    if (str[0] == '-') {
        return false;
    }

    errno = 0;
    char *endptr = NULL;
    const unsigned long parsed = strtoul(str, &endptr, 10);

    if ((errno == ERANGE) || (endptr == str) || (*endptr != '\0')) {
        return false;
    }
    if ((parsed < (unsigned long)min_v) || (parsed > (unsigned long)max_v)) {
        return false;
    }

    *out_val = (uint32_t)parsed;
    return true;
}

/**
 * @brief Tokenizes a mutable copy of a command line by ASCII whitespace.
 */
static size_t prv_tokenize(char *work_buf, char *argv[], size_t max_tokens)
{
    size_t argc = 0U;
    char *cursor = work_buf;

    while ((*cursor != '\0') && (argc < max_tokens)) {
        while ((*cursor == ' ') || (*cursor == '\t') ||
               (*cursor == '\r') || (*cursor == '\n')) {
            cursor++;
        }
        if (*cursor == '\0') {
            break;
        }

        argv[argc++] = cursor;

        while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != '\t') &&
               (*cursor != '\r') && (*cursor != '\n')) {
            cursor++;
        }
        if (*cursor != '\0') {
            *cursor = '\0';
            cursor++;
        }
    }

    return argc;
}

/**
 * @brief Applies a validated configuration change to config_manager and dsp_audio_engine.
 */
static app_status_t prv_apply_cfg_update(const app_config_t *updated_cfg,
                                         bool *out_cfg_updated)
{
    app_status_t st = config_manager_set(updated_cfg);
    if (st != APP_STATUS_OK) {
        return st;
    }

    st = dsp_audio_engine_set_config(updated_cfg);
    if (st != APP_STATUS_OK) {
        return st;
    }

    if (out_cfg_updated != NULL) {
        *out_cfg_updated = true;
    }
    return APP_STATUS_OK;
}

app_status_t cli_service_init(void)
{
    memset(&s_cli_ctx, 0, sizeof(s_cli_ctx));

    s_cli_ctx.lock = xSemaphoreCreateMutexStatic(&s_cli_ctx.lock_buf);
    APP_RETURN_IF_NULL(s_cli_ctx.lock, TAG, APP_STATUS_ERR_NO_MEMORY);

    if (!prv_lock(pdMS_TO_TICKS(CLI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout locking CLI service on init");
    }

    s_cli_ctx.initialized = true;
    prv_unlock();
    ESP_LOGI(TAG, "CLI service initialized (static mutex)");
    return APP_STATUS_OK;
}

app_status_t cli_service_deinit(void)
{
    if (s_cli_ctx.lock != NULL) {
        if (prv_lock(pdMS_TO_TICKS(CLI_MUTEX_TIMEOUT_MS))) {
            s_cli_ctx.initialized = false;
            prv_unlock();
        }
    }
    memset(&s_cli_ctx, 0, sizeof(s_cli_ctx));
    return APP_STATUS_OK;
}

app_status_t cli_service_execute_line(const char *cmd_line,
                                      char *out_response,
                                      size_t response_capacity,
                                      bool *out_cfg_updated)
{
    APP_RETURN_IF_NULL(cmd_line, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(out_response, TAG, APP_STATUS_ERR_NULL_PTR);

    if (response_capacity == 0U) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "response_capacity must be > 0");
    }
    out_response[0] = '\0';

    if (out_cfg_updated != NULL) {
        *out_cfg_updated = false;
    }

    if (!s_cli_ctx.initialized) {
        prv_write_resp(out_response, response_capacity, "ERR: CLI not initialized");
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "CLI service not initialized");
    }

    const size_t len = strnlen(cmd_line, CLI_SERVICE_MAX_LINE_LEN + 1U);
    if (len == 0U) {
        prv_write_resp(out_response, response_capacity, "ERR: empty command");
        return APP_STATUS_ERR_INVALID_ARG;
    }
    if (len > CLI_SERVICE_MAX_LINE_LEN) {
        prv_write_resp(out_response, response_capacity, "ERR: command too long");
        return APP_STATUS_ERR_INVALID_ARG;
    }

    if (!prv_lock(pdMS_TO_TICKS(CLI_MUTEX_TIMEOUT_MS))) {
        prv_write_resp(out_response, response_capacity, "ERR: CLI busy");
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout locking CLI execution");
    }

    char work[CLI_SERVICE_MAX_LINE_LEN + 1U];
    memcpy(work, cmd_line, len + 1U);

    char *argv[CLI_SERVICE_MAX_TOKENS];
    memset(argv, 0, sizeof(argv));
    const size_t argc = prv_tokenize(work, argv, CLI_SERVICE_MAX_TOKENS);

    app_status_t status = APP_STATUS_ERR_INVALID_ARG;

    if (argc == 0U) {
        prv_write_resp(out_response, response_capacity, "ERR: blank command");
        status = APP_STATUS_ERR_INVALID_ARG;
    } else if (strcmp(argv[0], "help") == 0) {
        prv_write_resp(out_response, response_capacity,
                       "CMDS: status stats set_warn set_bad set_cal set_audio set_gain set_privacy save reset_cfg");
        status = APP_STATUS_OK;
    } else if (strcmp(argv[0], "status") == 0) {
        app_config_t cfg;
        app_measurement_snapshot_t snap;
        memset(&cfg, 0, sizeof(cfg));
        memset(&snap, 0, sizeof(snap));

        const app_status_t c_st = config_manager_get(&cfg);
        const app_status_t d_st = dsp_audio_engine_get_latest_snapshot(&snap);

        if ((c_st == APP_STATUS_OK) && (d_st == APP_STATUS_OK)) {
            if (cfg.privacy_redact_logs) {
                (void)snprintf(out_response, response_capacity,
                               "STATUS: COND=%s DB=%.1f BAR=%.0f%% PRIVACY=REDACTED",
                               app_condition_to_str(snap.condition),
                               snap.filtered_db,
                               snap.bar_fill_ratio * 100.0f);
            } else {
                (void)snprintf(out_response, response_capacity,
                               "STATUS: COND=%s DB=%.1f(PK %.1f) W=%.1f B=%.1f GAIN=%u%%",
                               app_condition_to_str(snap.condition),
                               snap.filtered_db,
                               snap.peak_db,
                               cfg.db_warn_threshold,
                               cfg.db_bad_threshold,
                               (unsigned int)cfg.headphone_gain_pct);
            }
            status = APP_STATUS_OK;
        } else {
            prv_write_resp(out_response, response_capacity, "ERR: status unavailable");
            status = APP_STATUS_ERR_IO;
        }
    } else if (strcmp(argv[0], "stats") == 0) {
        sensor_acq_stats_t acq_stats;
        memset(&acq_stats, 0, sizeof(acq_stats));
        if (sensor_acq_get_stats(&acq_stats) == APP_STATUS_OK) {
            (void)snprintf(out_response, response_capacity,
                           "STATS: BUF=%zu/%zu PUSH=%lu POP=%lu OVR=%lu SPI_ERR=%lu",
                           acq_stats.buffered_samples,
                           acq_stats.capacity_samples,
                           (unsigned long)acq_stats.total_pushed,
                           (unsigned long)acq_stats.total_popped,
                           (unsigned long)acq_stats.overrun_count,
                           (unsigned long)acq_stats.spi_error_count);
            status = APP_STATUS_OK;
        } else {
            prv_write_resp(out_response, response_capacity, "ERR: stats unavailable");
            status = APP_STATUS_ERR_IO;
        }
    } else if (strcmp(argv[0], "set_warn") == 0) {
        float val = 0.0f;
        app_config_t cfg;
        if ((argc != 2U) || !prv_parse_float_strict(argv[1], &val) ||
            (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_warn <dB>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else {
            cfg.db_warn_threshold = val;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: warn threshold updated" : "ERR: invalid warn dB");
        }
    } else if (strcmp(argv[0], "set_bad") == 0) {
        float val = 0.0f;
        app_config_t cfg;
        if ((argc != 2U) || !prv_parse_float_strict(argv[1], &val) ||
            (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_bad <dB>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else {
            cfg.db_bad_threshold = val;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: bad threshold updated" : "ERR: invalid bad dB");
        }
    } else if (strcmp(argv[0], "set_cal") == 0) {
        float val = 0.0f;
        app_config_t cfg;
        if ((argc != 2U) || !prv_parse_float_strict(argv[1], &val) ||
            (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_cal <dB>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else {
            cfg.db_calibration_offset = val;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: calibration offset updated" : "ERR: invalid cal dB");
        }
    } else if (strcmp(argv[0], "set_audio") == 0) {
        app_config_t cfg;
        if ((argc != 2U) || (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_audio <mute|hetero|envelope>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else if (strcmp(argv[1], "mute") == 0) {
            cfg.audio_mode = APP_AUDIO_MODE_MUTED;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: audio muted" : "ERR: audio update failed");
        } else if (strcmp(argv[1], "hetero") == 0) {
            cfg.audio_mode = APP_AUDIO_MODE_HETERODYNE;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: audio heterodyne" : "ERR: audio update failed");
        } else if (strcmp(argv[1], "envelope") == 0) {
            cfg.audio_mode = APP_AUDIO_MODE_ENVELOPE;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: audio envelope" : "ERR: audio update failed");
        } else {
            prv_write_resp(out_response, response_capacity, "ERR: unknown audio mode");
            status = APP_STATUS_ERR_INVALID_ARG;
        }
    } else if (strcmp(argv[0], "set_gain") == 0) {
        uint32_t gain = 0U;
        app_config_t cfg;
        if ((argc != 2U) ||
            !prv_parse_uint32_range(argv[1], APP_AUDIO_GAIN_MIN_PCT, APP_AUDIO_GAIN_MAX_PCT, &gain) ||
            (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_gain <0..100>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else {
            cfg.headphone_gain_pct = (uint8_t)gain;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: headphone gain updated" : "ERR: gain update failed");
        }
    } else if (strcmp(argv[0], "set_privacy") == 0) {
        app_config_t cfg;
        if ((argc != 2U) || (config_manager_get(&cfg) != APP_STATUS_OK)) {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_privacy <on|off>");
            status = APP_STATUS_ERR_INVALID_ARG;
        } else if (strcmp(argv[1], "on") == 0) {
            cfg.privacy_redact_logs = true;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: privacy redaction ON" : "ERR: privacy update failed");
        } else if (strcmp(argv[1], "off") == 0) {
            cfg.privacy_redact_logs = false;
            status = prv_apply_cfg_update(&cfg, out_cfg_updated);
            prv_write_resp(out_response, response_capacity,
                           (status == APP_STATUS_OK) ? "OK: privacy redaction OFF" : "ERR: privacy update failed");
        } else {
            prv_write_resp(out_response, response_capacity, "ERR: usage set_privacy <on|off>");
            status = APP_STATUS_ERR_INVALID_ARG;
        }
    } else if (strcmp(argv[0], "save") == 0) {
        status = config_manager_save();
        prv_write_resp(out_response, response_capacity,
                       (status == APP_STATUS_OK) ? "OK: saved to NVS" : "ERR: NVS save failed");
    } else if (strcmp(argv[0], "reset_cfg") == 0) {
        app_config_t defaults;
        memset(&defaults, 0, sizeof(defaults));
        status = config_manager_factory_reset(&defaults);
        if (status == APP_STATUS_OK) {
            status = dsp_audio_engine_set_config(&defaults);
        }
        if (status == APP_STATUS_OK) {
            if (out_cfg_updated != NULL) {
                *out_cfg_updated = true;
            }
            prv_write_resp(out_response, response_capacity, "OK: factory reset complete");
        } else {
            prv_write_resp(out_response, response_capacity, "ERR: factory reset failed");
        }
    } else {
        prv_write_resp(out_response, response_capacity, "ERR: unknown command");
        status = APP_STATUS_ERR_INVALID_ARG;
    }

    prv_unlock();
    return status;
}