/**
 * @file display_ui.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Implementation of dB readout, Good/Warn/Bad bar, configuration menu,
 *        and diagnostics display controller using static FreeRTOS mutexes.
 */

#include "display_ui.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

/** @brief Default minimum time between display refreshes (50 ms -> ~20 FPS). */
#define DEFAULT_UI_REFRESH_MS           (50U)

/** @brief Bounded timeout in milliseconds for acquiring the UI mutex. */
#define UI_MUTEX_TIMEOUT_MS             (200U)

static const char *TAG = "display_ui";

/**
 * @brief Private UI state encapsulated with static linkage.
 */
typedef struct {
    app_config_t working_cfg;
    app_measurement_snapshot_t last_snap;
    display_ui_diag_info_t last_diag;
    app_ui_view_t active_view;
    display_ui_cfg_item_t selected_item;
    bool editing_field;
    display_ui_render_cb_t render_cb;
    void *render_user_ctx;
    uint32_t min_refresh_interval_ms;
    int64_t last_render_us;
    StaticSemaphore_t lock_buf;
    SemaphoreHandle_t lock;
    bool initialized;
} display_ui_ctx_t;

static display_ui_ctx_t s_ui_ctx;

/**
 * @brief Acquires the UI mutex safely within @p wait_ticks.
 */
static bool prv_lock(TickType_t wait_ticks)
{
    if (s_ui_ctx.lock == NULL) {
        return false;
    }
    return (xSemaphoreTake(s_ui_ctx.lock, wait_ticks) == pdTRUE);
}

/**
 * @brief Releases the UI mutex.
 */
static void prv_unlock(void)
{
    if (s_ui_ctx.lock != NULL) {
        (void)xSemaphoreGive(s_ui_ctx.lock);
    }
}

/**
 * @brief Returns a human-readable label for an audio mode.
 */
static const char *prv_audio_mode_label(app_audio_mode_t mode)
{
    switch (mode) {
        case APP_AUDIO_MODE_MUTED:
            return "MUTE";
        case APP_AUDIO_MODE_HETERODYNE:
            return "HETERO";
        case APP_AUDIO_MODE_ENVELOPE:
            return "ENVELOPE";
        default:
            return "MUTE";
    }
}

/**
 * @brief Returns a human-readable label for a configurable menu item.
 */
static const char *prv_cfg_item_label(display_ui_cfg_item_t item)
{
    switch (item) {
        case DISPLAY_UI_CFG_ITEM_WARN_DB:
            return "WARN TH";
        case DISPLAY_UI_CFG_ITEM_BAD_DB:
            return "BAD TH";
        case DISPLAY_UI_CFG_ITEM_CAL_OFFSET_DB:
            return "CAL OFFSET";
        case DISPLAY_UI_CFG_ITEM_AUDIO_MODE:
            return "AUDIO MODE";
        case DISPLAY_UI_CFG_ITEM_AUDIO_GAIN_PCT:
            return "HP GAIN";
        case DISPLAY_UI_CFG_ITEM_BRIGHTNESS_PCT:
            return "BACKLIGHT";
        default:
            return "UNKNOWN";
    }
}

/**
 * @brief Adjusts the currently selected configuration field by one step.
 */
static void prv_adjust_selected_item(int direction)
{
    const float step = (direction >= 0) ? 1.0f : -1.0f;

    switch (s_ui_ctx.selected_item) {
        case DISPLAY_UI_CFG_ITEM_WARN_DB: {
            float next = s_ui_ctx.working_cfg.db_warn_threshold + step;
            const float max_allowed = s_ui_ctx.working_cfg.db_bad_threshold -
                                      s_ui_ctx.working_cfg.db_hysteresis - 1.0f;
            if (next < APP_DB_WARN_MIN) {
                next = APP_DB_WARN_MIN;
            }
            if (next > max_allowed) {
                next = max_allowed;
            }
            if (app_is_finite_f(next)) {
                s_ui_ctx.working_cfg.db_warn_threshold = next;
            }
            break;
        }

        case DISPLAY_UI_CFG_ITEM_BAD_DB: {
            float next = s_ui_ctx.working_cfg.db_bad_threshold + step;
            const float min_allowed = s_ui_ctx.working_cfg.db_warn_threshold +
                                      s_ui_ctx.working_cfg.db_hysteresis + 1.0f;
            if (next < min_allowed) {
                next = min_allowed;
            }
            if (next > APP_DB_CRIT_MAX) {
                next = APP_DB_CRIT_MAX;
            }
            if (app_is_finite_f(next)) {
                s_ui_ctx.working_cfg.db_bad_threshold = next;
            }
            break;
        }

        case DISPLAY_UI_CFG_ITEM_CAL_OFFSET_DB: {
            float next = s_ui_ctx.working_cfg.db_calibration_offset + step;
            if (next < -60.0f) {
                next = -60.0f;
            }
            if (next > 60.0f) {
                next = 60.0f;
            }
            if (app_is_finite_f(next)) {
                s_ui_ctx.working_cfg.db_calibration_offset = next;
            }
            break;
        }

        case DISPLAY_UI_CFG_ITEM_AUDIO_MODE: {
            int mode_int = (int)s_ui_ctx.working_cfg.audio_mode;
            const int mode_count = 3;
            mode_int = (mode_int + ((direction >= 0) ? 1 : (mode_count - 1))) % mode_count;
            s_ui_ctx.working_cfg.audio_mode = (app_audio_mode_t)mode_int;
            break;
        }

        case DISPLAY_UI_CFG_ITEM_AUDIO_GAIN_PCT: {
            int32_t g = (int32_t)s_ui_ctx.working_cfg.headphone_gain_pct + (direction >= 0 ? 5 : -5);
            if (g < (int32_t)APP_AUDIO_GAIN_MIN_PCT) {
                g = (int32_t)APP_AUDIO_GAIN_MIN_PCT;
            }
            if (g > (int32_t)APP_AUDIO_GAIN_MAX_PCT) {
                g = (int32_t)APP_AUDIO_GAIN_MAX_PCT;
            }
            s_ui_ctx.working_cfg.headphone_gain_pct = (uint8_t)g;
            break;
        }

        case DISPLAY_UI_CFG_ITEM_BRIGHTNESS_PCT: {
            int32_t b = (int32_t)s_ui_ctx.working_cfg.display_brightness_pct + (direction >= 0 ? 10 : -10);
            if (b < (int32_t)APP_DISPLAY_BRIGHTNESS_MIN_PCT) {
                b = (int32_t)APP_DISPLAY_BRIGHTNESS_MIN_PCT;
            }
            if (b > (int32_t)APP_DISPLAY_BRIGHTNESS_MAX_PCT) {
                b = (int32_t)APP_DISPLAY_BRIGHTNESS_MAX_PCT;
            }
            s_ui_ctx.working_cfg.display_brightness_pct = (uint8_t)b;
            break;
        }

        default:
            break;
    }
}

/**
 * @brief Builds a text bar representation such as "[||||||||............]".
 */
static void prv_format_bar_string(size_t filled, char *out_str, size_t out_len)
{
    if ((out_str == NULL) || (out_len < (DISPLAY_UI_BAR_SEGMENTS + 3U))) {
        return;
    }

    size_t pos = 0U;
    out_str[pos++] = '[';
    for (size_t i = 0U; i < DISPLAY_UI_BAR_SEGMENTS; ++i) {
        out_str[pos++] = (i < filled) ? '|' : '.';
    }
    out_str[pos++] = ']';
    out_str[pos] = '\0';
}

/**
 * @brief Formats the active screen into @c display_ui_frame_t.
 */
static void prv_build_frame_locked(display_ui_frame_t *frame)
{
    memset(frame, 0, sizeof(*frame));

    const float db_val = app_is_finite_f(s_ui_ctx.last_snap.filtered_db)
                             ? s_ui_ctx.last_snap.filtered_db
                             : -120.0f;
    float ratio = app_is_finite_f(s_ui_ctx.last_snap.bar_fill_ratio)
                      ? s_ui_ctx.last_snap.bar_fill_ratio
                      : 0.0f;
    if (ratio < 0.0f) {
        ratio = 0.0f;
    } else if (ratio > 1.0f) {
        ratio = 1.0f;
    }

    const size_t filled = (size_t)lrintf(ratio * (float)DISPLAY_UI_BAR_SEGMENTS);
    const app_condition_t cond = s_ui_ctx.last_snap.condition;
    const char *badge = app_condition_to_str(cond);
    const char *good_bad_summary = (cond == APP_CONDITION_BAD) ? "BAD (ALERT)" :
                                   (cond == APP_CONDITION_WARN) ? "WARN (HIGH)" :
                                                                  "GOOD (OK)";

    frame->active_view = s_ui_ctx.active_view;
    frame->condition = cond;
    frame->status_badge = badge;
    frame->display_db = db_val;
    frame->bar_fill_ratio = ratio;
    frame->filled_segments = filled;
    frame->editing_field = s_ui_ctx.editing_field;
    frame->selected_item = s_ui_ctx.selected_item;

    char bar_str[DISPLAY_UI_BAR_SEGMENTS + 4U];
    prv_format_bar_string(filled, bar_str, sizeof(bar_str));

    size_t idx = 0U;
    if (s_ui_ctx.active_view == APP_UI_VIEW_METER) {
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "US METER | %s", good_bad_summary);
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "LEVEL: %.1f dB (PK %.1f)",
                       db_val,
                       app_is_finite_f(s_ui_ctx.last_snap.peak_db) ? s_ui_ctx.last_snap.peak_db : db_val);
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "%s", bar_str);
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "W:%.0f B:%.0f | AUDIO:%s %u%%",
                       s_ui_ctx.working_cfg.db_warn_threshold,
                       s_ui_ctx.working_cfg.db_bad_threshold,
                       prv_audio_mode_label(s_ui_ctx.working_cfg.audio_mode),
                       (unsigned int)s_ui_ctx.working_cfg.headphone_gain_pct);
    } else if (s_ui_ctx.active_view == APP_UI_VIEW_CONFIG) {
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "CONFIG MENU (%s)", s_ui_ctx.editing_field ? "EDIT" : "SELECT");
        for (int i = 0; i < (int)DISPLAY_UI_CFG_ITEM_COUNT && idx < DISPLAY_UI_MAX_LINES; ++i) {
            const display_ui_cfg_item_t item = (display_ui_cfg_item_t)i;
            const char marker = (item == s_ui_ctx.selected_item)
                                    ? (s_ui_ctx.editing_field ? '*' : '>')
                                    : ' ';
            switch (item) {
                case DISPLAY_UI_CFG_ITEM_WARN_DB:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %.1f dB", marker, prv_cfg_item_label(item),
                                   s_ui_ctx.working_cfg.db_warn_threshold);
                    break;
                case DISPLAY_UI_CFG_ITEM_BAD_DB:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %.1f dB", marker, prv_cfg_item_label(item),
                                   s_ui_ctx.working_cfg.db_bad_threshold);
                    break;
                case DISPLAY_UI_CFG_ITEM_CAL_OFFSET_DB:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %.1f dB", marker, prv_cfg_item_label(item),
                                   s_ui_ctx.working_cfg.db_calibration_offset);
                    break;
                case DISPLAY_UI_CFG_ITEM_AUDIO_MODE:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %s", marker, prv_cfg_item_label(item),
                                   prv_audio_mode_label(s_ui_ctx.working_cfg.audio_mode));
                    break;
                case DISPLAY_UI_CFG_ITEM_AUDIO_GAIN_PCT:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %u%%", marker, prv_cfg_item_label(item),
                                   (unsigned int)s_ui_ctx.working_cfg.headphone_gain_pct);
                    break;
                case DISPLAY_UI_CFG_ITEM_BRIGHTNESS_PCT:
                    (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                                   "%c %s: %u%%", marker, prv_cfg_item_label(item),
                                   (unsigned int)s_ui_ctx.working_cfg.display_brightness_pct);
                    break;
                default:
                    break;
            }
        }
    } else {
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "DIAGNOSTICS | NVS:%s",
                       s_ui_ctx.last_diag.nvs_ready ? "OK" : "ERR");
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "BUF:%lu OVR:%lu SPI_ERR:%lu",
                       (unsigned long)s_ui_ctx.last_diag.ring_buffered_samples,
                       (unsigned long)s_ui_ctx.last_diag.ring_overrun_count,
                       (unsigned long)s_ui_ctx.last_diag.spi_error_count);
        (void)snprintf(frame->lines[idx++], DISPLAY_UI_LINE_MAX_CHARS,
                       "BATT:%lu mV | HP:%s",
                       (unsigned long)s_ui_ctx.last_diag.battery_mv,
                       s_ui_ctx.last_diag.audio_active ? "ACTIVE" : "MUTED");
    }

    frame->line_count = idx;
}

app_status_t display_ui_init(const app_config_t *initial_cfg,
                             const display_ui_config_t *ui_cfg)
{
    APP_RETURN_IF_NULL(initial_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!app_is_finite_f(initial_cfg->db_warn_threshold) ||
        !app_is_finite_f(initial_cfg->db_bad_threshold) ||
        !app_is_finite_f(initial_cfg->db_calibration_offset)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Non-finite threshold/calibration in initial UI config");
    }

    memset(&s_ui_ctx, 0, sizeof(s_ui_ctx));

    s_ui_ctx.lock = xSemaphoreCreateMutexStatic(&s_ui_ctx.lock_buf);
    APP_RETURN_IF_NULL(s_ui_ctx.lock, TAG, APP_STATUS_ERR_NO_MEMORY);

    if (!prv_lock(pdMS_TO_TICKS(500U))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout locking UI context on init");
    }

    s_ui_ctx.working_cfg = *initial_cfg;
    s_ui_ctx.active_view = APP_UI_VIEW_METER;
    s_ui_ctx.selected_item = DISPLAY_UI_CFG_ITEM_WARN_DB;
    s_ui_ctx.editing_field = false;
    s_ui_ctx.last_snap.condition = APP_CONDITION_GOOD;
    s_ui_ctx.last_snap.filtered_db = -120.0f;
    s_ui_ctx.min_refresh_interval_ms = DEFAULT_UI_REFRESH_MS;

    if (ui_cfg != NULL) {
        s_ui_ctx.render_cb = ui_cfg->render_cb;
        s_ui_ctx.render_user_ctx = ui_cfg->render_user_ctx;
        if (ui_cfg->min_refresh_interval_ms > 0U) {
            s_ui_ctx.min_refresh_interval_ms = ui_cfg->min_refresh_interval_ms;
        }
    }

    s_ui_ctx.initialized = true;
    prv_unlock();

    ESP_LOGI(TAG, "Display UI initialized (static mutex)");
    return APP_STATUS_OK;
}

app_status_t display_ui_deinit(void)
{
    if (s_ui_ctx.lock != NULL) {
        if (prv_lock(pdMS_TO_TICKS(500U))) {
            s_ui_ctx.initialized = false;
            prv_unlock();
        }
    }
    memset(&s_ui_ctx, 0, sizeof(s_ui_ctx));
    return APP_STATUS_OK;
}

app_status_t display_ui_sync_config(const app_config_t *cfg)
{
    APP_RETURN_IF_NULL(cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout syncing UI configuration");
    }

    if (!s_ui_ctx.editing_field) {
        s_ui_ctx.working_cfg = *cfg;
    }

    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_get_working_config(app_config_t *out_cfg)
{
    APP_RETURN_IF_NULL(out_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout reading UI configuration");
    }

    *out_cfg = s_ui_ctx.working_cfg;
    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_update_measurement(const app_measurement_snapshot_t *snapshot)
{
    APP_RETURN_IF_NULL(snapshot, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout updating UI measurement");
    }

    s_ui_ctx.last_snap = *snapshot;
    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_update_diagnostics(const display_ui_diag_info_t *diag)
{
    APP_RETURN_IF_NULL(diag, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout updating UI diagnostics");
    }

    s_ui_ctx.last_diag = *diag;
    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_handle_input(app_input_event_t event, bool *out_cfg_changed)
{
    if (out_cfg_changed != NULL) {
        *out_cfg_changed = false;
    }

    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (event == APP_INPUT_NONE) {
        return APP_STATUS_OK;
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout handling UI input event");
    }

    if (event == APP_INPUT_AUX_PRESS) {
        /* Cycle views: METER -> CONFIG -> DIAGNOSTICS -> METER */
        s_ui_ctx.editing_field = false;
        if (s_ui_ctx.active_view == APP_UI_VIEW_METER) {
            s_ui_ctx.active_view = APP_UI_VIEW_CONFIG;
        } else if (s_ui_ctx.active_view == APP_UI_VIEW_CONFIG) {
            s_ui_ctx.active_view = APP_UI_VIEW_DIAGNOSTICS;
        } else {
            s_ui_ctx.active_view = APP_UI_VIEW_METER;
        }
    } else if (s_ui_ctx.active_view == APP_UI_VIEW_CONFIG) {
        if (event == APP_INPUT_ENC_PRESS) {
            s_ui_ctx.editing_field = !s_ui_ctx.editing_field;
            if (!s_ui_ctx.editing_field && (out_cfg_changed != NULL)) {
                *out_cfg_changed = true;
            }
        } else if ((event == APP_INPUT_ENC_CW) || (event == APP_INPUT_ENC_CCW)) {
            const int dir = (event == APP_INPUT_ENC_CW) ? 1 : -1;
            if (s_ui_ctx.editing_field) {
                prv_adjust_selected_item(dir);
                if (out_cfg_changed != NULL) {
                    *out_cfg_changed = true;
                }
            } else {
                int sel = (int)s_ui_ctx.selected_item;
                const int total = (int)DISPLAY_UI_CFG_ITEM_COUNT;
                sel = (sel + ((dir > 0) ? 1 : (total - 1))) % total;
                s_ui_ctx.selected_item = (display_ui_cfg_item_t)sel;
            }
        }
    }

    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_set_view(app_ui_view_t view)
{
    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if ((view != APP_UI_VIEW_METER) &&
        (view != APP_UI_VIEW_CONFIG) &&
        (view != APP_UI_VIEW_DIAGNOSTICS)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid UI view %d", (int)view);
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout setting UI view");
    }

    s_ui_ctx.active_view = view;
    s_ui_ctx.editing_field = false;
    prv_unlock();
    return APP_STATUS_OK;
}

app_status_t display_ui_render(bool force_render, display_ui_frame_t *out_frame)
{
    if (!s_ui_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Display UI not initialized");
    }

    if (!prv_lock(pdMS_TO_TICKS(UI_MUTEX_TIMEOUT_MS))) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY,
                           "Timeout locking UI context for render");
    }

    const int64_t now_us = esp_timer_get_time();
    const int64_t min_interval_us = (int64_t)s_ui_ctx.min_refresh_interval_ms * 1000LL;

    if (!force_render && (s_ui_ctx.last_render_us > 0) &&
        ((now_us - s_ui_ctx.last_render_us) < min_interval_us)) {
        if (out_frame != NULL) {
            prv_build_frame_locked(out_frame);
        }
        prv_unlock();
        return APP_STATUS_OK;
    }

    display_ui_frame_t frame;
    prv_build_frame_locked(&frame);
    s_ui_ctx.last_render_us = now_us;

    display_ui_render_cb_t cb = s_ui_ctx.render_cb;
    void *user_ctx = s_ui_ctx.render_user_ctx;
    prv_unlock();

    if (cb != NULL) {
        cb(&frame, user_ctx);
    }

    if (out_frame != NULL) {
        *out_frame = frame;
    }

    return APP_STATUS_OK;
}