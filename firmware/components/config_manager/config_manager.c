/**
 * @file config_manager.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Thread-safe runtime configuration and NVS persistence manager with
 *        CRC-32 integrity checks, bounds validation, privacy-aware logging,
 *        and static FreeRTOS mutex synchronization.
 */

#include "config_manager.h"

#include <string.h>
#include "esp_log.h"
#include "esp_rom_crc.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "nvs.h"
#include "nvs_flash.h"

/** @brief Maximum wait time in milliseconds to acquire the configuration mutex. */
#define CFG_MUTEX_TIMEOUT_MS            (50U)

static const char *TAG = "config_manager";

/**
 * @brief Private module state encapsulated with static linkage.
 */
typedef struct {
    app_config_t active_cfg;
    bool initialized;
    bool nvs_ready;
    StaticSemaphore_t mutex_buf;
    SemaphoreHandle_t mutex;
} config_manager_ctx_t;

static config_manager_ctx_t s_cfg_ctx;

/**
 * @brief Populates deterministic factory-default runtime settings.
 */
static void prv_fill_factory_defaults(app_config_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->db_calibration_offset = 0.0f;
    cfg->db_warn_threshold = -24.0f;
    cfg->db_bad_threshold = -10.0f;
    cfg->db_hysteresis = 2.0f;
    cfg->db_bar_min_scale = -60.0f;
    cfg->db_bar_max_scale = 0.0f;
    cfg->heterodyne_lo_hz = 40000U;
    cfg->moving_avg_window = 4U;
    cfg->audio_mode = APP_AUDIO_MODE_HETERODYNE;
    cfg->headphone_gain_pct = 50U;
    cfg->display_brightness_pct = 80U;
    cfg->privacy_redact_logs = false;
    cfg->auto_save_config = true;
}

/**
 * @brief Validates all numerical bounds and threshold relationships in @p cfg.
 */
static bool prv_is_valid_config(const app_config_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }

    if (!app_is_finite_f(cfg->db_calibration_offset) ||
        !app_is_finite_f(cfg->db_warn_threshold) ||
        !app_is_finite_f(cfg->db_bad_threshold) ||
        !app_is_finite_f(cfg->db_hysteresis) ||
        !app_is_finite_f(cfg->db_bar_min_scale) ||
        !app_is_finite_f(cfg->db_bar_max_scale)) {
        return false;
    }

    if ((cfg->db_calibration_offset < -60.0f) || (cfg->db_calibration_offset > 60.0f)) {
        return false;
    }
    if ((cfg->db_warn_threshold < APP_DB_WARN_MIN) || (cfg->db_warn_threshold > APP_DB_WARN_MAX)) {
        return false;
    }
    if ((cfg->db_bad_threshold < APP_DB_CRIT_MIN) || (cfg->db_bad_threshold > APP_DB_CRIT_MAX)) {
        return false;
    }
    if ((cfg->db_hysteresis < APP_DB_HYSTERESIS_MIN) || (cfg->db_hysteresis > APP_DB_HYSTERESIS_MAX)) {
        return false;
    }
    if (cfg->db_warn_threshold >= (cfg->db_bad_threshold - cfg->db_hysteresis)) {
        return false;
    }
    if (cfg->db_bar_min_scale >= cfg->db_bar_max_scale) {
        return false;
    }
    if ((cfg->heterodyne_lo_hz < APP_HETERO_FREQ_MIN_HZ) ||
        (cfg->heterodyne_lo_hz > APP_HETERO_FREQ_MAX_HZ)) {
        return false;
    }
    if ((cfg->moving_avg_window == 0U) || (cfg->moving_avg_window > APP_MOVING_AVG_MAX_WINDOW)) {
        return false;
    }
    if (cfg->headphone_gain_pct > APP_AUDIO_GAIN_MAX_PCT) {
        return false;
    }
    if ((cfg->display_brightness_pct < APP_DISPLAY_BRIGHTNESS_MIN_PCT) ||
        (cfg->display_brightness_pct > APP_DISPLAY_BRIGHTNESS_MAX_PCT)) {
        return false;
    }
    if (((int)cfg->audio_mode < (int)APP_AUDIO_MODE_MUTED) ||
        ((int)cfg->audio_mode > (int)APP_AUDIO_MODE_ENVELOPE)) {
        return false;
    }

    return true;
}

/**
 * @brief Serializes @p cfg into a packed storage record and computes its CRC-32.
 */
static void prv_pack_record(const app_config_t *cfg, app_packed_config_record_t *out_rec)
{
    memset(out_rec, 0, sizeof(*out_rec));
    out_rec->magic = APP_CFG_MAGIC_VALUE;
    out_rec->schema_version = (uint16_t)APP_CFG_SCHEMA_VERSION;
    out_rec->audio_mode = (uint8_t)cfg->audio_mode;
    out_rec->moving_avg_window = cfg->moving_avg_window;
    out_rec->headphone_gain_pct = cfg->headphone_gain_pct;
    out_rec->display_brightness_pct = cfg->display_brightness_pct;
    out_rec->privacy_redact_logs = cfg->privacy_redact_logs ? 1U : 0U;
    out_rec->auto_save_config = cfg->auto_save_config ? 1U : 0U;
    out_rec->heterodyne_lo_hz = cfg->heterodyne_lo_hz;
    out_rec->db_calibration_offset = cfg->db_calibration_offset;
    out_rec->db_warn_threshold = cfg->db_warn_threshold;
    out_rec->db_bad_threshold = cfg->db_bad_threshold;
    out_rec->db_hysteresis = cfg->db_hysteresis;
    out_rec->db_bar_min_scale = cfg->db_bar_min_scale;
    out_rec->db_bar_max_scale = cfg->db_bar_max_scale;

    const size_t crc_len = offsetof(app_packed_config_record_t, crc32);
    out_rec->crc32 = config_manager_crc32((const uint8_t *)out_rec, crc_len);
}

/**
 * @brief Unpacks and validates @p rec into runtime @p out_cfg.
 */
static app_status_t prv_unpack_record(const app_packed_config_record_t *rec, app_config_t *out_cfg)
{
    if ((rec->magic != APP_CFG_MAGIC_VALUE) ||
        (rec->schema_version != (uint16_t)APP_CFG_SCHEMA_VERSION)) {
        return APP_STATUS_ERR_CORRUPT;
    }

    const size_t crc_len = offsetof(app_packed_config_record_t, crc32);
    const uint32_t expected_crc = config_manager_crc32((const uint8_t *)rec, crc_len);
    if (rec->crc32 != expected_crc) {
        return APP_STATUS_ERR_CORRUPT;
    }

    app_config_t candidate;
    memset(&candidate, 0, sizeof(candidate));
    candidate.db_calibration_offset = rec->db_calibration_offset;
    candidate.db_warn_threshold = rec->db_warn_threshold;
    candidate.db_bad_threshold = rec->db_bad_threshold;
    candidate.db_hysteresis = rec->db_hysteresis;
    candidate.db_bar_min_scale = rec->db_bar_min_scale;
    candidate.db_bar_max_scale = rec->db_bar_max_scale;
    candidate.heterodyne_lo_hz = rec->heterodyne_lo_hz;
    candidate.moving_avg_window = rec->moving_avg_window;
    candidate.audio_mode = (app_audio_mode_t)rec->audio_mode;
    candidate.headphone_gain_pct = rec->headphone_gain_pct;
    candidate.display_brightness_pct = rec->display_brightness_pct;
    candidate.privacy_redact_logs = (rec->privacy_redact_logs != 0U);
    candidate.auto_save_config = (rec->auto_save_config != 0U);

    if (!prv_is_valid_config(&candidate)) {
        return APP_STATUS_ERR_INVALID_ARG;
    }

    *out_cfg = candidate;
    return APP_STATUS_OK;
}

/**
 * @brief Writes @p cfg to NVS Flash under @c CONFIG_MANAGER_NVS_NAMESPACE.
 */
static app_status_t prv_write_nvs_locked(const app_config_t *cfg)
{
    if (!s_cfg_ctx.nvs_ready) {
        return APP_STATUS_ERR_IO;
    }

    nvs_handle_t handle = 0U;
    esp_err_t err = nvs_open(CONFIG_MANAGER_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "nvs_open(RW) failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_IO;
    }

    app_packed_config_record_t rec;
    prv_pack_record(cfg, &rec);

    err = nvs_set_blob(handle, CONFIG_MANAGER_NVS_KEY, &rec, sizeof(rec));
    if (err == ESP_OK) {
        err = nvs_commit(handle);
    }
    nvs_close(handle);

    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS blob commit failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_IO;
    }

    return APP_STATUS_OK;
}

/**
 * @brief Reads and validates persisted configuration from NVS Flash.
 */
static app_status_t prv_read_nvs_locked(app_config_t *out_cfg)
{
    nvs_handle_t handle = 0U;
    esp_err_t err = nvs_open(CONFIG_MANAGER_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err != ESP_OK) {
        return APP_STATUS_ERR_IO;
    }

    app_packed_config_record_t rec;
    size_t blob_size = sizeof(rec);
    err = nvs_get_blob(handle, CONFIG_MANAGER_NVS_KEY, &rec, &blob_size);
    nvs_close(handle);

    if ((err != ESP_OK) || (blob_size != sizeof(rec))) {
        return APP_STATUS_ERR_IO;
    }

    return prv_unpack_record(&rec, out_cfg);
}

uint32_t config_manager_crc32(const uint8_t *data, size_t len)
{
    if (len == 0U) {
        return 0U;
    }
    if (data == NULL) {
        return 0U;
    }
    return esp_rom_crc32_le(0U, data, (uint32_t)len);
}

app_status_t config_manager_get_defaults(app_config_t *out_defaults)
{
    APP_RETURN_IF_NULL(out_defaults, TAG, APP_STATUS_ERR_NULL_PTR);
    prv_fill_factory_defaults(out_defaults);
    return APP_STATUS_OK;
}

app_status_t config_manager_init(app_config_t *out_cfg)
{
    if (s_cfg_ctx.initialized) {
        if (out_cfg != NULL) {
            return config_manager_get(out_cfg);
        }
        return APP_STATUS_OK;
    }

    memset(&s_cfg_ctx, 0, sizeof(s_cfg_ctx));

    s_cfg_ctx.mutex = xSemaphoreCreateMutexStatic(&s_cfg_ctx.mutex_buf);
    if (s_cfg_ctx.mutex == NULL) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NO_MEMORY, "Failed to create static config mutex");
    }

    esp_err_t err = nvs_flash_init();
    if ((err == ESP_ERR_NVS_NO_FREE_PAGES) || (err == ESP_ERR_NVS_NEW_VERSION_FOUND)) {
        ESP_LOGW(TAG, "Erasing NVS partition (%s)", esp_err_to_name(err));
        err = nvs_flash_erase();
        if (err == ESP_OK) {
            err = nvs_flash_init();
        }
    }

    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        prv_fill_factory_defaults(&s_cfg_ctx.active_cfg);
        s_cfg_ctx.nvs_ready = false;
        s_cfg_ctx.initialized = true;
        if (out_cfg != NULL) {
            *out_cfg = s_cfg_ctx.active_cfg;
        }
        return APP_STATUS_ERR_IO;
    }

    s_cfg_ctx.nvs_ready = true;

    app_config_t loaded;
    const app_status_t load_st = prv_read_nvs_locked(&loaded);
    if (load_st == APP_STATUS_OK) {
        s_cfg_ctx.active_cfg = loaded;
        if (s_cfg_ctx.active_cfg.privacy_redact_logs) {
            ESP_LOGI(TAG, "Configuration loaded from NVS [REDACTED]");
        } else {
            ESP_LOGI(TAG, "Configuration loaded from NVS (W=%.1f dB, B=%.1f dB)",
                     s_cfg_ctx.active_cfg.db_warn_threshold,
                     s_cfg_ctx.active_cfg.db_bad_threshold);
        }
    } else {
        ESP_LOGW(TAG, "No valid NVS record (%d); restoring factory defaults", (int)load_st);
        prv_fill_factory_defaults(&s_cfg_ctx.active_cfg);
        (void)prv_write_nvs_locked(&s_cfg_ctx.active_cfg);
    }

    s_cfg_ctx.initialized = true;
    if (out_cfg != NULL) {
        *out_cfg = s_cfg_ctx.active_cfg;
    }

    return APP_STATUS_OK;
}

app_status_t config_manager_deinit(void)
{
    if (!s_cfg_ctx.initialized) {
        return APP_STATUS_OK;
    }

    if (xSemaphoreTake(s_cfg_ctx.mutex, pdMS_TO_TICKS(CFG_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY, "Mutex timeout on deinit");
    }

    s_cfg_ctx.initialized = false;
    (void)xSemaphoreGive(s_cfg_ctx.mutex);
    memset(&s_cfg_ctx, 0, sizeof(s_cfg_ctx));
    return APP_STATUS_OK;
}

app_status_t config_manager_get(app_config_t *out_cfg)
{
    APP_RETURN_IF_NULL(out_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_cfg_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED, "config_manager not initialized");
    }

    if (xSemaphoreTake(s_cfg_ctx.mutex, pdMS_TO_TICKS(CFG_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY, "Mutex timeout on get");
    }

    *out_cfg = s_cfg_ctx.active_cfg;
    (void)xSemaphoreGive(s_cfg_ctx.mutex);
    return APP_STATUS_OK;
}

app_status_t config_manager_set(const app_config_t *new_cfg)
{
    APP_RETURN_IF_NULL(new_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_cfg_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED, "config_manager not initialized");
    }

    if (!prv_is_valid_config(new_cfg)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG, "Invalid configuration bounds");
    }

    if (xSemaphoreTake(s_cfg_ctx.mutex, pdMS_TO_TICKS(CFG_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY, "Mutex timeout on set");
    }

    s_cfg_ctx.active_cfg = *new_cfg;
    app_status_t st = APP_STATUS_OK;
    if (s_cfg_ctx.active_cfg.auto_save_config) {
        st = prv_write_nvs_locked(&s_cfg_ctx.active_cfg);
    }

    (void)xSemaphoreGive(s_cfg_ctx.mutex);
    return st;
}

app_status_t config_manager_save(void)
{
    if (!s_cfg_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED, "config_manager not initialized");
    }

    if (xSemaphoreTake(s_cfg_ctx.mutex, pdMS_TO_TICKS(CFG_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY, "Mutex timeout on save");
    }

    const app_status_t st = prv_write_nvs_locked(&s_cfg_ctx.active_cfg);
    (void)xSemaphoreGive(s_cfg_ctx.mutex);
    return st;
}

app_status_t config_manager_factory_reset(app_config_t *out_cfg)
{
    if (!s_cfg_ctx.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED, "config_manager not initialized");
    }

    if (xSemaphoreTake(s_cfg_ctx.mutex, pdMS_TO_TICKS(CFG_MUTEX_TIMEOUT_MS)) != pdTRUE) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_BUSY, "Mutex timeout on factory reset");
    }

    prv_fill_factory_defaults(&s_cfg_ctx.active_cfg);
    const app_status_t st = prv_write_nvs_locked(&s_cfg_ctx.active_cfg);
    if (out_cfg != NULL) {
        *out_cfg = s_cfg_ctx.active_cfg;
    }

    (void)xSemaphoreGive(s_cfg_ctx.mutex);
    return st;
}