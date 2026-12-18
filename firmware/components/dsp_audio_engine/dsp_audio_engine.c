/**
 * @file dsp_audio_engine.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Implementation of dB computation (exact uint64 RMS accumulation +
 *        32-bit hardware FPU math), moving average, hysteresis state machine,
 *        and audible headphone audio synthesis for ESP32-S3.
 */

#include "dsp_audio_engine.h"

#include <math.h>
#include <string.h>
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"

/** @brief Single-precision mathematical constant pi for hardware FPU. */
#define DSP_PI_F                    (3.14159265f)

/** @brief Two-pi constant in 32-bit float. */
#define DSP_TWO_PI_F                (6.28318531f)

/** @brief Maximum audible heterodyne beat frequency passed to headphones (Hz). */
#define AUDIBLE_MAX_BEAT_HZ_F       (7500.0f)

/** @brief Maximum PCM sample amplitude (~90% of INT16_MAX to leave headroom). */
#define AUDIBLE_PCM_PEAK_LIMIT_F    (29490.0f)

static const char *TAG = "dsp_audio";

/**
 * @brief Private DSP and audio synthesis state encapsulated with static linkage.
 */
typedef struct {
    app_config_t cfg;
    app_measurement_snapshot_t latest_snapshot;
    float avg_history[APP_MOVING_AVG_MAX_WINDOW];
    size_t avg_index;
    size_t avg_count;
    float avg_sum;
    app_condition_t current_condition;
    float lo_phase;
    float cue_phase;
    float env_state;
    uint32_t input_sample_rate_hz;
    uint32_t audio_output_rate_hz;
    bool initialized;
} dsp_audio_ctx_t;

static dsp_audio_ctx_t s_dsp;
static portMUX_TYPE s_dsp_mux = portMUX_INITIALIZER_UNLOCKED;

/**
 * @brief Clamps a floating-point value into [min_val, max_val] safely.
 */
static float prv_clamp_f(float val, float min_val, float max_val)
{
    if (!app_is_finite_f(val)) {
        return min_val;
    }
    if (val < min_val) {
        return min_val;
    }
    if (val > max_val) {
        return max_val;
    }
    return val;
}

/**
 * @brief Validates configuration thresholds, scale bounds, and audio limits.
 */
static bool prv_validate_config(const app_config_t *cfg)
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

    if ((cfg->db_warn_threshold < APP_DB_WARN_MIN) ||
        (cfg->db_warn_threshold > APP_DB_WARN_MAX)) {
        return false;
    }

    if ((cfg->db_bad_threshold < APP_DB_CRIT_MIN) ||
        (cfg->db_bad_threshold > APP_DB_CRIT_MAX)) {
        return false;
    }

    if (cfg->db_bad_threshold <= cfg->db_warn_threshold) {
        return false;
    }

    if ((cfg->db_hysteresis < APP_DB_HYSTERESIS_MIN) ||
        (cfg->db_hysteresis > APP_DB_HYSTERESIS_MAX)) {
        return false;
    }

    if ((cfg->db_warn_threshold + cfg->db_hysteresis) >= cfg->db_bad_threshold) {
        return false;
    }

    if (cfg->db_bar_max_scale <= cfg->db_bar_min_scale) {
        return false;
    }

    if ((cfg->moving_avg_window == 0U) ||
        (cfg->moving_avg_window > APP_MOVING_AVG_MAX_WINDOW)) {
        return false;
    }

    if ((cfg->heterodyne_lo_hz < APP_HETERO_FREQ_MIN_HZ) ||
        (cfg->heterodyne_lo_hz > APP_HETERO_FREQ_MAX_HZ)) {
        return false;
    }

    if (cfg->headphone_gain_pct > APP_AUDIO_GAIN_MAX_PCT) {
        return false;
    }

    if ((cfg->display_brightness_pct < APP_DISPLAY_BRIGHTNESS_MIN_PCT) ||
        (cfg->display_brightness_pct > APP_DISPLAY_BRIGHTNESS_MAX_PCT)) {
        return false;
    }

    if ((cfg->audio_mode != APP_AUDIO_MODE_MUTED) &&
        (cfg->audio_mode != APP_AUDIO_MODE_HETERODYNE) &&
        (cfg->audio_mode != APP_AUDIO_MODE_ENVELOPE)) {
        return false;
    }

    return true;
}

/**
 * @brief Converts a positive normalized amplitude into calibrated dB using 32-bit FPU.
 */
static float prv_amp_to_db(float norm_amp, float cal_offset_db)
{
    const float safe_amp = (app_is_finite_f(norm_amp) && (norm_amp > APP_DB_MIN_EPSILON))
                               ? norm_amp
                               : APP_DB_MIN_EPSILON;
    const float db_val = (20.0f * log10f(safe_amp)) + cal_offset_db;
    if (!app_is_finite_f(db_val)) {
        return -120.0f;
    }
    return db_val;
}

/**
 * @brief Updates the bounded moving-average filter with a new dB sample.
 */
static float prv_update_moving_average(float inst_db)
{
    const size_t win = (size_t)s_dsp.cfg.moving_avg_window;

    if (s_dsp.avg_count < win) {
        s_dsp.avg_history[s_dsp.avg_index] = inst_db;
        s_dsp.avg_sum += inst_db;
        s_dsp.avg_count++;
    } else {
        s_dsp.avg_sum -= s_dsp.avg_history[s_dsp.avg_index];
        s_dsp.avg_history[s_dsp.avg_index] = inst_db;
        s_dsp.avg_sum += inst_db;
    }

    s_dsp.avg_index = (s_dsp.avg_index + 1U) % win;

    const float mean = s_dsp.avg_sum / (float)s_dsp.avg_count;
    if (!app_is_finite_f(mean)) {
        s_dsp.avg_sum = 0.0f;
        s_dsp.avg_count = 0U;
        s_dsp.avg_index = 0U;
        return inst_db;
    }
    return mean;
}

/**
 * @brief Evaluates condition state (GOOD/WARN/BAD) with hysteresis to avoid chatter.
 */
static app_condition_t prv_update_hysteresis(float db_level)
{
    const float warn_th = s_dsp.cfg.db_warn_threshold;
    const float bad_th = s_dsp.cfg.db_bad_threshold;
    const float hyst = s_dsp.cfg.db_hysteresis;

    app_condition_t next_cond = s_dsp.current_condition;

    switch (s_dsp.current_condition) {
        case APP_CONDITION_GOOD:
            if (db_level >= bad_th) {
                next_cond = APP_CONDITION_BAD;
            } else if (db_level >= warn_th) {
                next_cond = APP_CONDITION_WARN;
            }
            break;

        case APP_CONDITION_WARN:
            if (db_level >= bad_th) {
                next_cond = APP_CONDITION_BAD;
            } else if (db_level < (warn_th - hyst)) {
                next_cond = APP_CONDITION_GOOD;
            }
            break;

        case APP_CONDITION_BAD:
            if (db_level < (bad_th - hyst)) {
                next_cond = (db_level >= warn_th) ? APP_CONDITION_WARN : APP_CONDITION_GOOD;
            }
            break;

        default:
            next_cond = APP_CONDITION_GOOD;
            break;
    }

    s_dsp.current_condition = next_cond;
    return next_cond;
}

/**
 * @brief Maps a dB level to a normalized visual bar ratio [0.0..1.0].
 */
static float prv_compute_bar_ratio(float db_level)
{
    const float min_db = s_dsp.cfg.db_bar_min_scale;
    const float max_db = s_dsp.cfg.db_bar_max_scale;
    const float span = max_db - min_db;
    if (span <= 0.0f) {
        return 0.0f;
    }
    const float ratio = (db_level - min_db) / span;
    return prv_clamp_f(ratio, 0.0f, 1.0f);
}

/**
 * @brief Applies a smooth soft-limiter and gain scaling to a normalized audio sample.
 */
static int16_t prv_shape_audible_sample(float raw_norm, uint8_t gain_pct)
{
    if (!app_is_finite_f(raw_norm) || (gain_pct == 0U)) {
        return 0;
    }

    const float limited = tanhf(raw_norm * 1.5f);
    const float gain_scale = (float)gain_pct / (float)APP_AUDIO_GAIN_MAX_PCT;
    const float scaled = limited * gain_scale * AUDIBLE_PCM_PEAK_LIMIT_F;

    const float clamped = prv_clamp_f(scaled, -32767.0f, 32767.0f);
    return (int16_t)lrintf(clamped);
}

app_status_t dsp_audio_engine_init(const app_config_t *cfg,
                                   uint32_t input_sample_rate_hz,
                                   uint32_t audio_output_rate_hz)
{
    APP_RETURN_IF_NULL(cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!prv_validate_config(cfg) ||
        (input_sample_rate_hz == 0U) ||
        (audio_output_rate_hz == 0U)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid DSP/audio init params (in_sr=%lu, out_sr=%lu)",
                           (unsigned long)input_sample_rate_hz,
                           (unsigned long)audio_output_rate_hz);
    }

    portENTER_CRITICAL(&s_dsp_mux);
    memset(&s_dsp, 0, sizeof(s_dsp));
    s_dsp.cfg = *cfg;
    s_dsp.input_sample_rate_hz = input_sample_rate_hz;
    s_dsp.audio_output_rate_hz = audio_output_rate_hz;
    s_dsp.current_condition = APP_CONDITION_GOOD;
    s_dsp.latest_snapshot.condition = APP_CONDITION_GOOD;
    s_dsp.latest_snapshot.instantaneous_db = -120.0f;
    s_dsp.latest_snapshot.filtered_db = -120.0f;
    s_dsp.latest_snapshot.peak_db = -120.0f;
    s_dsp.latest_snapshot.valid = false;
    s_dsp.initialized = true;
    portEXIT_CRITICAL(&s_dsp_mux);

    ESP_LOGI(TAG, "DSP & audio engine ready (in_sr=%lu Hz, out_sr=%lu Hz, FPU32)",
             (unsigned long)input_sample_rate_hz,
             (unsigned long)audio_output_rate_hz);
    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_deinit(void)
{
    portENTER_CRITICAL(&s_dsp_mux);
    memset(&s_dsp, 0, sizeof(s_dsp));
    portEXIT_CRITICAL(&s_dsp_mux);
    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_set_config(const app_config_t *cfg)
{
    APP_RETURN_IF_NULL(cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    if (!prv_validate_config(cfg)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Rejected invalid DSP configuration parameters");
    }

    portENTER_CRITICAL(&s_dsp_mux);
    s_dsp.cfg = *cfg;
    if (s_dsp.avg_count > (size_t)cfg->moving_avg_window) {
        memset(s_dsp.avg_history, 0, sizeof(s_dsp.avg_history));
        s_dsp.avg_index = 0U;
        s_dsp.avg_count = 0U;
        s_dsp.avg_sum = 0.0f;
    }
    portEXIT_CRITICAL(&s_dsp_mux);

    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_get_config(app_config_t *out_cfg)
{
    APP_RETURN_IF_NULL(out_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    portENTER_CRITICAL(&s_dsp_mux);
    *out_cfg = s_dsp.cfg;
    portEXIT_CRITICAL(&s_dsp_mux);

    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_process_block(const int16_t *samples,
                                            size_t sample_count,
                                            uint32_t overrun_count,
                                            app_measurement_snapshot_t *out_snapshot)
{
    APP_RETURN_IF_NULL(samples, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(out_snapshot, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    if ((sample_count == 0U) || (sample_count > APP_MAX_SAMPLE_BLOCK_SIZE)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid sample_count %zu", sample_count);
    }

    /* Exact integer accumulation in hot loop (zero FPU overhead per sample) */
    uint64_t sum_sq = 0ULL;
    int32_t peak_abs = 0;

    for (size_t i = 0U; i < sample_count; ++i) {
        const int32_t s = (int32_t)samples[i];
        const int32_t abs_s = (s < 0) ? -s : s;
        if (abs_s > peak_abs) {
            peak_abs = abs_s;
        }
        sum_sq += (uint64_t)((int64_t)s * (int64_t)s);
    }

    const float mean_sq = (float)sum_sq / (float)sample_count;
    const float inv_full_scale = 1.0f / DSP_12BIT_FULL_SCALE_AMP;
    const float rms_norm = (mean_sq > 0.0f) ? (sqrtf(mean_sq) * inv_full_scale) : 0.0f;
    const float peak_norm = (float)peak_abs * inv_full_scale;

    app_measurement_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    portENTER_CRITICAL(&s_dsp_mux);
    const float cal_offset = s_dsp.cfg.db_calibration_offset;
    const float inst_db = prv_amp_to_db(rms_norm, cal_offset);
    const float peak_db = prv_amp_to_db(peak_norm, cal_offset);
    const float filt_db = prv_update_moving_average(inst_db);
    const app_condition_t cond = prv_update_hysteresis(filt_db);
    const float bar_ratio = prv_compute_bar_ratio(filt_db);
    portEXIT_CRITICAL(&s_dsp_mux);

    snap.instantaneous_db = inst_db;
    snap.filtered_db = filt_db;
    snap.peak_db = peak_db;
    snap.rms_normalized = rms_norm;
    snap.bar_fill_ratio = bar_ratio;
    snap.condition = cond;
    snap.sample_count = (uint32_t)sample_count;
    snap.overrun_count = overrun_count;
    snap.timestamp_us = (uint64_t)esp_timer_get_time();
    snap.valid = app_is_finite_f(inst_db) &&
                 app_is_finite_f(filt_db) &&
                 app_is_finite_f(peak_db) &&
                 app_is_finite_f(bar_ratio);

    portENTER_CRITICAL(&s_dsp_mux);
    s_dsp.latest_snapshot = snap;
    portEXIT_CRITICAL(&s_dsp_mux);

    *out_snapshot = snap;
    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_render_audible_frame(const int16_t *samples,
                                                   size_t sample_count,
                                                   app_audio_frame_t *io_frame)
{
    APP_RETURN_IF_NULL(samples, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(io_frame, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(io_frame->samples, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    if ((sample_count == 0U) ||
        (sample_count > APP_MAX_SAMPLE_BLOCK_SIZE) ||
        (io_frame->capacity_samples == 0U)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid audio frame parameters");
    }

    const size_t out_len = (io_frame->capacity_samples < sample_count)
                               ? io_frame->capacity_samples
                               : sample_count;

    app_audio_mode_t mode;
    uint8_t gain_pct;
    uint32_t lo_hz;
    uint32_t in_sr;
    uint32_t out_sr;
    float lo_phase;
    float cue_phase;
    float env_state;

    portENTER_CRITICAL(&s_dsp_mux);
    mode = s_dsp.cfg.audio_mode;
    gain_pct = s_dsp.cfg.headphone_gain_pct;
    lo_hz = s_dsp.cfg.heterodyne_lo_hz;
    in_sr = s_dsp.input_sample_rate_hz;
    out_sr = (io_frame->sample_rate_hz > 0U)
                 ? io_frame->sample_rate_hz
                 : s_dsp.audio_output_rate_hz;
    lo_phase = s_dsp.lo_phase;
    cue_phase = s_dsp.cue_phase;
    env_state = s_dsp.env_state;
    portEXIT_CRITICAL(&s_dsp_mux);

    if (out_sr == 0U) {
        out_sr = DSP_DEFAULT_AUDIO_RATE_HZ;
    }

    if ((mode == APP_AUDIO_MODE_MUTED) || (gain_pct == 0U)) {
        memset(io_frame->samples, 0, out_len * sizeof(int16_t));
        io_frame->produced_samples = out_len;
        io_frame->sample_rate_hz = out_sr;
        return APP_STATUS_OK;
    }

    const float lo_step = (DSP_TWO_PI_F * (float)lo_hz) / (float)in_sr;
    const float cue_step = (DSP_TWO_PI_F * DSP_ENVELOPE_CUE_FREQ_HZ) / (float)out_sr;
    const float env_alpha = 1.0f - expf(-1.0f / (0.002f * (float)out_sr));
    const float inv_full_scale = 1.0f / DSP_12BIT_FULL_SCALE_AMP;
    const float inv_max_beat = 0.35f / AUDIBLE_MAX_BEAT_HZ_F;

    for (size_t i = 0U; i < out_len; ++i) {
        const size_t src_idx = (i * sample_count) / out_len;
        const float x_norm = (float)samples[src_idx] * inv_full_scale;

        lo_phase += lo_step;
        if (lo_phase >= DSP_TWO_PI_F) {
            lo_phase -= DSP_TWO_PI_F;
        }

        cue_phase += cue_step;
        if (cue_phase >= DSP_TWO_PI_F) {
            cue_phase -= DSP_TWO_PI_F;
        }

        float audible_norm = 0.0f;

        if (mode == APP_AUDIO_MODE_HETERODYNE) {
            const float mixed = x_norm * cosf(lo_phase);
            env_state += env_alpha * (fabsf(mixed) - env_state);
            audible_norm = mixed * (1.0f - (env_state * inv_max_beat));
        } else {
            const float rect = fabsf(x_norm);
            env_state += env_alpha * (rect - env_state);
            const float env_clamped = (env_state > 1.0f) ? 1.0f : env_state;
            audible_norm = env_clamped * sinf(cue_phase);
        }

        io_frame->samples[i] = prv_shape_audible_sample(audible_norm, gain_pct);
    }

    portENTER_CRITICAL(&s_dsp_mux);
    s_dsp.lo_phase = lo_phase;
    s_dsp.cue_phase = cue_phase;
    s_dsp.env_state = env_state;
    portEXIT_CRITICAL(&s_dsp_mux);

    io_frame->produced_samples = out_len;
    io_frame->sample_rate_hz = out_sr;
    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_get_latest_snapshot(app_measurement_snapshot_t *out_snapshot)
{
    APP_RETURN_IF_NULL(out_snapshot, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    portENTER_CRITICAL(&s_dsp_mux);
    *out_snapshot = s_dsp.latest_snapshot;
    portEXIT_CRITICAL(&s_dsp_mux);

    return APP_STATUS_OK;
}

app_status_t dsp_audio_engine_reset_state(void)
{
    if (!s_dsp.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "DSP engine not initialized");
    }

    portENTER_CRITICAL(&s_dsp_mux);
    memset(s_dsp.avg_history, 0, sizeof(s_dsp.avg_history));
    s_dsp.avg_index = 0U;
    s_dsp.avg_count = 0U;
    s_dsp.avg_sum = 0.0f;
    s_dsp.current_condition = APP_CONDITION_GOOD;
    s_dsp.lo_phase = 0.0f;
    s_dsp.cue_phase = 0.0f;
    s_dsp.env_state = 0.0f;
    memset(&s_dsp.latest_snapshot, 0, sizeof(s_dsp.latest_snapshot));
    s_dsp.latest_snapshot.condition = APP_CONDITION_GOOD;
    portEXIT_CRITICAL(&s_dsp_mux);

    return APP_STATUS_OK;
}