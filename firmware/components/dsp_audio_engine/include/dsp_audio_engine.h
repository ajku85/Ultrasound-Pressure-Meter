/**
 * @file dsp_audio_engine.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Digital signal processing (dB, moving average, hysteresis) and
 *        audible headphone audio synthesis for the ultrasonic meter.
 *
 * @details
 * Processes zero-centered signed 16-bit acoustic samples to compute:
 * - Instantaneous and peak signal levels in decibels (dB) with NaN/Inf guards.
 * - Stabilized dB level via a bounded moving-average filter.
 * - Hysteresis-guarded condition state ("GOOD", "WARN", "BAD") and normalized
 *   bar fill ratio [0.0..1.0].
 * - Safe, bounded audible PCM frames for headphone monitoring (heterodyne
 *   beat-frequency downshift or amplitude-envelope cueing).
 */

#ifndef DSP_AUDIO_ENGINE_H
#define DSP_AUDIO_ENGINE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Full-scale reference amplitude for 12-bit signed ADC samples (2^11). */
#define DSP_12BIT_FULL_SCALE_AMP        (2048.0f)

/** @brief Default audible output sample rate for headphone synthesis (Hz). */
#define DSP_DEFAULT_AUDIO_RATE_HZ       (16000U)

/** @brief Default carrier/cue frequency in Hz for envelope mode. */
#define DSP_ENVELOPE_CUE_FREQ_HZ        (880.0f)

/**
 * @brief Initializes the DSP and audible headphone synthesis engine.
 *
 * @param[in] cfg Initial validated runtime configuration (must not be NULL).
 * @param[in] input_sample_rate_hz Acoustic sampling rate in Hz (must be > 0).
 * @param[in] audio_output_rate_hz Audible headphone PCM rate in Hz (must be > 0).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p cfg is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if sample rates or configuration values are invalid.
 */
app_status_t dsp_audio_engine_init(const app_config_t *cfg,
                                   uint32_t input_sample_rate_hz,
                                   uint32_t audio_output_rate_hz);

/**
 * @brief Deinitializes and resets internal DSP and audio synthesis state.
 *
 * @return @c APP_STATUS_OK on completion.
 */
app_status_t dsp_audio_engine_deinit(void);

/**
 * @brief Updates active runtime configuration safely.
 *
 * @param[in] cfg New configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK if configuration was validated and applied.
 * - @c APP_STATUS_ERR_NULL_PTR if @p cfg is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if thresholds, hysteresis, scale, or gains are invalid.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_set_config(const app_config_t *cfg);

/**
 * @brief Retrieves a copy of the currently active DSP configuration.
 *
 * @param[out] out_cfg Destination configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_cfg is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_get_config(app_config_t *out_cfg);

/**
 * @brief Processes a block of signed acoustic samples into a measurement snapshot.
 *
 * @details
 * Computes RMS and peak levels in dB, applies the configured moving-average
 * filter, updates the hysteresis state machine ("GOOD", "WARN", "BAD"), and
 * computes the normalized bar fill ratio.
 *
 * @param[in] samples Pointer to signed 16-bit input samples (must not be NULL).
 * @param[in] sample_count Number of samples in @p samples [1..APP_MAX_SAMPLE_BLOCK_SIZE].
 * @param[in] overrun_count Current cumulative overrun count from acquisition.
 * @param[out] out_snapshot Destination measurement snapshot (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p samples or @p out_snapshot is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if @p sample_count is out of range.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_process_block(const int16_t *samples,
                                            size_t sample_count,
                                            uint32_t overrun_count,
                                            app_measurement_snapshot_t *out_snapshot);

/**
 * @brief Generates a bounded, audible PCM frame for technician headphones.
 *
 * @details
 * Translates high-frequency ultrasonic activity into an audible waveform
 * according to the configured @c audio_mode (@c APP_AUDIO_MODE_MUTED,
 * @c APP_AUDIO_MODE_HETERODYNE, or @c APP_AUDIO_MODE_ENVELOPE) and applies
 * a soft amplitude limiter scaled by @c headphone_gain_pct.
 *
 * @param[in] samples Input ultrasonic sample block (must not be NULL).
 * @param[in] sample_count Number of input samples [1..APP_MAX_SAMPLE_BLOCK_SIZE].
 * @param[in,out] io_frame Frame descriptor containing caller-owned @c samples buffer.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p samples, @p io_frame, or @p io_frame->samples is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if counts/capacities are zero or exceed limits.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_render_audible_frame(const int16_t *samples,
                                                   size_t sample_count,
                                                   app_audio_frame_t *io_frame);

/**
 * @brief Retrieves the latest computed measurement snapshot in a thread-safe manner.
 *
 * @param[out] out_snapshot Destination snapshot structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_snapshot is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_get_latest_snapshot(app_measurement_snapshot_t *out_snapshot);

/**
 * @brief Resets moving-average history, hysteresis state, and oscillator phase.
 *
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if engine is not initialized.
 */
app_status_t dsp_audio_engine_reset_state(void);

#ifdef __cplusplus
}
#endif

#endif /* DSP_AUDIO_ENGINE_H */