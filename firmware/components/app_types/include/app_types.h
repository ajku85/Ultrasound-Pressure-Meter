/**
 * @file app_types.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.1.0
 * @brief Core domain contracts, status codes, safety macros, and packed
 *        storage records for the ESP32-S3 ultrasonic measurement instrument.
 *
 * @details
 * Defines strongly typed structures, bounds, condition states ("GOOD", "WARN",
 * "BAD"), headphone audio monitoring modes, privacy-aware configuration fields,
 * error-logging helper macros, and a packed binary record verified at compile
 * time with @c _Static_assert for deterministic non-volatile storage.
 *
 * Runtime structures stay naturally aligned for fast 32-bit Xtensa LX7 access,
 * while @c __attribute__((packed)) is restricted strictly to the serialized
 * storage record boundary.
 */

#ifndef APP_TYPES_H
#define APP_TYPES_H

#include <math.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_log.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Magic header ("USM1") used to detect valid persisted configuration records. */
#define APP_CFG_MAGIC_VALUE             (0x55534D31U)

/** @brief Schema version for persisted binary configuration records. */
#define APP_CFG_SCHEMA_VERSION          (1U)

/** @brief Maximum samples processed per acquisition/DSP block. */
#define APP_MAX_SAMPLE_BLOCK_SIZE       (1024U)

/** @brief Ring buffer capacity in samples (must be a power of two). */
#define APP_RING_BUFFER_CAPACITY        (4096U)

/** @brief Maximum moving-average window length in frames. */
#define APP_MOVING_AVG_MAX_WINDOW       (32U)

/** @brief Safe positive floor to prevent log10(0), NaN, or -Inf in dB math. */
#define APP_DB_MIN_EPSILON              (1.0e-7f)

/** @brief Lower bound for configurable warning threshold (dB). */
#define APP_DB_WARN_MIN                 (-120.0f)

/** @brief Upper bound for configurable warning threshold (dB). */
#define APP_DB_WARN_MAX                 (160.0f)

/** @brief Lower bound for configurable critical ("BAD") threshold (dB). */
#define APP_DB_CRIT_MIN                 (-119.0f)

/** @brief Upper bound for configurable critical ("BAD") threshold (dB). */
#define APP_DB_CRIT_MAX                 (170.0f)

/** @brief Minimum allowed hysteresis band in dB. */
#define APP_DB_HYSTERESIS_MIN           (0.0f)

/** @brief Maximum allowed hysteresis band in dB. */
#define APP_DB_HYSTERESIS_MAX           (20.0f)

/** @brief Minimum headphone output gain percentage. */
#define APP_AUDIO_GAIN_MIN_PCT          (0U)

/** @brief Maximum headphone output gain percentage. */
#define APP_AUDIO_GAIN_MAX_PCT          (100U)

/** @brief Minimum heterodyne local oscillator frequency in Hz. */
#define APP_HETERO_FREQ_MIN_HZ          (15000U)

/** @brief Maximum heterodyne local oscillator frequency in Hz. */
#define APP_HETERO_FREQ_MAX_HZ          (95000U)

/** @brief Minimum allowed display backlight brightness percentage. */
#define APP_DISPLAY_BRIGHTNESS_MIN_PCT  (1U)

/** @brief Maximum allowed display backlight brightness percentage. */
#define APP_DISPLAY_BRIGHTNESS_MAX_PCT  (100U)

/**
 * @brief Logs an error with function context and returns a status value.
 *
 * @param[in] tag Logging tag string.
 * @param[in] ret_val Value returned from the current function on failure.
 * @param[in] ... Printf-style format string and arguments.
 */
#define APP_LOG_ERR_RETURN(tag, ret_val, ...)         \
    do {                                              \
        ESP_LOGE((tag), "In %s: " __VA_ARGS__,        \
                 __func__);                           \
        return (ret_val);                             \
    } while (0)

/**
 * @brief Checks a pointer condition and logs an error before returning if NULL.
 *
 * @param[in] ptr Pointer expression to validate.
 * @param[in] tag Logging tag string.
 * @param[in] ret_val Status value returned when @p ptr is NULL.
 */
#define APP_RETURN_IF_NULL(ptr, tag, ret_val)         \
    do {                                              \
        if ((ptr) == NULL) {                          \
            APP_LOG_ERR_RETURN((tag), (ret_val),      \
                               "NULL pointer '%s'",   \
                               #ptr);                 \
        }                                             \
    } while (0)

/**
 * @brief Standard status codes across firmware components.
 */
typedef enum {
    APP_STATUS_OK = 0,              /**< Operation completed without errors. */
    APP_STATUS_ERR_NULL_PTR,        /**< Required pointer argument was NULL. */
    APP_STATUS_ERR_INVALID_ARG,     /**< Argument out of range or invalid. */
    APP_STATUS_ERR_NO_MEMORY,       /**< Insufficient capacity or allocation failure. */
    APP_STATUS_ERR_NOT_INITIALIZED, /**< Module called before initialization. */
    APP_STATUS_ERR_BUSY,            /**< Resource busy or lock timeout. */
    APP_STATUS_ERR_IO,              /**< Bus, hardware, or storage I/O error. */
    APP_STATUS_ERR_CORRUPT          /**< Magic header, schema, or CRC mismatch. */
} app_status_t;

/**
 * @brief Qualitative status classification for the dB bar indicator.
 */
typedef enum {
    APP_CONDITION_GOOD = 0,         /**< Normal level ("GOOD"). */
    APP_CONDITION_WARN,             /**< Elevated caution level ("WARN"). */
    APP_CONDITION_BAD               /**< Critical/alert level ("BAD"). */
} app_condition_t;

/**
 * @brief Audible monitoring mode for headphone output.
 */
typedef enum {
    APP_AUDIO_MODE_MUTED = 0,       /**< Headphone audio output muted. */
    APP_AUDIO_MODE_HETERODYNE,      /**< Beat-frequency downshift into audible band. */
    APP_AUDIO_MODE_ENVELOPE         /**< Demodulated ultrasonic envelope cue tone. */
} app_audio_mode_t;

/**
 * @brief Active screen mode on the TFT display.
 */
typedef enum {
    APP_UI_VIEW_METER = 0,          /**< Main dB readout, Good/Bad bar, and audio status. */
    APP_UI_VIEW_CONFIG,             /**< Configuration editing screen. */
    APP_UI_VIEW_DIAGNOSTICS         /**< Acquisition, battery, and health diagnostics. */
} app_ui_view_t;

/**
 * @brief Discrete user input events from rotary encoder and pushbuttons.
 */
typedef enum {
    APP_INPUT_NONE = 0,             /**< No input event detected. */
    APP_INPUT_ENC_CW,               /**< Rotary encoder rotated clockwise. */
    APP_INPUT_ENC_CCW,              /**< Rotary encoder rotated counter-clockwise. */
    APP_INPUT_ENC_PRESS,            /**< Rotary encoder pushbutton pressed. */
    APP_INPUT_AUX_PRESS             /**< Auxiliary pushbutton pressed. */
} app_input_event_t;

/**
 * @brief Runtime device configuration (naturally aligned in SRAM).
 */
typedef struct {
    float db_calibration_offset;    /**< Calibration offset applied to dB level (dB). */
    float db_warn_threshold;        /**< Warning threshold for bar status (dB). */
    float db_bad_threshold;         /**< Critical ("BAD") threshold for bar status (dB). */
    float db_hysteresis;            /**< Hysteresis band in dB to prevent chatter. */
    float db_bar_min_scale;         /**< Lower dB bound corresponding to 0% bar fill. */
    float db_bar_max_scale;         /**< Upper dB bound corresponding to 100% bar fill. */
    uint32_t heterodyne_lo_hz;      /**< Local oscillator frequency for heterodyne (Hz). */
    uint8_t moving_avg_window;      /**< Moving-average filter depth [1..32]. */
    app_audio_mode_t audio_mode;    /**< Active headphone audio translation mode. */
    uint8_t headphone_gain_pct;     /**< Headphone gain percentage [0..100]. */
    uint8_t display_brightness_pct; /**< Display backlight percentage [1..100]. */
    bool privacy_redact_logs;       /**< Redact sensitive/identifying fields in logs. */
    bool auto_save_config;          /**< Automatically persist valid config updates. */
} app_config_t;

/**
 * @brief Packed binary record for deterministic NVS storage serialization.
 *
 * @details
 * Packed strictly at the storage boundary to prevent cross-version or
 * cross-compiler struct padding discrepancies; verified with @c _Static_assert.
 */
typedef struct __attribute__((packed)) {
    uint32_t magic;                 /**< Must equal @c APP_CFG_MAGIC_VALUE. */
    uint16_t schema_version;        /**< Must equal @c APP_CFG_SCHEMA_VERSION. */
    uint8_t audio_mode;             /**< Encoded @c app_audio_mode_t value. */
    uint8_t moving_avg_window;      /**< Moving-average window [1..32]. */
    uint8_t headphone_gain_pct;     /**< Headphone gain [0..100]. */
    uint8_t display_brightness_pct; /**< Display brightness [1..100]. */
    uint8_t privacy_redact_logs;    /**< Non-zero if log redaction is enabled. */
    uint8_t auto_save_config;       /**< Non-zero if auto-save is enabled. */
    uint32_t heterodyne_lo_hz;      /**< Heterodyne oscillator frequency in Hz. */
    float db_calibration_offset;    /**< Calibration offset in dB. */
    float db_warn_threshold;        /**< Warning threshold in dB. */
    float db_bad_threshold;         /**< Critical ("BAD") threshold in dB. */
    float db_hysteresis;            /**< Hysteresis band in dB. */
    float db_bar_min_scale;         /**< Visual bar minimum scale in dB. */
    float db_bar_max_scale;         /**< Visual bar maximum scale in dB. */
    uint32_t crc32;                 /**< CRC-32 checksum over preceding bytes. */
} app_packed_config_record_t;

_Static_assert(sizeof(app_packed_config_record_t) == 44U,
               "app_packed_config_record_t size mismatch; verify packed layout.");

/**
 * @brief Acoustic measurement snapshot consumed by UI, CLI, and diagnostics.
 */
typedef struct {
    float instantaneous_db;         /**< Instantaneous block level in dB. */
    float filtered_db;              /**< Moving-average stabilized level in dB. */
    float peak_db;                  /**< Peak level observed in current frame in dB. */
    float rms_normalized;           /**< Normalized AC RMS amplitude [0.0..1.0+]. */
    float bar_fill_ratio;           /**< Normalized bar fill ratio [0.0..1.0]. */
    app_condition_t condition;      /**< Hysteresis-stabilized status (GOOD/WARN/BAD). */
    uint32_t sample_count;          /**< Samples processed in current block. */
    uint32_t overrun_count;         /**< Cumulative sample ring-buffer overruns. */
    uint64_t timestamp_us;          /**< Monotonic timestamp in microseconds. */
    bool valid;                     /**< True when snapshot contains finite values. */
} app_measurement_snapshot_t;

/**
 * @brief PCM audio output frame descriptor for headphone monitoring.
 */
typedef struct {
    int16_t *samples;               /**< Pointer to caller/pool-owned PCM buffer. */
    size_t capacity_samples;        /**< Maximum number of @c int16_t samples. */
    size_t produced_samples;        /**< Number of valid samples generated. */
    uint32_t sample_rate_hz;        /**< Output sample rate in Hz. */
} app_audio_frame_t;

/**
 * @brief Checks whether a floating-point value is finite (not NaN or Inf).
 *
 * @param[in] value Floating-point number to inspect.
 * @return True if finite, false otherwise.
 */
static inline bool app_is_finite_f(float value)
{
    return (isfinite(value) != 0);
}

/**
 * @brief Converts an @c app_condition_t value to a concise readable label.
 *
 * @param[in] cond Condition enumeration value.
 * @return Constant label string ("GOOD", "WARN", or "BAD").
 */
static inline const char *app_condition_to_str(app_condition_t cond)
{
    switch (cond) {
        case APP_CONDITION_GOOD:
            return "GOOD";
        case APP_CONDITION_WARN:
            return "WARN";
        case APP_CONDITION_BAD:
            return "BAD";
        default:
            return "BAD";
    }
}

#ifdef __cplusplus
}
#endif

#endif /* APP_TYPES_H */
