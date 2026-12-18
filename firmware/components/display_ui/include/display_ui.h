/**
 * @file display_ui.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Decoupled UI state, dB readout, Good/Warn/Bad bar indicator, and
 *        interactive configuration/diagnostics view controller.
 *
 * @details
 * Formats acoustic measurement snapshots, condition bars ("GOOD", "WARN",
 * "BAD"), editable configuration parameters, and system diagnostics into a
 * structured frame model, optionally forwarding rendered text lines to a
 * caller-supplied SPI3/TFT output callback without dynamic memory allocation.
 */

#ifndef DISPLAY_UI_H
#define DISPLAY_UI_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Number of discrete segments rendered in the visual condition bar. */
#define DISPLAY_UI_BAR_SEGMENTS         (20U)

/** @brief Maximum line length for formatted UI lines. */
#define DISPLAY_UI_LINE_MAX_CHARS       (64U)

/** @brief Number of text lines in a rendered UI screen frame. */
#define DISPLAY_UI_MAX_LINES            (8U)

/**
 * @brief Editable configuration items accessible from the UI config screen.
 */
typedef enum {
    DISPLAY_UI_CFG_ITEM_WARN_DB = 0,        /**< Warning threshold in dB. */
    DISPLAY_UI_CFG_ITEM_BAD_DB,             /**< Critical ("BAD") threshold in dB. */
    DISPLAY_UI_CFG_ITEM_CAL_OFFSET_DB,      /**< Calibration offset in dB. */
    DISPLAY_UI_CFG_ITEM_AUDIO_MODE,         /**< Headphone audio mode. */
    DISPLAY_UI_CFG_ITEM_AUDIO_GAIN_PCT,     /**< Headphone gain percentage. */
    DISPLAY_UI_CFG_ITEM_BRIGHTNESS_PCT,     /**< TFT backlight brightness %. */
    DISPLAY_UI_CFG_ITEM_COUNT               /**< Total count of editable items. */
} display_ui_cfg_item_t;

/**
 * @brief Diagnostic summary passed to the UI diagnostics view.
 */
typedef struct {
    uint32_t ring_buffered_samples;         /**< Unread samples in ring buffer. */
    uint32_t ring_overrun_count;            /**< Cumulative ring-buffer overruns. */
    uint32_t spi_error_count;               /**< Cumulative SPI acquisition errors. */
    uint32_t battery_mv;                    /**< Measured battery voltage in mV. */
    bool nvs_ready;                         /**< True if NVS config manager active. */
    bool audio_active;                      /**< True if headphone audio unmuted. */
} display_ui_diag_info_t;

/**
 * @brief Structured render output representing the current display screen.
 */
typedef struct {
    app_ui_view_t active_view;              /**< Active screen view. */
    app_condition_t condition;              /**< Current bar condition (GOOD/WARN/BAD). */
    const char *status_badge;               /**< Concise status text ("GOOD", "WARN", "BAD"). */
    float display_db;                       /**< Stabilized dB value shown on screen. */
    float bar_fill_ratio;                   /**< Normalized bar fill [0.0..1.0]. */
    size_t filled_segments;                 /**< Filled bar segments [0..DISPLAY_UI_BAR_SEGMENTS]. */
    bool editing_field;                     /**< True when adjusting selected config item. */
    display_ui_cfg_item_t selected_item;    /**< Currently selected config item. */
    char lines[DISPLAY_UI_MAX_LINES][DISPLAY_UI_LINE_MAX_CHARS]; /**< Screen lines. */
    size_t line_count;                      /**< Number of populated lines. */
} display_ui_frame_t;

/**
 * @brief Optional hardware backend callback for pushing formatted UI lines to TFT.
 *
 * @param[in] frame Pointer to rendered UI frame (must not be NULL).
 * @param[in] user_ctx Optional opaque context pointer.
 */
typedef void (*display_ui_render_cb_t)(const display_ui_frame_t *frame, void *user_ctx);

/**
 * @brief Hardware and render callback configuration for @c display_ui.
 */
typedef struct {
    display_ui_render_cb_t render_cb;       /**< Optional TFT/SPI3 sink callback. */
    void *render_user_ctx;                  /**< Opaque user pointer for callback. */
    uint32_t min_refresh_interval_ms;       /**< Minimum interval between renders. */
} display_ui_config_t;

/**
 * @brief Initializes the UI controller with initial configuration.
 *
 * @param[in] initial_cfg Initial runtime configuration (must not be NULL).
 * @param[in] ui_cfg Optional UI configuration/callback settings (may be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p initial_cfg is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if @p initial_cfg contains non-finite values.
 */
app_status_t display_ui_init(const app_config_t *initial_cfg,
                             const display_ui_config_t *ui_cfg);

/**
 * @brief Deinitializes the UI module and releases its mutex.
 *
 * @return @c APP_STATUS_OK on completion.
 */
app_status_t display_ui_deinit(void);

/**
 * @brief Synchronizes the UI's working configuration copy.
 *
 * @param[in] cfg Updated configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p cfg is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_sync_config(const app_config_t *cfg);

/**
 * @brief Retrieves a copy of the UI's working configuration.
 *
 * @param[out] out_cfg Destination configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_cfg is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_get_working_config(app_config_t *out_cfg);

/**
 * @brief Updates the latest acoustic measurement snapshot shown on the meter.
 *
 * @param[in] snapshot Latest measurement snapshot (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p snapshot is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_update_measurement(const app_measurement_snapshot_t *snapshot);

/**
 * @brief Updates diagnostic counters shown in the diagnostics screen.
 *
 * @param[in] diag Latest diagnostic summary (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p diag is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_update_diagnostics(const display_ui_diag_info_t *diag);

/**
 * @brief Handles a user input event (encoder rotation/press or auxiliary button).
 *
 * @param[in] event User input event to process.
 * @param[out] out_cfg_changed Optional flag set to true if config changed.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_handle_input(app_input_event_t event, bool *out_cfg_changed);

/**
 * @brief Switches the active UI screen explicitly.
 *
 * @param[in] view Target screen view.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_INVALID_ARG if @p view is not a valid @c app_ui_view_t.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_set_view(app_ui_view_t view);

/**
 * @brief Builds the current UI frame and invokes the render callback if registered.
 *
 * @param[in] force_render True to bypass rate limiting; false to respect interval.
 * @param[out] out_frame Optional destination frame buffer (may be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t display_ui_render(bool force_render, display_ui_frame_t *out_frame);

#ifdef __cplusplus
}
#endif

#endif /* DISPLAY_UI_H */