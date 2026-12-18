/**
 * @file cli_service.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Safe command-line interface service for diagnostics, threshold and
 *        audio configuration, and privacy-aware status inspection.
 *
 * @details
 * Parses text command lines using strict numeric range checks and bounded
 * string formatting without dynamic allocation during command execution.
 * Supports direct invocation from a UART/console task as well as automated
 * testbench verification.
 */

#ifndef CLI_SERVICE_H
#define CLI_SERVICE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief Maximum accepted length of a single CLI input line (excluding NUL). */
#define CLI_SERVICE_MAX_LINE_LEN        (128U)

/** @brief Maximum length of a CLI command response buffer. */
#define CLI_SERVICE_MAX_RESPONSE_LEN    (256U)

/** @brief Maximum number of whitespace-separated tokens per command line. */
#define CLI_SERVICE_MAX_TOKENS          (6U)

/**
 * @brief Initializes the CLI service module.
 *
 * @return @c APP_STATUS_OK on success.
 */
app_status_t cli_service_init(void);

/**
 * @brief Deinitializes the CLI service module.
 *
 * @return @c APP_STATUS_OK on completion.
 */
app_status_t cli_service_deinit(void);

/**
 * @brief Executes a single CLI command line and writes a response message.
 *
 * @details
 * Supported commands:
 * - @c help
 * - @c status
 * - @c stats
 * - @c set_warn <dB>
 * - @c set_bad <dB>
 * - @c set_cal <dB>
 * - @c set_audio <mute|hetero|envelope>
 * - @c set_gain <0..100>
 * - @c set_privacy <on|off>
 * - @c save
 * - @c reset_cfg
 *
 * @param[in] cmd_line Null-terminated command string (must not be NULL).
 * @param[out] out_response Destination response buffer (must not be NULL).
 * @param[in] response_capacity Capacity of @p out_response in bytes (must be > 0).
 * @param[out] out_cfg_updated Optional flag set to true if configuration changed.
 * @return
 * - @c APP_STATUS_OK if command was executed cleanly.
 * - @c APP_STATUS_ERR_NULL_PTR if @p cmd_line or @p out_response is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if line is empty, too long, or invalid syntax/value.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if CLI service is not initialized.
 */
app_status_t cli_service_execute_line(const char *cmd_line,
                                      char *out_response,
                                      size_t response_capacity,
                                      bool *out_cfg_updated);

#ifdef __cplusplus
}
#endif

#endif /* CLI_SERVICE_H */
