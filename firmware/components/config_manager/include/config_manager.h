/**
 * @file config_manager.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.0.0
 * @brief Thread-safe runtime configuration and NVS persistence manager with
 *        CRC-32 integrity checks, bounds validation, and privacy-aware logging.
 */

#ifndef CONFIG_MANAGER_H
#define CONFIG_MANAGER_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/** @brief NVS namespace used to store the packed ultrasonic meter configuration. */
#define CONFIG_MANAGER_NVS_NAMESPACE    "usm_cfg"

/** @brief NVS key storing the serialized @c app_packed_config_record_t blob. */
#define CONFIG_MANAGER_NVS_KEY          "cfg_blob"

/**
 * @brief Initializes NVS flash and loads persisted configuration (or safe defaults).
 *
 * @details
 * Initializes the default NVS partition, attempts to read and validate the
 * stored @c app_packed_config_record_t record (checking magic, schema version,
 * CRC-32, and parameter bounds), and falls back to safe factory defaults if no
 * valid record exists.
 *
 * @param[out] out_cfg Optional pointer receiving the active loaded configuration.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_IO if NVS flash initialization or read fails critically.
 */
app_status_t config_manager_init(app_config_t *out_cfg);

/**
 * @brief Deinitializes the configuration manager module state.
 *
 * @return @c APP_STATUS_OK on completion.
 */
app_status_t config_manager_deinit(void);

/**
 * @brief Returns deterministic factory-default configuration values.
 *
 * @param[out] out_defaults Destination configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_defaults is NULL.
 */
app_status_t config_manager_get_defaults(app_config_t *out_defaults);

/**
 * @brief Retrieves a thread-safe copy of the active runtime configuration.
 *
 * @param[out] out_cfg Destination configuration structure (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p out_cfg is NULL.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 */
app_status_t config_manager_get(app_config_t *out_cfg);

/**
 * @brief Validates and updates runtime configuration, optionally persisting to NVS.
 *
 * @details
 * If @c auto_save_config is enabled on the validated configuration, commits the
 * packed record to NVS immediately.
 *
 * @param[in] new_cfg Candidate configuration values (must not be NULL).
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NULL_PTR if @p new_cfg is NULL.
 * - @c APP_STATUS_ERR_INVALID_ARG if any parameter or threshold is invalid.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 * - @c APP_STATUS_ERR_IO if auto-save to NVS fails.
 */
app_status_t config_manager_set(const app_config_t *new_cfg);

/**
 * @brief Explicitly serializes and writes the active configuration to NVS.
 *
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 * - @c APP_STATUS_ERR_IO if NVS open/write/commit fails.
 */
app_status_t config_manager_save(void);

/**
 * @brief Restores factory-default configuration and persists it to NVS.
 *
 * @param[out] out_cfg Optional pointer receiving the restored default configuration.
 * @return
 * - @c APP_STATUS_OK on success.
 * - @c APP_STATUS_ERR_NOT_INITIALIZED if module is not initialized.
 * - @c APP_STATUS_ERR_IO if NVS write/commit fails.
 */
app_status_t config_manager_factory_reset(app_config_t *out_cfg);

/**
 * @brief Computes IEEE 802.3 CRC-32 over an arbitrary byte buffer.
 *
 * @param[in] data Pointer to input byte buffer (must not be NULL if @p len > 0).
 * @param[in] len Number of bytes to checksum.
 * @return Computed 32-bit CRC checksum (0 if invalid input).
 */
uint32_t config_manager_crc32(const uint8_t *data, size_t len);

#ifdef __cplusplus
}
#endif

#endif /* CONFIG_MANAGER_H */
