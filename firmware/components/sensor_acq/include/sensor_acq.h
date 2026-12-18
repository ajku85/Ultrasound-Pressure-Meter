/**
 * @file sensor_acq.h
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.0
 * @brief Thread-safe ultrasonic sample acquisition interface for the ADS7042 SAR ADC
 *        with static binary semaphore producer-consumer synchronization.
 */

#ifndef SENSOR_ACQ_H
#define SENSOR_ACQ_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Hardware and sampling configuration for the ADS7042 acquisition subsystem.
 */
typedef struct {
    int spi_host;               /**< ESP-IDF SPI host identifier (e.g. SPI2_HOST). */
    int pin_sclk;               /**< GPIO number for SPI SCLK. */
    int pin_miso;               /**< GPIO number for SPI MISO (ADS7042 SDO). */
    int pin_cs;                 /**< GPIO number for SPI CS. */
    uint32_t spi_clock_hz;      /**< SPI clock frequency in Hz. */
    uint32_t sample_rate_hz;    /**< Target ultrasonic sampling rate in Hz. */
    bool enable_hardware_spi;   /**< True to initialize physical SPI2 master; false for bench mode. */
} sensor_acq_hw_config_t;

/**
 * @brief Acquisition ring-buffer and SPI diagnostic counters.
 */
typedef struct {
    size_t buffered_samples;    /**< Unread samples currently in ring buffer. */
    size_t capacity_samples;    /**< Total capacity of ring buffer in samples. */
    uint32_t total_pushed;      /**< Cumulative samples pushed into buffer. */
    uint32_t total_popped;      /**< Cumulative samples popped from buffer. */
    uint32_t overrun_count;     /**< Cumulative samples dropped due to ring overflow. */
    uint32_t spi_error_count;   /**< Cumulative hardware SPI transaction errors. */
} sensor_acq_stats_t;

/**
 * @brief Initializes the acquisition ring buffer, static binary semaphore,
 *        and optional SPI2 master peripheral.
 */
app_status_t sensor_acq_init(const sensor_acq_hw_config_t *hw_cfg);

/**
 * @brief Deinitializes the acquisition module and releases SPI resources if active.
 */
app_status_t sensor_acq_deinit(void);

/**
 * @brief Decodes a 16-bit SPI word from the ADS7042 (12-bit result shifted left
 *        by 2 bits) into a zero-centered signed sample in [-2048, +2047].
 */
int16_t sensor_acq_decode_ads7042_word(uint16_t raw_word);

/**
 * @brief Pushes signed samples into the ring buffer and signals the binary semaphore.
 */
app_status_t sensor_acq_push_samples(const int16_t *samples, size_t count, size_t *out_written);

/**
 * @brief Pops up to @p max_count samples from the ring buffer in FIFO order.
 */
app_status_t sensor_acq_pop_samples(int16_t *out_samples, size_t max_count, size_t *out_read);

/**
 * @brief Acquires a burst of samples over physical SPI2 when enabled.
 */
app_status_t sensor_acq_poll_hardware_burst(size_t sample_count);

/**
 * @brief Blocks the calling task on the static binary semaphore until new samples
 *        arrive or @p timeout_ms expires.
 */
app_status_t sensor_acq_wait_for_data(uint32_t timeout_ms);

/**
 * @brief Retrieves a consistent snapshot of acquisition statistics.
 */
app_status_t sensor_acq_get_stats(sensor_acq_stats_t *out_stats);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_ACQ_H */