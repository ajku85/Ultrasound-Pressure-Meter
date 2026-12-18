/**
 * @file sensor_acq.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 1.2.1
 * @brief Thread-safe ultrasonic sample acquisition, ADS7042 SPI2 DMA driver
 *        (1 MSPS / 20 MHz SCLK), bounded static ring buffer, and event-driven
 *        binary semaphore signaling for ESP32-S3.
 */

#include "sensor_acq.h"

#include <string.h>
#include "driver/spi_master.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"

/** @brief Bit mask for the 12-bit unsigned sample inside ADS7042 16-bit frame. */
#define ADS7042_DATA_MASK           (0x0FFFU)

/** @brief Bit shift to align ADS7042 12-bit data (bits [13:2]) to LSB. */
#define ADS7042_DATA_SHIFT          (2U)

/** @brief Mid-scale offset for bipolar signed conversion of 12-bit ADC codes. */
#define ADS7042_MIDSCALE_OFFSET     (2048)

/** @brief Maximum samples read in a single SPI DMA burst (1024 @ 1 MSPS = 1.024 ms). */
#define ADS7042_MAX_DMA_BURST       (1024U)

static const char *TAG = "sensor_acq";

/**
 * @brief Private acquisition context encapsulated with static linkage.
 */
typedef struct {
    int16_t ring[APP_RING_BUFFER_CAPACITY];
    size_t head;
    size_t tail;
    size_t count;
    uint32_t overrun_count;
    uint32_t spi_error_count;
    sensor_acq_hw_config_t hw_cfg;
    spi_device_handle_t spi_dev;
    uint16_t *dma_rx_buf;
    int16_t decode_scratch[ADS7042_MAX_DMA_BURST];
    bool spi_bus_owned;
    bool initialized;
    StaticSemaphore_t data_sem_buffer;
    SemaphoreHandle_t data_sem;
} sensor_acq_ctx_t;

static sensor_acq_ctx_t s_acq;
static portMUX_TYPE s_acq_mux = portMUX_INITIALIZER_UNLOCKED;

/**
 * @brief Validates hardware configuration boundaries before initialization.
 */
static bool prv_validate_hw_config(const sensor_acq_hw_config_t *cfg)
{
    if (cfg == NULL) {
        return false;
    }

    if ((cfg->sample_rate_hz == 0U) || (cfg->sample_rate_hz > 1000000U)) {
        return false;
    }

    if (cfg->enable_hardware_spi) {
        if ((cfg->pin_sclk < 0) || (cfg->pin_miso < 0) || (cfg->pin_cs < 0)) {
            return false;
        }
        if ((cfg->spi_clock_hz < 100000U) || (cfg->spi_clock_hz > 40000000U)) {
            return false;
        }
    }

    return true;
}

/**
 * @brief Initializes SPI2 master bus, ADS7042 SPI device, and DMA RX buffer.
 */
static app_status_t prv_init_ads7042_spi(const sensor_acq_hw_config_t *cfg)
{
    const spi_host_device_t host = (spi_host_device_t)cfg->spi_host;

    spi_bus_config_t bus_cfg;
    memset(&bus_cfg, 0, sizeof(bus_cfg));
    bus_cfg.mosi_io_num = -1; /* ADS7042 is read-only (SDO -> MISO) */
    bus_cfg.miso_io_num = cfg->pin_miso;
    bus_cfg.sclk_io_num = cfg->pin_sclk;
    bus_cfg.quadwp_io_num = -1;
    bus_cfg.quadhd_io_num = -1;
    bus_cfg.max_transfer_sz = (int)(ADS7042_MAX_DMA_BURST * sizeof(uint16_t));

    esp_err_t err = spi_bus_initialize(host, &bus_cfg, SPI_DMA_CH_AUTO);
    if (err == ESP_ERR_INVALID_STATE) {
        s_acq.spi_bus_owned = false;
    } else if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_initialize failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    } else {
        s_acq.spi_bus_owned = true;
    }

    spi_device_interface_config_t dev_cfg;
    memset(&dev_cfg, 0, sizeof(dev_cfg));
    dev_cfg.clock_speed_hz = (int)cfg->spi_clock_hz;
    dev_cfg.mode = 0; /* CPOL=0, CPHA=0 per ADS7042 timing specification */
    dev_cfg.spics_io_num = cfg->pin_cs;
    dev_cfg.queue_size = 2;
    dev_cfg.cs_ena_pretrans = 1;
    dev_cfg.cs_ena_posttrans = 1;

    err = spi_bus_add_device(host, &dev_cfg, &s_acq.spi_dev);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spi_bus_add_device(ADS7042) failed: %s", esp_err_to_name(err));
        if (s_acq.spi_bus_owned) {
            (void)spi_bus_free(host);
            s_acq.spi_bus_owned = false;
        }
        return APP_STATUS_ERR_BUSY;
    }

    s_acq.dma_rx_buf = (uint16_t *)heap_caps_malloc(ADS7042_MAX_DMA_BURST * sizeof(uint16_t),
                                                    MALLOC_CAP_DMA | MALLOC_CAP_32BIT);
    if (s_acq.dma_rx_buf == NULL) {
        ESP_LOGE(TAG, "Failed to allocate DMA-capable RX buffer for ADS7042");
        (void)spi_bus_remove_device(s_acq.spi_dev);
        s_acq.spi_dev = NULL;
        if (s_acq.spi_bus_owned) {
            (void)spi_bus_free(host);
            s_acq.spi_bus_owned = false;
        }
        return APP_STATUS_ERR_NO_MEMORY;
    }

    memset(s_acq.dma_rx_buf, 0, ADS7042_MAX_DMA_BURST * sizeof(uint16_t));
    return APP_STATUS_OK;
}

/**
 * @brief Releases ADS7042 SPI device, DMA RX buffer, and SPI bus if owned.
 */
static void prv_deinit_ads7042_spi(void)
{
    const spi_host_device_t host = (spi_host_device_t)s_acq.hw_cfg.spi_host;

    if (s_acq.dma_rx_buf != NULL) {
        heap_caps_free(s_acq.dma_rx_buf);
        s_acq.dma_rx_buf = NULL;
    }
    if (s_acq.spi_dev != NULL) {
        (void)spi_bus_remove_device(s_acq.spi_dev);
        s_acq.spi_dev = NULL;
    }
    if (s_acq.spi_bus_owned) {
        (void)spi_bus_free(host);
        s_acq.spi_bus_owned = false;
    }
}

app_status_t sensor_acq_init(const sensor_acq_hw_config_t *hw_cfg)
{
    APP_RETURN_IF_NULL(hw_cfg, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!prv_validate_hw_config(hw_cfg)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid hardware configuration parameters");
    }

    if (s_acq.initialized) {
        (void)sensor_acq_deinit();
    }

    portENTER_CRITICAL(&s_acq_mux);
    memset(&s_acq, 0, sizeof(s_acq));
    s_acq.hw_cfg = *hw_cfg;
    s_acq.data_sem = xSemaphoreCreateBinaryStatic(&s_acq.data_sem_buffer);
    s_acq.initialized = (s_acq.data_sem != NULL);
    portEXIT_CRITICAL(&s_acq_mux);

    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NO_MEMORY,
                           "Failed to create static binary semaphore");
    }

    if (hw_cfg->enable_hardware_spi) {
        const app_status_t spi_st = prv_init_ads7042_spi(hw_cfg);
        if (spi_st != APP_STATUS_OK) {
            portENTER_CRITICAL(&s_acq_mux);
            memset(&s_acq, 0, sizeof(s_acq));
            portEXIT_CRITICAL(&s_acq_mux);
            return spi_st;
        }
    }

    ESP_LOGI(TAG, "Acquisition initialized (hw_spi=%s, sr=%lu Hz, cap=%u)",
             hw_cfg->enable_hardware_spi ? "true" : "false",
             (unsigned long)hw_cfg->sample_rate_hz,
             (unsigned)APP_RING_BUFFER_CAPACITY);
    return APP_STATUS_OK;
}

app_status_t sensor_acq_deinit(void)
{
    if (s_acq.hw_cfg.enable_hardware_spi) {
        prv_deinit_ads7042_spi();
    }

    portENTER_CRITICAL(&s_acq_mux);
    if (s_acq.data_sem != NULL) {
        vSemaphoreDelete(s_acq.data_sem);
    }
    memset(&s_acq, 0, sizeof(s_acq));
    portEXIT_CRITICAL(&s_acq_mux);
    return APP_STATUS_OK;
}

int16_t sensor_acq_decode_ads7042_word(uint16_t raw_spi_word)
{
    const uint16_t code_12b = (uint16_t)((raw_spi_word >> ADS7042_DATA_SHIFT) & ADS7042_DATA_MASK);
    const int32_t signed_val = (int32_t)code_12b - ADS7042_MIDSCALE_OFFSET;
    return (int16_t)signed_val;
}

app_status_t sensor_acq_push_samples(const int16_t *samples,
                                     size_t sample_count,
                                     size_t *out_written)
{
    APP_RETURN_IF_NULL(samples, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Acquisition module not initialized");
    }

    if ((sample_count == 0U) || (sample_count > APP_MAX_SAMPLE_BLOCK_SIZE)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid sample_count %zu", sample_count);
    }

    uint32_t dropped = 0U;

    portENTER_CRITICAL(&s_acq_mux);
    for (size_t i = 0U; i < sample_count; ++i) {
        if (s_acq.count == APP_RING_BUFFER_CAPACITY) {
            s_acq.tail = (s_acq.tail + 1U) % APP_RING_BUFFER_CAPACITY;
            s_acq.count--;
            dropped++;
        }
        s_acq.ring[s_acq.head] = samples[i];
        s_acq.head = (s_acq.head + 1U) % APP_RING_BUFFER_CAPACITY;
        s_acq.count++;
    }
    s_acq.overrun_count += dropped;
    portEXIT_CRITICAL(&s_acq_mux);

    if (s_acq.data_sem != NULL) {
        (void)xSemaphoreGive(s_acq.data_sem);
    }

    if (out_written != NULL) {
        *out_written = sample_count;
    }

    if (dropped > 0U) {
        return APP_STATUS_ERR_NO_MEMORY;
    }
    return APP_STATUS_OK;
}

app_status_t sensor_acq_pop_samples(int16_t *out_samples,
                                    size_t max_samples,
                                    size_t *out_read)
{
    APP_RETURN_IF_NULL(out_samples, TAG, APP_STATUS_ERR_NULL_PTR);
    APP_RETURN_IF_NULL(out_read, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Acquisition module not initialized");
    }

    if (max_samples == 0U) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "max_samples must be greater than zero");
    }

    size_t to_read = 0U;

    portENTER_CRITICAL(&s_acq_mux);
    to_read = (s_acq.count < max_samples) ? s_acq.count : max_samples;
    for (size_t i = 0U; i < to_read; ++i) {
        out_samples[i] = s_acq.ring[s_acq.tail];
        s_acq.tail = (s_acq.tail + 1U) % APP_RING_BUFFER_CAPACITY;
        s_acq.count--;
    }
    portEXIT_CRITICAL(&s_acq_mux);

    *out_read = to_read;
    return APP_STATUS_OK;
}

app_status_t sensor_acq_wait_for_data(uint32_t timeout_ms)
{
    if (!s_acq.initialized || (s_acq.data_sem == NULL)) {
        return APP_STATUS_ERR_NOT_INITIALIZED;
    }

    size_t available = 0U;
    portENTER_CRITICAL(&s_acq_mux);
    available = s_acq.count;
    portEXIT_CRITICAL(&s_acq_mux);

    if (available > 0U) {
        (void)xSemaphoreTake(s_acq.data_sem, 0);
        return APP_STATUS_OK;
    }

    const TickType_t ticks = (timeout_ms == UINT32_MAX)
                                 ? portMAX_DELAY
                                 : pdMS_TO_TICKS(timeout_ms);
    if (xSemaphoreTake(s_acq.data_sem, ticks) == pdTRUE) {
        return APP_STATUS_OK;
    }
    return APP_STATUS_ERR_BUSY;
}

app_status_t sensor_acq_poll_hardware_burst(size_t sample_count)
{
    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Acquisition module not initialized");
    }

    if ((sample_count == 0U) || (sample_count > ADS7042_MAX_DMA_BURST)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_INVALID_ARG,
                           "Invalid hardware burst size %zu (max=%u)",
                           sample_count,
                           (unsigned)ADS7042_MAX_DMA_BURST);
    }

    if (!s_acq.hw_cfg.enable_hardware_spi) {
        return APP_STATUS_OK;
    }

    if ((s_acq.spi_dev == NULL) || (s_acq.dma_rx_buf == NULL)) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "ADS7042 SPI DMA handles not ready");
    }

    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
    trans.length = sample_count * 16U;
    trans.rxlength = sample_count * 16U;
    trans.rx_buffer = s_acq.dma_rx_buf;

    const esp_err_t err = spi_device_polling_transmit(s_acq.spi_dev, &trans);
    if (err != ESP_OK) {
        portENTER_CRITICAL(&s_acq_mux);
        s_acq.spi_error_count++;
        portEXIT_CRITICAL(&s_acq_mux);
        ESP_LOGE(TAG, "ADS7042 SPI burst failed: %s", esp_err_to_name(err));
        return APP_STATUS_ERR_BUSY;
    }

    for (size_t i = 0U; i < sample_count; ++i) {
        const uint8_t *raw_bytes = (const uint8_t *)&s_acq.dma_rx_buf[i];
        const uint16_t word = (uint16_t)(((uint16_t)raw_bytes[0] << 8U) | (uint16_t)raw_bytes[1]);
        s_acq.decode_scratch[i] = sensor_acq_decode_ads7042_word(word);
    }

    return sensor_acq_push_samples(s_acq.decode_scratch, sample_count, NULL);
}

app_status_t sensor_acq_get_stats(sensor_acq_stats_t *out_stats)
{
    APP_RETURN_IF_NULL(out_stats, TAG, APP_STATUS_ERR_NULL_PTR);

    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Acquisition module not initialized");
    }

    portENTER_CRITICAL(&s_acq_mux);
    out_stats->overrun_count = s_acq.overrun_count;
    out_stats->spi_error_count = s_acq.spi_error_count;
    out_stats->buffered_samples = s_acq.count;
    portEXIT_CRITICAL(&s_acq_mux);

    return APP_STATUS_OK;
}

app_status_t sensor_acq_reset_stats(void)
{
    if (!s_acq.initialized) {
        APP_LOG_ERR_RETURN(TAG, APP_STATUS_ERR_NOT_INITIALIZED,
                           "Acquisition module not initialized");
    }

    portENTER_CRITICAL(&s_acq_mux);
    s_acq.overrun_count = 0U;
    s_acq.spi_error_count = 0U;
    portEXIT_CRITICAL(&s_acq_mux);

    return APP_STATUS_OK;
}