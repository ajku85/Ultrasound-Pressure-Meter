/**
 * @file test_ultrasonic_suite.c
 * @author Andres Guevara
 * @date 2026-11-21
 * @version 2.0.2
 * @brief Complete 4-Stage "Test Until Break It" validation suite:
 *        - Stage 1: DSP, ring-buffer flooding, binary semaphore, headphone safety
 *        - Stage 2: CLI fuzzing, UI encoder stress, battery & NVS persistence
 *        - Stage 3: True Dual-Core (Core 0 vs Core 1) static task mutex contention
 *        - Stage 4: 10,000-cycle accelerated soak test, heap leak & latency audit
 */

#include "test_ultrasonic_suite.h"

#include <math.h>
#include <stdio.h>
#include <string.h>
#include "app_controller.h"
#include "cli_service.h"
#include "config_manager.h"
#include "display_ui.h"
#include "dsp_audio_engine.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sensor_acq.h"

#ifndef M_PI
/** @brief Mathematical constant pi fallback. */
#define M_PI (3.14159265358979323846)
#endif

/** @brief Stack size in bytes for static dual-core stress tasks. */
#define TB_STRESS_TASK_STACK_BYTES  (4096U)

/** @brief Number of concurrent iterations executed per core in Stage 3. */
#define TB_DUALCORE_ITERATIONS      (1500U)

/** @brief Number of accelerated full-system cycles in Stage 4 soak test. */
#define TB_SOAK_TOTAL_CYCLES        (10000U)

static const char *TAG = "testbench";

/**
 * @brief Helper macro for deterministic assertions without aborting mid-suite.
 */
#define TB_ASSERT_TRUE(cond, msg)                                         \
    do {                                                                  \
        if (!(cond)) {                                                    \
            ESP_LOGE(TAG, "FAIL (%s:%d): %s", __func__, __LINE__, (msg)); \
            return false;                                                 \
        }                                                                 \
    } while (0)

/**
 * @brief Shared synchronization context for Stage 3 dual-core contention test.
 */
typedef struct {
    StaticSemaphore_t done_sem_buf;
    SemaphoreHandle_t done_sem;
    volatile uint32_t core0_errors;
    volatile uint32_t core1_errors;
    volatile uint32_t core0_completed;
    volatile uint32_t core1_completed;
} tb_dualcore_ctx_t;

static tb_dualcore_ctx_t s_dc_ctx;
static StackType_t s_dc_core0_stack[TB_STRESS_TASK_STACK_BYTES];
static StaticTask_t s_dc_core0_tcb;
static StackType_t s_dc_core1_stack[TB_STRESS_TASK_STACK_BYTES];
static StaticTask_t s_dc_core1_tcb;

/**
 * @brief Verifies NULL pointer and invalid argument guards across public APIs.
 */
static bool prv_test_null_and_bounds_safety(void)
{
    size_t written = 0U;
    size_t read_cnt = 0U;
    int16_t dummy_buf[8] = {0};
    app_measurement_snapshot_t snap;
    app_config_t cfg;
    display_ui_frame_t frame;
    char resp[CLI_SERVICE_MAX_RESPONSE_LEN];

    TB_ASSERT_TRUE(sensor_acq_init(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "sensor_acq_init(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(sensor_acq_push_samples(NULL, 4U, &written) == APP_STATUS_ERR_NULL_PTR,
                   "sensor_acq_push_samples(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(sensor_acq_pop_samples(NULL, 4U, &read_cnt) == APP_STATUS_ERR_NULL_PTR,
                   "sensor_acq_pop_samples(NULL out) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(sensor_acq_pop_samples(dummy_buf, 4U, NULL) == APP_STATUS_ERR_NULL_PTR,
                   "sensor_acq_pop_samples(NULL read) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(sensor_acq_get_stats(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "sensor_acq_get_stats(NULL) must return ERR_NULL_PTR");

    TB_ASSERT_TRUE(dsp_audio_engine_init(NULL, 100000U, 16000U) == APP_STATUS_ERR_NULL_PTR,
                   "dsp_audio_engine_init(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(dsp_audio_engine_process_block(NULL, 8U, 0U, &snap) == APP_STATUS_ERR_NULL_PTR,
                   "dsp_audio_engine_process_block(NULL samples) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(dsp_audio_engine_process_block(dummy_buf, 8U, 0U, NULL) == APP_STATUS_ERR_NULL_PTR,
                   "dsp_audio_engine_process_block(NULL snap) must return ERR_NULL_PTR");

    TB_ASSERT_TRUE(config_manager_get_defaults(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "config_manager_get_defaults(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(config_manager_get(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "config_manager_get(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(config_manager_set(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "config_manager_set(NULL) must return ERR_NULL_PTR");

    TB_ASSERT_TRUE(display_ui_init(NULL, NULL) == APP_STATUS_ERR_NULL_PTR,
                   "display_ui_init(NULL) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(display_ui_update_measurement(NULL) == APP_STATUS_ERR_NULL_PTR,
                   "display_ui_update_measurement(NULL) must return ERR_NULL_PTR");

    TB_ASSERT_TRUE(cli_service_execute_line(NULL, resp, sizeof(resp), NULL) == APP_STATUS_ERR_NULL_PTR,
                   "cli_service_execute_line(NULL cmd) must return ERR_NULL_PTR");
    TB_ASSERT_TRUE(cli_service_execute_line("status", NULL, sizeof(resp), NULL) == APP_STATUS_ERR_NULL_PTR,
                   "cli_service_execute_line(NULL resp) must return ERR_NULL_PTR");

    (void)cfg;
    (void)frame;
    return true;
}

/**
 * @brief Verifies ADS7042 16-bit word decoding and ring-buffer push/pop/overrun.
 */
static bool prv_test_acq_decode_and_ring_buffer(void)
{
    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0x2000U) == 0,
                   "Mid-scale ADS7042 code must decode to 0");
    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0x3FFCU) == 2047,
                   "Max 12-bit code must decode to +2047");
    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0x0000U) == -2048,
                   "Min 12-bit code must decode to -2048");

    sensor_acq_hw_config_t hw_cfg;
    memset(&hw_cfg, 0, sizeof(hw_cfg));
    hw_cfg.enable_hardware_spi = false;
    hw_cfg.sample_rate_hz = 250000U;
    hw_cfg.spi_clock_hz = 10000000U;

    TB_ASSERT_TRUE(sensor_acq_init(&hw_cfg) == APP_STATUS_OK,
                   "sensor_acq_init in test mode must succeed");

    int16_t block[64];
    for (size_t i = 0U; i < 64U; ++i) {
        block[i] = (int16_t)((int32_t)i - 32);
    }

    size_t written = 0U;
    TB_ASSERT_TRUE(sensor_acq_push_samples(block, 64U, &written) == APP_STATUS_OK,
                   "Pushing 64 samples must succeed");
    TB_ASSERT_TRUE(written == 64U, "All 64 samples must be written");

    int16_t out[64];
    size_t read_cnt = 0U;
    TB_ASSERT_TRUE(sensor_acq_pop_samples(out, 64U, &read_cnt) == APP_STATUS_OK,
                   "Popping 64 samples must succeed");
    TB_ASSERT_TRUE(read_cnt == 64U, "All 64 samples must be read");
    TB_ASSERT_TRUE(memcmp(block, out, sizeof(block)) == 0,
                   "Popped samples must match pushed samples");

    int16_t flood[512];
    memset(flood, 1, sizeof(flood));
    app_status_t ov_status = APP_STATUS_OK;
    for (size_t i = 0U; i < (APP_RING_BUFFER_CAPACITY / 512U) + 2U; ++i) {
        ov_status = sensor_acq_push_samples(flood, 512U, NULL);
    }
    TB_ASSERT_TRUE(ov_status == APP_STATUS_ERR_NO_MEMORY,
                   "Overfilling ring buffer must return APP_STATUS_ERR_NO_MEMORY");

    sensor_acq_stats_t stats;
    memset(&stats, 0, sizeof(stats));
    TB_ASSERT_TRUE(sensor_acq_get_stats(&stats) == APP_STATUS_OK,
                   "sensor_acq_get_stats must succeed");
    TB_ASSERT_TRUE(stats.overrun_count > 0U, "overrun_count must be > 0 after overflow");

    TB_ASSERT_TRUE(sensor_acq_deinit() == APP_STATUS_OK,
                   "sensor_acq_deinit must succeed");
    return true;
}

/**
 * @brief Verifies finite dB math, moving average, hysteresis transitions, and
 *        audible headphone synthesis.
 */
static bool prv_test_dsp_hysteresis_and_audio(void)
{
    app_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    TB_ASSERT_TRUE(config_manager_get_defaults(&cfg) == APP_STATUS_OK,
                   "config_manager_get_defaults must succeed");
    cfg.db_warn_threshold = -20.0f;
    cfg.db_bad_threshold = -10.0f;
    cfg.db_hysteresis = 3.0f;
    cfg.moving_avg_window = 4U;
    cfg.audio_mode = APP_AUDIO_MODE_HETERODYNE;
    cfg.headphone_gain_pct = 60U;

    TB_ASSERT_TRUE(dsp_audio_engine_init(&cfg, 200000U, 16000U) == APP_STATUS_OK,
                   "dsp_audio_engine_init must succeed");

    int16_t silent[128];
    memset(silent, 0, sizeof(silent));
    app_measurement_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    TB_ASSERT_TRUE(dsp_audio_engine_process_block(silent, 128U, 0U, &snap) == APP_STATUS_OK,
                   "Silent block processing must succeed");
    TB_ASSERT_TRUE(snap.valid && app_is_finite_f(snap.filtered_db),
                   "Silent block must produce finite dB");
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_GOOD,
                   "Silent block must start in APP_CONDITION_GOOD");

    int16_t tone[256];
    for (size_t i = 0U; i < 256U; ++i) {
        const double phase = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone[i] = (int16_t)(1600.0 * sin(phase));
    }

    for (size_t step = 0U; step < 5U; ++step) {
        TB_ASSERT_TRUE(dsp_audio_engine_process_block(tone, 256U, 0U, &snap) == APP_STATUS_OK,
                       "Tone block processing must succeed");
    }
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_BAD,
                   "High-level ultrasonic tone must transition condition to APP_CONDITION_BAD");

    int16_t pcm_out[128];
    memset(pcm_out, 0, sizeof(pcm_out));
    app_audio_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    frame.samples = pcm_out;
    frame.capacity_samples = 128U;
    frame.sample_rate_hz = 16000U;

    TB_ASSERT_TRUE(dsp_audio_engine_render_audible_frame(tone, 256U, &frame) == APP_STATUS_OK,
                   "Audible headphone frame synthesis must succeed");
    TB_ASSERT_TRUE(frame.produced_samples == 128U,
                   "Expected 128 audible PCM samples");

    bool non_zero_found = false;
    for (size_t i = 0U; i < frame.produced_samples; ++i) {
        if (pcm_out[i] != 0) {
            non_zero_found = true;
            break;
        }
    }
    TB_ASSERT_TRUE(non_zero_found,
                   "Audible headphone frame must contain non-zero signal when unmuted");

    TB_ASSERT_TRUE(dsp_audio_engine_deinit() == APP_STATUS_OK,
                   "dsp_audio_engine_deinit must succeed");
    return true;
}

/**
 * @brief Stage 1 Stress Test: Bit-masking, binary semaphore signaling, FIFO ring
 *        wrap-around under flood, DC rail saturation, impulsive noise immunity,
 *        hysteresis hold band, and headphone PCM clamping/muting safety.
 */
static bool prv_test_stage1_dsp_audio_and_ring_stress(void)
{
    ESP_LOGI(TAG, "[STAGE 1] Running extreme DSP, ring-buffer, semaphore & audio safety stress...");

    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0xFFFFU) == 2047,
                   "0xFFFF must mask to +2047");
    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0x0003U) == -2048,
                   "0x0003 must mask to -2048");
    TB_ASSERT_TRUE(sensor_acq_decode_ads7042_word(0xE001U) == 0,
                   "0xE001 must mask to mid-scale 0");

    sensor_acq_hw_config_t hw_cfg;
    memset(&hw_cfg, 0, sizeof(hw_cfg));
    hw_cfg.enable_hardware_spi = false;
    hw_cfg.sample_rate_hz = 200000U;
    hw_cfg.spi_clock_hz = 10000000U;
    TB_ASSERT_TRUE(sensor_acq_init(&hw_cfg) == APP_STATUS_OK,
                   "sensor_acq_init for stage 1 must succeed");

    TB_ASSERT_TRUE(sensor_acq_wait_for_data(5U) == APP_STATUS_ERR_BUSY,
                   "wait_for_data must time out (ERR_BUSY) when ring buffer is empty");

    static int16_t seq_block[512];
    for (size_t blk = 0U; blk < 9U; ++blk) {
        for (size_t i = 0U; i < 512U; ++i) {
            seq_block[i] = (int16_t)((blk * 512U) + i);
        }
        (void)sensor_acq_push_samples(seq_block, 512U, NULL);
    }

    TB_ASSERT_TRUE(sensor_acq_wait_for_data(10U) == APP_STATUS_OK,
                   "wait_for_data must return OK after samples pushed");

    sensor_acq_stats_t stats;
    memset(&stats, 0, sizeof(stats));
    TB_ASSERT_TRUE(sensor_acq_get_stats(&stats) == APP_STATUS_OK,
                   "get_stats after flood must succeed");
    TB_ASSERT_TRUE(stats.overrun_count == 512U,
                   "Expected exact overrun_count == 512");
    TB_ASSERT_TRUE(stats.buffered_samples == APP_RING_BUFFER_CAPACITY,
                   "Ring buffer must hold full capacity after flood");

    static int16_t drain_buf[512];
    for (size_t blk = 0U; blk < 8U; ++blk) {
        size_t got = 0U;
        TB_ASSERT_TRUE(sensor_acq_pop_samples(drain_buf, 512U, &got) == APP_STATUS_OK,
                       "Draining flooded ring buffer must succeed");
        TB_ASSERT_TRUE(got == 512U, "Expected 512 samples per drain block");
        for (size_t i = 0U; i < 512U; ++i) {
            const int16_t expected = (int16_t)(512U + (blk * 512U) + i);
            TB_ASSERT_TRUE(drain_buf[i] == expected,
                           "FIFO sample order corrupted across ring wrap-around");
        }
    }
    TB_ASSERT_TRUE(sensor_acq_deinit() == APP_STATUS_OK, "sensor_acq_deinit failed");

    app_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    TB_ASSERT_TRUE(config_manager_get_defaults(&cfg) == APP_STATUS_OK, "get_defaults failed");
    cfg.db_warn_threshold = -24.0f;
    cfg.db_bad_threshold = -10.0f;
    cfg.db_hysteresis = 3.0f;
    cfg.moving_avg_window = 8U;

    TB_ASSERT_TRUE(dsp_audio_engine_init(&cfg, 200000U, 16000U) == APP_STATUS_OK,
                   "dsp_audio_engine_init failed");

    static int16_t extreme_block[APP_MAX_SAMPLE_BLOCK_SIZE];
    app_measurement_snapshot_t snap;
    memset(&snap, 0, sizeof(snap));

    for (size_t i = 0U; i < APP_MAX_SAMPLE_BLOCK_SIZE; ++i) {
        extreme_block[i] = 2047;
    }
    TB_ASSERT_TRUE(dsp_audio_engine_process_block(extreme_block, APP_MAX_SAMPLE_BLOCK_SIZE, 0U, &snap) == APP_STATUS_OK,
                   "Positive DC rail block failed");
    TB_ASSERT_TRUE(snap.valid && app_is_finite_f(snap.filtered_db) && (snap.filtered_db > -0.1f),
                   "+2047 DC saturation must yield finite ~0 dB without integer overflow");

    for (size_t i = 0U; i < APP_MAX_SAMPLE_BLOCK_SIZE; ++i) {
        extreme_block[i] = -2048;
    }
    TB_ASSERT_TRUE(dsp_audio_engine_process_block(extreme_block, APP_MAX_SAMPLE_BLOCK_SIZE, 0U, &snap) == APP_STATUS_OK,
                   "Negative DC rail block failed");
    TB_ASSERT_TRUE(snap.valid && app_is_finite_f(snap.filtered_db) && (snap.condition == APP_CONDITION_BAD),
                   "-2048 DC saturation must yield finite 0 dB and BAD condition");

    TB_ASSERT_TRUE(dsp_audio_engine_reset_state() == APP_STATUS_OK, "reset_state failed");
    memset(extreme_block, 0, sizeof(extreme_block));
    TB_ASSERT_TRUE(dsp_audio_engine_process_block(extreme_block, APP_MAX_SAMPLE_BLOCK_SIZE, 0U, &snap) == APP_STATUS_OK,
                   "Absolute silence block failed");
    TB_ASSERT_TRUE(snap.valid && app_is_finite_f(snap.filtered_db) && (snap.condition == APP_CONDITION_GOOD),
                   "Zero silence must not produce NaN/-Inf");

    TB_ASSERT_TRUE(dsp_audio_engine_reset_state() == APP_STATUS_OK, "reset_state failed");
    static int16_t tone_block[256];

    for (size_t i = 0U; i < 256U; ++i) {
        const double ph = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone_block[i] = (int16_t)(60.0 * sin(ph));
    }
    for (size_t k = 0U; k < 8U; ++k) {
        (void)dsp_audio_engine_process_block(tone_block, 256U, 0U, &snap);
    }
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_GOOD, "Baseline quiet must be GOOD");

    for (size_t i = 0U; i < 256U; ++i) {
        const double ph = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone_block[i] = (int16_t)(1500.0 * sin(ph));
    }
    (void)dsp_audio_engine_process_block(tone_block, 256U, 0U, &snap);
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_GOOD,
                   "Single impulse spike must not cause false WARN/BAD chatter");

    for (size_t k = 0U; k < 8U; ++k) {
        (void)dsp_audio_engine_process_block(tone_block, 256U, 0U, &snap);
    }
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_BAD, "Sustained high signal must enter BAD");

    for (size_t i = 0U; i < 256U; ++i) {
        const double ph = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone_block[i] = (int16_t)(770.0 * sin(ph));
    }
    for (size_t k = 0U; k < 8U; ++k) {
        (void)dsp_audio_engine_process_block(tone_block, 256U, 0U, &snap);
    }
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_BAD,
                   "Hysteresis must hold BAD at -11.5 dB when release threshold is -13.0 dB");

    for (size_t i = 0U; i < 256U; ++i) {
        const double ph = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone_block[i] = (int16_t)(515.0 * sin(ph));
    }
    for (size_t k = 0U; k < 8U; ++k) {
        (void)dsp_audio_engine_process_block(tone_block, 256U, 0U, &snap);
    }
    TB_ASSERT_TRUE(snap.condition == APP_CONDITION_WARN,
                   "Dropping below BAD-hysteresis must transition cleanly to WARN");

    for (size_t i = 0U; i < 256U; ++i) {
        const double ph = (2.0 * M_PI * 40000.0 * (double)i) / 200000.0;
        tone_block[i] = (int16_t)(2047.0 * sin(ph));
    }

    int16_t pcm_out[256];
    app_audio_frame_t aframe;
    memset(&aframe, 0, sizeof(aframe));
    aframe.samples = pcm_out;
    aframe.capacity_samples = 256U;
    aframe.sample_rate_hz = 16000U;

    cfg.audio_mode = APP_AUDIO_MODE_MUTED;
    cfg.headphone_gain_pct = 100U;
    TB_ASSERT_TRUE(dsp_audio_engine_set_config(&cfg) == APP_STATUS_OK, "set_config MUTED failed");
    memset(pcm_out, 0x5A, sizeof(pcm_out));
    TB_ASSERT_TRUE(dsp_audio_engine_render_audible_frame(tone_block, 256U, &aframe) == APP_STATUS_OK,
                   "render MUTED failed");
    for (size_t i = 0U; i < aframe.produced_samples; ++i) {
        TB_ASSERT_TRUE(pcm_out[i] == 0, "MUTED audio leaked non-zero PCM sample");
    }

    const app_audio_mode_t active_modes[2] = {APP_AUDIO_MODE_HETERODYNE, APP_AUDIO_MODE_ENVELOPE};
    for (size_t m = 0U; m < 2U; ++m) {
        cfg.audio_mode = active_modes[m];
        cfg.headphone_gain_pct = 100U;
        TB_ASSERT_TRUE(dsp_audio_engine_set_config(&cfg) == APP_STATUS_OK, "set_config active mode failed");
        TB_ASSERT_TRUE(dsp_audio_engine_render_audible_frame(tone_block, 256U, &aframe) == APP_STATUS_OK,
                       "render active audio mode failed");
        bool has_signal = false;
        for (size_t i = 0U; i < aframe.produced_samples; ++i) {
            TB_ASSERT_TRUE((pcm_out[i] >= -32767) && (pcm_out[i] <= 32767),
                           "Headphone PCM sample exceeded safe int16 range");
            if (pcm_out[i] != 0) {
                has_signal = true;
            }
        }
        TB_ASSERT_TRUE(has_signal, "Active audio mode produced all zeros on full-scale tone");
    }

    TB_ASSERT_TRUE(dsp_audio_engine_deinit() == APP_STATUS_OK, "dsp_audio_engine_deinit failed");
    ESP_LOGI(TAG, "[STAGE 1] PASSED.");
    return true;
}

/**
 * @brief Stage 2 Stress Test: Malformed CLI fuzzing, exhaustive encoder UI
 *        navigation, out-of-range dB display clamping, battery drain telemetry,
 *        privacy log redaction, and NVS persistence across reload.
 */
static bool prv_test_stage2_cli_ui_and_nvs_fuzzing(void)
{
    ESP_LOGI(TAG, "[STAGE 2] Running CLI fuzzing, UI encoder stress, battery & NVS persistence...");

    app_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    TB_ASSERT_TRUE(config_manager_init(&cfg) == APP_STATUS_OK, "config_manager_init failed");
    TB_ASSERT_TRUE(config_manager_factory_reset(&cfg) == APP_STATUS_OK, "factory_reset failed");
    TB_ASSERT_TRUE(dsp_audio_engine_init(&cfg, 200000U, 16000U) == APP_STATUS_OK, "dsp init failed");
    TB_ASSERT_TRUE(display_ui_init(&cfg, NULL) == APP_STATUS_OK, "display_ui_init failed");
    TB_ASSERT_TRUE(cli_service_init() == APP_STATUS_OK, "cli_service_init failed");

    char resp[CLI_SERVICE_MAX_RESPONSE_LEN];
    bool updated = false;

    char overlong_cmd[CLI_SERVICE_MAX_LINE_LEN + 32U];
    memset(overlong_cmd, 'A', sizeof(overlong_cmd) - 1U);
    overlong_cmd[sizeof(overlong_cmd) - 1U] = '\0';
    TB_ASSERT_TRUE(cli_service_execute_line(overlong_cmd, resp, sizeof(resp), &updated) == APP_STATUS_ERR_INVALID_ARG,
                   "Overlong CLI command must be rejected");
    TB_ASSERT_TRUE(!updated, "Overlong CLI command must not mark config updated");

    const char *fuzz_cmds[] = {
        "",
        "   \t\r\n  ",
        "unknown_cmd 123",
        "set_warn",
        "set_warn nan",
        "set_warn inf",
        "set_warn -inf",
        "set_warn 12.3abc",
        "set_warn -500.0",
        "set_warn -5.0",
        "set_bad -30.0",
        "set_cal 150.0",
        "set_gain -1",
        "set_gain 101",
        "set_gain abc",
        "set_audio ultrasonic_raw",
        "set_privacy maybe"
    };

    for (size_t i = 0U; i < (sizeof(fuzz_cmds) / sizeof(fuzz_cmds[0])); ++i) {
        updated = true;
        const app_status_t st = cli_service_execute_line(fuzz_cmds[i], resp, sizeof(resp), &updated);
        TB_ASSERT_TRUE(st == APP_STATUS_ERR_INVALID_ARG,
                       "Malformed fuzz command must return APP_STATUS_ERR_INVALID_ARG");
        TB_ASSERT_TRUE(!updated, "Failed fuzz command must leave out_cfg_updated == false");
    }

    app_config_t post_fuzz;
    memset(&post_fuzz, 0, sizeof(post_fuzz));
    TB_ASSERT_TRUE(config_manager_get(&post_fuzz) == APP_STATUS_OK, "config_manager_get failed");
    TB_ASSERT_TRUE((post_fuzz.headphone_gain_pct == 50U) &&
                   (fabsf(post_fuzz.db_warn_threshold - (-24.0f)) < 0.01f),
                   "Config mutated by rejected fuzz inputs");

    TB_ASSERT_TRUE(display_ui_set_view(APP_UI_VIEW_CONFIG) == APP_STATUS_OK, "set_view CONFIG failed");
    for (size_t step = 0U; step < 300U; ++step) {
        bool cfg_changed = false;
        const app_input_event_t ev = (step % 7U == 0U) ? APP_INPUT_ENC_PRESS :
                                     (step % 3U == 0U) ? APP_INPUT_ENC_CCW :
                                                         APP_INPUT_ENC_CW;
        TB_ASSERT_TRUE(display_ui_handle_input(ev, &cfg_changed) == APP_STATUS_OK,
                       "display_ui_handle_input failed during stress");
    }

    app_config_t ui_cfg;
    memset(&ui_cfg, 0, sizeof(ui_cfg));
    TB_ASSERT_TRUE(display_ui_get_working_config(&ui_cfg) == APP_STATUS_OK, "get_working_config failed");
    TB_ASSERT_TRUE(ui_cfg.db_warn_threshold < (ui_cfg.db_bad_threshold - ui_cfg.db_hysteresis),
                   "UI encoder stress violated warn < bad - hysteresis invariant");

    display_ui_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    TB_ASSERT_TRUE(display_ui_render(true, &frame) == APP_STATUS_OK, "render CONFIG failed");
    TB_ASSERT_TRUE(frame.line_count >= 5U, "CONFIG view must render menu lines");

    TB_ASSERT_TRUE(display_ui_set_view(APP_UI_VIEW_METER) == APP_STATUS_OK, "set_view METER failed");
    app_measurement_snapshot_t ext_snap;
    memset(&ext_snap, 0, sizeof(ext_snap));
    ext_snap.filtered_db = -160.0f;
    ext_snap.peak_db = -155.0f;
    ext_snap.bar_fill_ratio = -2.5f;
    ext_snap.condition = APP_CONDITION_GOOD;
    ext_snap.valid = true;
    TB_ASSERT_TRUE(display_ui_update_measurement(&ext_snap) == APP_STATUS_OK, "update low snap failed");
    TB_ASSERT_TRUE(display_ui_render(true, &frame) == APP_STATUS_OK, "render low snap failed");
    TB_ASSERT_TRUE(frame.filled_segments == 0U, "Negative bar ratio must clamp to 0 segments");

    ext_snap.filtered_db = 40.0f;
    ext_snap.peak_db = 42.0f;
    ext_snap.bar_fill_ratio = 3.8f;
    ext_snap.condition = APP_CONDITION_BAD;
    TB_ASSERT_TRUE(display_ui_update_measurement(&ext_snap) == APP_STATUS_OK, "update high snap failed");
    TB_ASSERT_TRUE(display_ui_render(true, &frame) == APP_STATUS_OK, "render high snap failed");
    TB_ASSERT_TRUE(frame.filled_segments == DISPLAY_UI_BAR_SEGMENTS,
                   "Excess bar ratio must clamp to DISPLAY_UI_BAR_SEGMENTS");

    TB_ASSERT_TRUE(display_ui_set_view(APP_UI_VIEW_DIAGNOSTICS) == APP_STATUS_OK,
                   "set_view DIAGNOSTICS failed");
    const uint32_t batt_levels_mv[] = {4200U, 3750U, 3300U, 2950U};
    for (size_t b = 0U; b < 4U; ++b) {
        display_ui_diag_info_t diag;
        memset(&diag, 0, sizeof(diag));
        diag.ring_buffered_samples = 1024U;
        diag.ring_overrun_count = (uint32_t)(b * 3U);
        diag.spi_error_count = (uint32_t)b;
        diag.battery_mv = batt_levels_mv[b];
        diag.nvs_ready = true;
        diag.audio_active = (batt_levels_mv[b] > 3000U);

        TB_ASSERT_TRUE(display_ui_update_diagnostics(&diag) == APP_STATUS_OK, "update_diagnostics failed");
        TB_ASSERT_TRUE(display_ui_render(true, &frame) == APP_STATUS_OK, "render DIAGNOSTICS failed");
        TB_ASSERT_TRUE(frame.line_count == 3U, "DIAGNOSTICS view must render 3 lines");
        TB_ASSERT_TRUE(strstr(frame.lines[2], "BATT:") != NULL, "Diagnostics line 2 must report BATT");
    }

    TB_ASSERT_TRUE(cli_service_execute_line("set_gain 85", resp, sizeof(resp), &updated) == APP_STATUS_OK,
                   "CLI set_gain 85 failed");
    TB_ASSERT_TRUE(cli_service_execute_line("set_privacy on", resp, sizeof(resp), &updated) == APP_STATUS_OK,
                   "CLI set_privacy on failed");
    TB_ASSERT_TRUE(cli_service_execute_line("status", resp, sizeof(resp), NULL) == APP_STATUS_OK,
                   "CLI status under privacy failed");
    TB_ASSERT_TRUE(strstr(resp, "PRIVACY=REDACTED") != NULL,
                   "Status response must redact thresholds/gain when privacy is ON");
    TB_ASSERT_TRUE(cli_service_execute_line("save", resp, sizeof(resp), NULL) == APP_STATUS_OK,
                   "CLI save to NVS failed");

    (void)cli_service_deinit();
    (void)display_ui_deinit();
    (void)dsp_audio_engine_deinit();
    (void)config_manager_deinit();

    app_config_t reloaded;
    memset(&reloaded, 0, sizeof(reloaded));
    TB_ASSERT_TRUE(config_manager_init(&reloaded) == APP_STATUS_OK,
                   "config_manager_init reload from NVS failed");
    TB_ASSERT_TRUE((reloaded.headphone_gain_pct == 85U) && reloaded.privacy_redact_logs,
                   "Persisted NVS settings (gain=85, privacy=true) did not survive reload");

    TB_ASSERT_TRUE(config_manager_factory_reset(NULL) == APP_STATUS_OK,
                   "config_manager_factory_reset cleanup failed");
    (void)config_manager_deinit();

    ESP_LOGI(TAG, "[STAGE 2] PASSED.");
    return true;
}

/**
 * @brief Core 0 worker task for Stage 3 dual-core contention test.
 */
static void prv_stage3_core0_worker(void *arg)
{
    (void)arg;
    static int16_t acq_blk[128];
    static int16_t pcm_blk[128];

    for (size_t i = 0U; i < 128U; ++i) {
        const float ph = (6.28318531f * 40000.0f * (float)i) / 200000.0f;
        acq_blk[i] = (int16_t)(900.0f * sinf(ph));
    }

    for (uint32_t iter = 0U; iter < TB_DUALCORE_ITERATIONS; ++iter) {
        (void)sensor_acq_push_samples(acq_blk, 128U, NULL);
        if (sensor_acq_wait_for_data(50U) != APP_STATUS_OK) {
            s_dc_ctx.core0_errors++;
        }

        app_audio_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.samples = pcm_blk;
        frame.capacity_samples = 128U;
        frame.sample_rate_hz = 16000U;

        if (app_controller_step(&frame) != APP_STATUS_OK) {
            s_dc_ctx.core0_errors++;
        }

        s_dc_ctx.core0_completed++;
        if ((iter & 0x0FU) == 0U) {
            vTaskDelay(1);
        }
    }

    (void)xSemaphoreGive(s_dc_ctx.done_sem);
    vTaskDelete(NULL);
}

/**
 * @brief Core 1 UI & CLI contention task for Stage 3 dual-core test.
 */
static void prv_stage3_core1_worker(void *arg)
{
    (void)arg;
    char cmd[48];
    char resp[CLI_SERVICE_MAX_RESPONSE_LEN];

    for (uint32_t iter = 0U; iter < TB_DUALCORE_ITERATIONS; ++iter) {
        const uint32_t gain = (iter % 101U);
        (void)snprintf(cmd, sizeof(cmd), "set_gain %lu", (unsigned long)gain);
        if (cli_service_execute_line(cmd, resp, sizeof(resp), NULL) != APP_STATUS_OK) {
            s_dc_ctx.core1_errors++;
        }

        if (cli_service_execute_line("status", resp, sizeof(resp), NULL) != APP_STATUS_OK) {
            s_dc_ctx.core1_errors++;
        }

        app_config_t snap_cfg;
        memset(&snap_cfg, 0, sizeof(snap_cfg));
        if (config_manager_get(&snap_cfg) != APP_STATUS_OK) {
            s_dc_ctx.core1_errors++;
        } else if (snap_cfg.db_warn_threshold >= snap_cfg.db_bad_threshold) {
            /* Torn-read invariant check */
            s_dc_ctx.core1_errors++;
        }

        if (display_ui_handle_input(APP_INPUT_AUX_PRESS, NULL) != APP_STATUS_OK) {
            s_dc_ctx.core1_errors++;
        }

        s_dc_ctx.core1_completed++;
        if ((iter & 0x0FU) == 0U) {
            vTaskDelay(1);
        }
    }

    (void)xSemaphoreGive(s_dc_ctx.done_sem);
    vTaskDelete(NULL);
}

static void prv_tb_noop_render_cb(const display_ui_frame_t *frame, void *user_ctx)
{
    (void)frame;
    (void)user_ctx;
}

/**
 * @brief Stage 3 Stress Test: True dual-core (Core 0 vs Core 1) static task
 *        contention across all mutexes and binary semaphores.
 */
static bool prv_test_stage3_dualcore_mutex_contention(void)
{
    ESP_LOGI(TAG, "[STAGE 3] Running Dual-Core (Core 0 vs Core 1) mutex & semaphore contention...");

    app_controller_config_t ctrl_cfg;
    memset(&ctrl_cfg, 0, sizeof(ctrl_cfg));
    ctrl_cfg.acq_hw_cfg.enable_hardware_spi = false;
    ctrl_cfg.acq_hw_cfg.sample_rate_hz = 200000U;
    ctrl_cfg.acq_hw_cfg.spi_clock_hz = 10000000U;
    ctrl_cfg.ui_cfg.min_refresh_interval_ms = 20U;
    ctrl_cfg.ui_cfg.render_cb = prv_tb_noop_render_cb;
    ctrl_cfg.audio_output_rate_hz = 16000U;
    ctrl_cfg.burst_samples_per_tick = 128U;
    ctrl_cfg.loop_period_ms = 20U;
    ctrl_cfg.enable_worker_task = false; /* Driven explicitly by Core 0 test task */

    TB_ASSERT_TRUE(app_controller_init(&ctrl_cfg) == APP_STATUS_OK,
                   "app_controller_init for Stage 3 failed");

    /* Disable Flash auto-save during 1500-iteration RAM mutex stress to preserve NOR wear */
    app_config_t ram_cfg;
    memset(&ram_cfg, 0, sizeof(ram_cfg));
    TB_ASSERT_TRUE(config_manager_get(&ram_cfg) == APP_STATUS_OK, "config_manager_get failed");
    ram_cfg.auto_save_config = false;
    TB_ASSERT_TRUE(config_manager_set(&ram_cfg) == APP_STATUS_OK, "config_manager_set failed");

    memset(&s_dc_ctx, 0, sizeof(s_dc_ctx));
    s_dc_ctx.done_sem = xSemaphoreCreateCountingStatic(2U, 0U, &s_dc_ctx.done_sem_buf);
    TB_ASSERT_TRUE(s_dc_ctx.done_sem != NULL, "Failed to create static counting semaphore");

    TaskHandle_t t0 = xTaskCreateStaticPinnedToCore(prv_stage3_core0_worker,
                                                    "tb_core0",
                                                    TB_STRESS_TASK_STACK_BYTES,
                                                    NULL,
                                                    5U,
                                                    s_dc_core0_stack,
                                                    &s_dc_core0_tcb,
                                                    0);
    TaskHandle_t t1 = xTaskCreateStaticPinnedToCore(prv_stage3_core1_worker,
                                                    "tb_core1",
                                                    TB_STRESS_TASK_STACK_BYTES,
                                                    NULL,
                                                    4U,
                                                    s_dc_core1_stack,
                                                    &s_dc_core1_tcb,
                                                    1);
    TB_ASSERT_TRUE((t0 != NULL) && (t1 != NULL), "Failed to pin static tasks to Core 0 and Core 1");

    TB_ASSERT_TRUE(xSemaphoreTake(s_dc_ctx.done_sem, pdMS_TO_TICKS(15000U)) == pdTRUE,
                   "Timeout waiting for first dual-core worker");
    TB_ASSERT_TRUE(xSemaphoreTake(s_dc_ctx.done_sem, pdMS_TO_TICKS(15000U)) == pdTRUE,
                   "Timeout waiting for second dual-core worker");

    ESP_LOGI(TAG, "[STAGE 3] Core0=%lu (err=%lu) | Core1=%lu (err=%lu)",
             (unsigned long)s_dc_ctx.core0_completed,
             (unsigned long)s_dc_ctx.core0_errors,
             (unsigned long)s_dc_ctx.core1_completed,
             (unsigned long)s_dc_ctx.core1_errors);

    TB_ASSERT_TRUE((s_dc_ctx.core0_errors == 0U) && (s_dc_ctx.core1_errors == 0U),
                   "Dual-core mutex/semaphore contention produced errors or torn reads");
    TB_ASSERT_TRUE((s_dc_ctx.core0_completed == TB_DUALCORE_ITERATIONS) &&
                   (s_dc_ctx.core1_completed == TB_DUALCORE_ITERATIONS),
                   "Dual-core workers did not complete all iterations");

    TB_ASSERT_TRUE(config_manager_factory_reset(NULL) == APP_STATUS_OK, "factory_reset failed");
    TB_ASSERT_TRUE(app_controller_deinit() == APP_STATUS_OK, "app_controller_deinit failed");

    ESP_LOGI(TAG, "[STAGE 3] PASSED.");
    return true;
}

/**
 * @brief Stage 4 Stress Test: 10,000-cycle accelerated soak test auditing
 *        minimum free heap stability, cycle latency, and remote support telemetry.
 */
static bool prv_test_stage4_accelerated_soak_and_heap_audit(void)
{
    ESP_LOGI(TAG, "[STAGE 4] Running 10,000-cycle accelerated soak test & memory leak audit...");

    app_controller_config_t ctrl_cfg;
    memset(&ctrl_cfg, 0, sizeof(ctrl_cfg));
    ctrl_cfg.acq_hw_cfg.enable_hardware_spi = false;
    ctrl_cfg.acq_hw_cfg.sample_rate_hz = 200000U;
    ctrl_cfg.acq_hw_cfg.spi_clock_hz = 10000000U;
    ctrl_cfg.ui_cfg.min_refresh_interval_ms = 50U;
    ctrl_cfg.ui_cfg.render_cb = prv_tb_noop_render_cb;
    ctrl_cfg.audio_output_rate_hz = 16000U;
    ctrl_cfg.burst_samples_per_tick = 256U;
    ctrl_cfg.loop_period_ms = 10U;
    ctrl_cfg.enable_worker_task = false;

    TB_ASSERT_TRUE(app_controller_init(&ctrl_cfg) == APP_STATUS_OK,
                   "app_controller_init for Stage 4 failed");

    static int16_t soak_samples[256];
    static int16_t soak_pcm[256];
    char report[128];

    const uint32_t heap_min_before = (uint32_t)esp_get_minimum_free_heap_size();
    int64_t max_step_us = 0;
    const float phase_step_f = (6.28318531f * 40000.0f) / 200000.0f;

    for (uint32_t cycle = 0U; cycle < TB_SOAK_TOTAL_CYCLES; ++cycle) {
        const float amp = 80.0f + ((float)(cycle % 20U) * 80.0f);
        for (size_t i = 0U; i < 256U; ++i) {
            const float ph = phase_step_f * (float)i;
            soak_samples[i] = (int16_t)(amp * sinf(ph));
        }

        const int64_t t0 = esp_timer_get_time();
        (void)sensor_acq_push_samples(soak_samples, 256U, NULL);
        TB_ASSERT_TRUE(sensor_acq_wait_for_data(10U) == APP_STATUS_OK,
                       "Binary semaphore missed wake-up during soak test");

        app_audio_frame_t frame;
        memset(&frame, 0, sizeof(frame));
        frame.samples = soak_pcm;
        frame.capacity_samples = 256U;
        frame.sample_rate_hz = 16000U;

        TB_ASSERT_TRUE(app_controller_step(&frame) == APP_STATUS_OK,
                       "app_controller_step failed during soak test");
        const int64_t dt = esp_timer_get_time() - t0;
        if (dt > max_step_us) {
            max_step_us = dt;
        }

        if ((cycle % 2500U) == 0U) {
            TB_ASSERT_TRUE(app_controller_format_support_report(report, sizeof(report)) == APP_STATUS_OK,
                           "Support report formatting failed");
            ESP_LOGI(TAG, "[SOAK %lu/%lu] max_step=%lld us | %s",
                     (unsigned long)cycle,
                     (unsigned long)TB_SOAK_TOTAL_CYCLES,
                     (long long)max_step_us,
                     report);
        }

        if ((cycle & 0x3FU) == 0U) {
            vTaskDelay(1); /* Yield every 64 cycles to feed IDLE0 watchdog */
        }
    }

    const uint32_t heap_min_after = (uint32_t)esp_get_minimum_free_heap_size();
    ESP_LOGI(TAG, "[STAGE 4] Min heap before=%lu B | after=%lu B | worst_cycle=%lld us",
             (unsigned long)heap_min_before,
             (unsigned long)heap_min_after,
             (long long)max_step_us);

    TB_ASSERT_TRUE(heap_min_after == heap_min_before,
                   "Heap leak detected during 10,000-cycle soak test");

    TB_ASSERT_TRUE(app_controller_deinit() == APP_STATUS_OK, "app_controller_deinit failed");
    ESP_LOGI(TAG, "[STAGE 4] PASSED.");
    return true;
}

/**
 * @brief Verifies CRC-32, NVS config persistence, UI bar/menu state, and CLI.
 */
static bool prv_test_config_ui_and_cli(void)
{
    const uint8_t test_bytes[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    const uint32_t crc = config_manager_crc32(test_bytes, sizeof(test_bytes));
    TB_ASSERT_TRUE(crc == 0xCBF43926U,
                   "IEEE 802.3 CRC-32 of '123456789' must equal 0xCBF43926");

    app_config_t cfg;
    memset(&cfg, 0, sizeof(cfg));
    TB_ASSERT_TRUE(config_manager_init(&cfg) == APP_STATUS_OK,
                   "config_manager_init must succeed");
    TB_ASSERT_TRUE(dsp_audio_engine_init(&cfg, 200000U, 16000U) == APP_STATUS_OK,
                   "dsp_audio_engine_init must succeed");
    TB_ASSERT_TRUE(display_ui_init(&cfg, NULL) == APP_STATUS_OK,
                   "display_ui_init must succeed");
    TB_ASSERT_TRUE(cli_service_init() == APP_STATUS_OK,
                   "cli_service_init must succeed");

    display_ui_frame_t frame;
    memset(&frame, 0, sizeof(frame));
    TB_ASSERT_TRUE(display_ui_render(true, &frame) == APP_STATUS_OK,
                   "display_ui_render must succeed");
    TB_ASSERT_TRUE(frame.line_count >= 3U,
                   "Meter screen must populate status, dB readout, and bar lines");

    char resp[CLI_SERVICE_MAX_RESPONSE_LEN];
    bool updated = false;
    TB_ASSERT_TRUE(cli_service_execute_line("set_gain 75", resp, sizeof(resp), &updated) == APP_STATUS_OK,
                   "CLI set_gain 75 must succeed");
    TB_ASSERT_TRUE(updated, "CLI set_gain must flag configuration update");

    app_config_t after_cfg;
    memset(&after_cfg, 0, sizeof(after_cfg));
    TB_ASSERT_TRUE(config_manager_get(&after_cfg) == APP_STATUS_OK,
                   "config_manager_get must succeed");
    TB_ASSERT_TRUE(after_cfg.headphone_gain_pct == 75U,
                   "Headphone gain must be updated to 75%");

    TB_ASSERT_TRUE(config_manager_factory_reset(NULL) == APP_STATUS_OK,
                   "config_manager_factory_reset must succeed");

    (void)cli_service_deinit();
    (void)display_ui_deinit();
    (void)dsp_audio_engine_deinit();
    (void)config_manager_deinit();
    return true;
}

bool test_ultrasonic_run_all(void)
{
    ESP_LOGI(TAG, "Running ultrasonic firmware 4-stage testbench suite...");

    if (!prv_test_null_and_bounds_safety()) {
        return false;
    }
    if (!prv_test_acq_decode_and_ring_buffer()) {
        return false;
    }
    if (!prv_test_dsp_hysteresis_and_audio()) {
        return false;
    }
    if (!prv_test_stage1_dsp_audio_and_ring_stress()) {
        return false;
    }
    if (!prv_test_stage2_cli_ui_and_nvs_fuzzing()) {
        return false;
    }
    if (!prv_test_stage3_dualcore_mutex_contention()) {
        return false;
    }
    if (!prv_test_stage4_accelerated_soak_and_heap_audit()) {
        return false;
    }
    if (!prv_test_config_ui_and_cli()) {
        return false;
    }

    ESP_LOGI(TAG, "ALL 4-STAGE TESTBENCH CHECKS PASSED.");
    return true;
}