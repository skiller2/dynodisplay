#include <stdint.h>
#include <stdlib.h>
#include <stdbool.h>
#include <math.h>
#include <limits.h>
#include <assert.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "driver/pulse_cnt.h"
#include "driver/gpio.h"

#include "counter.h"
#include "main.h"

#define TAG "freq"

/* =========================================================
 * CONFIGURATION
 * ========================================================= */

#define COUNTER_TASK_STACK          (1024 * 8)
#define COUNTER_TASK_PRIORITY       15

#define COUNTER_HIGH_LIMIT          32767
#define COUNTER_LOW_LIMIT           (-32768)

#define COUNTER_MIN_PERIOD_US       1000ULL
#define COUNTER_MAX_PERIOD_US       1000000ULL

#define COUNTER_MAX_READ_US         1000LL

/*
 * Hardware glitch filter: 1 microsecond.
 *
 * This is a conservative starting point.
 *
 * It does not provide strict 20 us pulse-width
 * qualification.
 */
#define PCNT_FILTER_NS              10000U

/* =========================================================
 * COUNTER STATE
 * ========================================================= */

typedef struct {

    pcnt_unit_handle_t unit;
    pcnt_channel_handle_t channel;

    esp_timer_handle_t timer;

    TaskHandle_t task;

    int32_t previous_count;
    int64_t previous_stamp;

    uint32_t queue_drops;

    uint32_t period_us;
    uint32_t filter_ns;

    bool pcnt_enabled;
    bool pcnt_started;
    uint32_t zero_samples;
} counter_state_t;

static counter_state_t counter_state = {0};

/* =========================================================
 * PCNT INITIALIZATION
 * ========================================================= */

static esp_err_t counter_init_pcnt(
    counter_state_t *state,
    gpio_num_t input_gpio)
{
    esp_err_t err;

    pcnt_unit_config_t unit_config = {
        .low_limit = COUNTER_LOW_LIMIT,
        .high_limit = COUNTER_HIGH_LIMIT,
        .flags.accum_count = true
    };

    err = pcnt_new_unit(
        &unit_config,
        &state->unit
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Encoder signal input.
     *
     * No gate/control GPIO.
     */
    pcnt_chan_config_t channel_config = {
        .edge_gpio_num = input_gpio,
        .level_gpio_num = -1
    };

    err = pcnt_new_channel(
        state->unit,
        &channel_config,
        &state->channel
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Count falling edges only.
     *
     * Rising edge  -> HOLD
     * Falling edge -> INCREASE
     */
    err = pcnt_channel_set_edge_action(
        state->channel,
        PCNT_CHANNEL_EDGE_ACTION_HOLD,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * No level-control input.
     */
    err = pcnt_channel_set_level_action(
        state->channel,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Optional PCNT hardware glitch filter.
     */
    if (state->filter_ns > 0) {

        pcnt_glitch_filter_config_t filter_config = {
            .max_glitch_ns = state->filter_ns
        };

        err = pcnt_unit_set_glitch_filter(
            state->unit,
            &filter_config
        );

        if (err != ESP_OK) {
            return err;
        }
    }

    /*
     * Watch points required for overflow
     * compensation.
     */
    err = pcnt_unit_add_watch_point(
        state->unit,
        COUNTER_HIGH_LIMIT
    );

    if (err != ESP_OK) {
        return err;
    }

    err = pcnt_unit_add_watch_point(
        state->unit,
        COUNTER_LOW_LIMIT
    );

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Enable PCNT.
     */
    err = pcnt_unit_enable(state->unit);

    if (err != ESP_OK) {
        return err;
    }

    state->pcnt_enabled = true;

    /*
     * Clear counter and activate watch points.
     */
    err = pcnt_unit_clear_count(state->unit);

    if (err != ESP_OK) {
        return err;
    }

    /*
     * Start counting immediately.
     */
    err = pcnt_unit_start(state->unit);

    if (err != ESP_OK) {
        return err;
    }

    state->pcnt_started = true;

    return ESP_OK;
}

/* =========================================================
 * PCNT SNAPSHOT
 * ========================================================= */

static esp_err_t counter_get_snapshot(
    counter_state_t *state,
    int32_t *count,
    int64_t *stamp)
{
    int raw_count = 0;

    /*
     * Bracket the PCNT read with timestamps.
     */
    int64_t t1 = esp_timer_get_time();

    esp_err_t err = pcnt_unit_get_count(
        state->unit,
        &raw_count
    );

    int64_t t2 = esp_timer_get_time();

    if (err != ESP_OK) {
        return err;
    }

    int64_t read_us = t2 - t1;

    if (read_us < 0 ||
        read_us > COUNTER_MAX_READ_US) {

        return ESP_ERR_TIMEOUT;
    }

    *count = (int32_t)raw_count;

    /*
     * Approximate timestamp corresponding
     * to the counter read.
     */
    *stamp = t1 + read_us / 2;

    return ESP_OK;
}

/* =========================================================
 * TIMER CALLBACK
 * ========================================================= */

static void counter_timer_callback(void *arg)
{
    counter_state_t *state =
        (counter_state_t *)arg;

    if (state != NULL && state->task != NULL) {

        xTaskNotifyGive(state->task);
    }
}

/* =========================================================
 * TIMER INITIALIZATION
 * ========================================================= */

static esp_err_t counter_init_timer(
    counter_state_t *state)
{
    esp_timer_create_args_t timer_args = {
        .callback = counter_timer_callback,
        .arg = state,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "counter_timer",
        .skip_unhandled_events = true
    };

    esp_err_t err = esp_timer_create(
        &timer_args,
        &state->timer
    );

    if (err != ESP_OK) {
        return err;
    }

    return esp_timer_start_periodic(
        state->timer,
        state->period_us
    );
}

/* =========================================================
 * QUEUE OUTPUT
 * ========================================================= */

#define COUNTER_MAX_ZERO_SAMPLES 10

static void counter_send_sample(
    counter_state_t *state,
    const sensor_data_t *sample)
{
    if (xQueueRPM == NULL) {
        return;
    }

    /*
     * Stop sending after 10 consecutive
     * zero-pulse samples.
     */
    if (sample->counter == 0) {

        if (state->zero_samples >=
            COUNTER_MAX_ZERO_SAMPLES) {
            return;
        }

        state->zero_samples++;

    } else {

        /*
         * Resume immediately when pulses arrive.
         */
        state->zero_samples = 0;
    }

    /*
     * Nonblocking queue send.
     */
    if (xQueueSend(
            xQueueRPM,
            sample,
            0
        ) != pdTRUE) {

        state->queue_drops++;

        if (state->queue_drops % 100 == 1) {

            ESP_LOGW(
                TAG,
                "RPM queue full, drops=%lu",
                (unsigned long)state->queue_drops
            );
        }
    }
}

/* =========================================================
 * SAMPLE ACQUISITION
 * ========================================================= */

static void counter_read_sample(
    counter_state_t *state)
{
    int32_t count = 0;
    int64_t stamp = 0;

    /*
     * Read accumulated hardware pulse count.
     */
    esp_err_t err = counter_get_snapshot(
        state,
        &count,
        &stamp
    );

    if (err != ESP_OK) {

        if (err != ESP_ERR_TIMEOUT) {

            ESP_LOGE(
                TAG,
                "PCNT snapshot failed: %s",
                esp_err_to_name(err)
            );
        }

        return;
    }

    /*
     * Actual elapsed time.
     */
    int64_t delta_us =
        stamp - state->previous_stamp;

    /*
     * Actual pulse difference.
     */
    int64_t delta_count =
        (int64_t)count -
        (int64_t)state->previous_count;

    if (delta_us <= 0) {
        return;
    }

    /*
     * Detect invalid counter changes.
     */
    if (delta_count < 0 ||
        delta_us > UINT32_MAX ||
        delta_count > UINT32_MAX) {

        state->previous_count = count;
        state->previous_stamp = stamp;

        ESP_LOGW(
            TAG,
            "Invalid counter interval"
        );

        return;
    }

    /*
     * Update acquisition references.
     */
    state->previous_count = count;
    state->previous_stamp = stamp;

    /*
     * Prepare sample.
     */
    sensor_data_t sd = {0};

    sd.counter = (uint32_t)delta_count;

    /*
     * Timestamp at the center of the
     * acquisition interval.
     */
    sd.stamp = stamp - delta_us / 2;

    /*
     * Actual acquisition interval.
     */
    sd.window_us = (uint32_t)delta_us;

    /*
     * Send every sample, including zero pulses.
     *
     * This preserves a continuous time history
     * for RPM and acceleration calculations.
     */
    counter_send_sample(
        state,
        &sd
    );
}

/* =========================================================
 * RESOURCE CLEANUP
 * ========================================================= */

static void counter_cleanup(
    counter_state_t *state)
{
    /*
     * Stop and delete timer.
     */
    if (state->timer != NULL) {

        if (esp_timer_is_active(state->timer)) {
            esp_timer_stop(state->timer);
        }

        esp_timer_delete(state->timer);

        state->timer = NULL;
    }

    /*
     * Stop and delete PCNT.
     */
    if (state->unit != NULL) {

        if (state->pcnt_started) {

            pcnt_unit_stop(state->unit);
            state->pcnt_started = false;
        }

        if (state->pcnt_enabled) {

            pcnt_unit_disable(state->unit);
            state->pcnt_enabled = false;
        }

        if (state->channel != NULL) {

            pcnt_del_channel(state->channel);
            state->channel = NULL;
        }

        pcnt_del_unit(state->unit);
        state->unit = NULL;
    }

    state->task = NULL;
}

/* =========================================================
 * COUNTER TASK
 * ========================================================= */

void frequency_count_task_function(void *pvParameter)
{
    frequency_count_configuration_t *cfg =
        (frequency_count_configuration_t *)pvParameter;

    assert(cfg != NULL);

    counter_state_t *state = &counter_state;

    state->task = xTaskGetCurrentTaskHandle();

    /*
     * Convert configured sampling period
     * from seconds to microseconds.
     */
    double period_us =
        cfg->sampling_period_seconds * 1000000.0;

    if (!isfinite(period_us) ||
        period_us < COUNTER_MIN_PERIOD_US ||
        period_us > COUNTER_MAX_PERIOD_US) {

        ESP_LOGE(
            TAG,
            "Invalid sampling period"
        );

        goto fail;
    }

    state->period_us =
        (uint32_t)llround(period_us);

    /*
     * Fixed 1 us hardware filter.
     *
     * FILTER_LENGTH is retained in the
     * configuration structure for compatibility,
     * but is not used here.
     */
    state->filter_ns = PCNT_FILTER_NS;

    /*
     * Initialize and start PCNT.
     */
    esp_err_t err = counter_init_pcnt(
        state,
        (gpio_num_t)cfg->pcnt_gpio
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "PCNT initialization failed: %s",
            esp_err_to_name(err)
        );

        goto fail;
    }

    /*
     * Capture initial count and timestamp.
     */
    err = counter_get_snapshot(
        state,
        &state->previous_count,
        &state->previous_stamp
    );

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Initial PCNT snapshot failed: %s",
            esp_err_to_name(err)
        );

        goto fail;
    }

    /*
     * Start periodic acquisition.
     */
    err = counter_init_timer(state);

    if (err != ESP_OK) {

        ESP_LOGE(
            TAG,
            "Timer initialization failed: %s",
            esp_err_to_name(err)
        );

        goto fail;
    }

    ESP_LOGI(
        TAG,
        "ESP32-S3 continuous PCNT initialized"
    );

    ESP_LOGI(
        TAG,
        "Core: %d",
        xPortGetCoreID()
    );

    ESP_LOGI(
        TAG,
        "Sampling period: %lu us",
        (unsigned long)state->period_us
    );

    ESP_LOGI(
        TAG,
        "PCNT GPIO: %d",
        cfg->pcnt_gpio
    );

    ESP_LOGI(
        TAG,
        "Hardware glitch filter: %lu ns",
        (unsigned long)state->filter_ns
    );

    ESP_LOGI(
        TAG,
        "Immediate pulse counting enabled"
    );

    /*
     * Configuration no longer needed.
     */
    free(cfg);
    cfg = NULL;

    /*
     * Acquisition loop.
     */
    while (true) {

        /*
         * Wait for timer notification.
         */
        ulTaskNotifyTake(
            pdTRUE,
            portMAX_DELAY
        );

        /*
         * Read PCNT and publish sample.
         */
        counter_read_sample(state);
    }

fail:

    counter_cleanup(state);

    free(cfg);

    vTaskDelete(NULL);
}

/* =========================================================
 * PUBLIC INITIALIZATION
 * ========================================================= */

void init_counter(void)
{
    frequency_count_configuration_t *config =
        calloc(1, sizeof(*config));

    if (config == NULL) {

        ESP_LOGE(
            TAG,
            "Cannot allocate counter configuration"
        );

        return;
    }

    /*
     * Existing project configuration.
     */
    config->pcnt_gpio = GPIO_SIGNAL_INPUT;

    config->sampling_period_seconds = SAMPLE_PERIOD;

    config->filter_length = FILTER_LENGTH;

    /*
     * Create acquisition task.
     */
    BaseType_t result = xTaskCreate(
        frequency_count_task_function,
        "frequency_count_task",
        COUNTER_TASK_STACK,
        config,
        COUNTER_TASK_PRIORITY,
        NULL
    );

    if (result != pdPASS) {

        ESP_LOGE(
            TAG,
            "Cannot create counter task"
        );

        free(config);

        return;
    }

    ESP_LOGI(
        TAG,
        "DynoDisplay counter task created"
    );
}