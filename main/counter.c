#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "esp_system.h"
#include "esp_log.h"
#include "driver/pulse_cnt.h"
#include "driver/rmt_tx.h"
#include "driver/rmt_types.h"
#include "driver/rmt_common.h"
#include "driver/rmt_encoder.h"
#include "driver/gpio.h"
#include "counter.h"
#include "main.h"
#include <sys/time.h>

#define TAG "freq"

// RMT symbols per memory block (ESP32-S3 has 48 words per RMT memory block)
#define RMT_SYMBOLS_PER_BLOCK 48

// Spinlock to protect PCNT register access from ISR preemption (pcnt_unit_get_count uses
// portENTER_CRITICAL_SAFE which does not disable interrupts, so we wrap it to disable IRQs)
static portMUX_TYPE pcn_spinlock = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t init_rmt(uint8_t tx_gpio, rmt_channel_handle_t *channel, uint8_t clk_div)
{
    ESP_LOGD(TAG, "%s", __FUNCTION__);

    rmt_tx_channel_config_t tx_channel_config = {
        .gpio_num = tx_gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 80000000 / clk_div,
        .mem_block_symbols = RMT_SYMBOLS_PER_BLOCK,
        .trans_queue_depth = 1,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_channel_config, channel);
    if (err != ESP_OK) {
        return err;
    }
    err = rmt_enable(*channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_enable failed: %s", esp_err_to_name(err));
        rmt_del_channel(*channel);
        *channel = NULL;
        return err;
    }
    return ESP_OK;
}

static int create_rmt_window(rmt_symbol_word_t * items, double sampling_window_seconds, double rmt_period)
{
    ESP_LOGD(TAG, "%s", __FUNCTION__);

    int num_items = 0;

    // enable counter for exactly x seconds:
    int32_t total_duration = (uint32_t)(sampling_window_seconds / rmt_period);
    ESP_LOGD(TAG, "total_duration %f seconds = %d * %g seconds", sampling_window_seconds, total_duration, rmt_period);

    // max duration per item is 2^15-1 = 32767
    while (total_duration > 0)
    {
        uint32_t duration = total_duration > 32767 ? 32767 : total_duration;
        items[num_items].duration0 = duration;
        items[num_items].level0 = 1;
        total_duration -= duration;
        ESP_LOGD(TAG, "duration %d", duration);

        if (total_duration > 0)
        {
            uint32_t duration = total_duration > 32767 ? 32767 : total_duration;
            items[num_items].duration1 = duration;
            items[num_items].level1 = 1;
            total_duration -= duration;
        }
        else
        {
            items[num_items].duration1 = 0;
            items[num_items].level1 = 0;
        }
        ESP_LOGD(TAG, "[%d].level0 %d", num_items, items[num_items].level0);
        ESP_LOGD(TAG, "[%d].duration0 %d", num_items, items[num_items].duration0);
        ESP_LOGD(TAG, "[%d].level1 %d", num_items, items[num_items].level1);
        ESP_LOGD(TAG, "[%d].duration1 %d", num_items, items[num_items].duration1);

        ++num_items;
    }
    ESP_LOGD(TAG, "num_items %d", num_items);
    return num_items;
}

static esp_err_t init_pcnt(uint8_t pulse_gpio, uint8_t ctrl_gpio, pcnt_unit_handle_t *unit, pcnt_channel_handle_t *channel, uint16_t filter_length)
{
    ESP_LOGD(TAG, "%s", __FUNCTION__);

    pcnt_unit_config_t unit_config = {
        .group_id = 0,
        .clk_src = PCNT_CLK_SRC_DEFAULT,
        .low_limit = -32768,
        .high_limit = 32767,
        .flags = {
            .accum_count = true,
        },
    };
    esp_err_t err = pcnt_new_unit(&unit_config, unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_new_unit failed: %s", esp_err_to_name(err));
        return err;
    }

    pcnt_chan_config_t chan_config = {
        .edge_gpio_num = pulse_gpio,
        .level_gpio_num = ctrl_gpio,
    };
    err = pcnt_new_channel(*unit, &chan_config, channel);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_new_channel failed: %s", esp_err_to_name(err));
        return err;
    }

    // count increment on negedge of the pulse (edge) signal, hold on posedge
    err = pcnt_channel_set_edge_action(*channel, PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_channel_set_edge_action failed: %s", esp_err_to_name(err));
        return err;
    }

    // keep current count mode regardless of level signal
    err = pcnt_channel_set_level_action(*channel, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_channel_set_level_action failed: %s", esp_err_to_name(err));
        return err;
    }

    // glitch filter must be set before enabling the unit
    // filter_length is in APB cycles at 80MHz => 12.5 ns per cycle
    uint32_t max_glitch_ns = (uint32_t)filter_length * 25 / 2;
    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = max_glitch_ns,
    };
    err = pcnt_unit_set_glitch_filter(*unit, &filter_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_unit_set_glitch_filter failed: %s", esp_err_to_name(err));
        return err;
    }

    err = pcnt_unit_enable(*unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_unit_enable failed: %s", esp_err_to_name(err));
        return err;
    }

    err = pcnt_unit_start(*unit);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "pcnt_unit_start failed: %s", esp_err_to_name(err));
        return err;
    }

    // set the GPIO back to high-impedance, as pcnt_new_channel sets it as pull-up
    err = gpio_set_pull_mode(pulse_gpio, GPIO_FLOATING);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_set_pull_mode failed: %s", esp_err_to_name(err));
        return err;
    }

    return ESP_OK;
}

uint32_t inline getMillis(void) {
    struct timeval tv = { 0 };
    gettimeofday(&tv, NULL);
    return tv.tv_sec * 1000 + tv.tv_usec / 1000;
}

void frequency_count_task_function(void * pvParameter)
{
    frequency_count_configuration_t configuration;

    assert(pvParameter);
    ESP_LOGI(TAG, "Core ID %d", xPortGetCoreID());

    configuration = *(frequency_count_configuration_t*)pvParameter;
    frequency_count_configuration_t *task_inputs = &configuration;

    ESP_LOGI(TAG, "pcnt_gpio %d, pcnt_unit %d, pcnt_channel %d, rmt_gpio %d, rmt_clk_div %d, sampling_period_seconds %f, sampling_window_seconds %f, filter_length %d",
        task_inputs->pcnt_gpio,
        task_inputs->pcnt_unit,
        task_inputs->pcnt_channel,
        task_inputs->rmt_gpio,
        task_inputs->rmt_clk_div,
        task_inputs->sampling_period_seconds,
        task_inputs->sampling_window_seconds,
        task_inputs->filter_length);

    esp_err_t err = init_rmt(task_inputs->rmt_gpio, &task_inputs->rmt_channel, task_inputs->rmt_clk_div);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_rmt failed: %s", esp_err_to_name(err));
        task_inputs->rmt_channel = NULL;
    }

    err = init_pcnt(task_inputs->pcnt_gpio, task_inputs->rmt_gpio, &task_inputs->pcnt_unit, &task_inputs->pcnt_channel, task_inputs->filter_length);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_pcnt failed: %s", esp_err_to_name(err));
        task_inputs->pcnt_unit = NULL;
        task_inputs->pcnt_channel = NULL;
    }

    // assuming 80MHz APB clock
    const double rmt_period = (double)(task_inputs->rmt_clk_div) / 80000000.0;

    const size_t items_size = sizeof(rmt_symbol_word_t) * RMT_SYMBOLS_PER_BLOCK * task_inputs->rmt_max_blocks;
    rmt_symbol_word_t * rmt_items = malloc(items_size);
    assert(rmt_items);
    memset(rmt_items, 0, items_size);
    int num_rmt_items = create_rmt_window(rmt_items, task_inputs->sampling_window_seconds, rmt_period);
    assert(num_rmt_items <= task_inputs->rmt_max_blocks * RMT_SYMBOLS_PER_BLOCK);

    rmt_encoder_handle_t copy_encoder = NULL;
    rmt_copy_encoder_config_t copy_encoder_config = {};
    err = rmt_new_copy_encoder(&copy_encoder_config, &copy_encoder);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "rmt_new_copy_encoder failed: %s", esp_err_to_name(err));
    }

    TickType_t last_wake_time = xTaskGetTickCount();
    uint32_t frequency_hz;
    int count = 0;
    sensor_data_t sd;

    const rmt_transmit_config_t transmit_config = {
        .loop_count = 0,
        .flags = {
            .eot_level = 0,
            .queue_nonblocking = 0,
        },
    };

    while (1)
    {
        // clear counter
        if (task_inputs->pcnt_unit)
        {
            portENTER_CRITICAL(&pcn_spinlock);
            err = pcnt_unit_clear_count(task_inputs->pcnt_unit);
            portEXIT_CRITICAL(&pcn_spinlock);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "pcnt_unit_clear_count failed: %s", esp_err_to_name(err));
            }
        }

        // start sampling window
        if (task_inputs->rmt_channel && copy_encoder)
        {
            err = rmt_transmit(task_inputs->rmt_channel, copy_encoder, rmt_items, num_rmt_items * sizeof(rmt_symbol_word_t), &transmit_config);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
            }
            else
            {
                err = rmt_tx_wait_all_done(task_inputs->rmt_channel, -1);
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "rmt_tx_wait_all_done failed: %s", esp_err_to_name(err));
                }
            }
        }

        // call wndow-start callback if set
        /*
        if (task_inputs->window_start_callback)
        {
            (task_inputs->window_start_callback)();
        }
        */

        if (task_inputs->pcnt_unit)
        {
            portENTER_CRITICAL(&pcn_spinlock);
            err = pcnt_unit_get_count(task_inputs->pcnt_unit, &count);
            portEXIT_CRITICAL(&pcn_spinlock);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "pcnt_unit_get_count failed: %s", esp_err_to_name(err));
            }
        }

        // TODO: check for overflow?
        //memset(buff, 0, 100);
        /*
        fill = count ;
        fill = (fill < 180) ? fill : 180;
        memset(buff, 35, fill);
        buff[fill] = 0;
        frequency_hz = count / task_inputs->sampling_window_seconds;
*/
        // call the frequency update callback
//        if (task_inputs->frequency_update_callback)
//        {
 //           (task_inputs->frequency_update_callback)(frequency_hz);
//        }

        if (count >0) {
            frequency_hz = count / task_inputs->sampling_window_seconds;
          ESP_LOGI(TAG, "cnt %4d, secs %f, frq %5d Hz", count, task_inputs->sampling_window_seconds, frequency_hz);
          sd.counter = count;
          sd.stamp = getMillis();
          xQueueSend(xQueueRPM, (void *)&sd, 0);
        }
/*
        int delay_time = task_inputs->sampling_period_seconds * 1000 / portTICK_PERIOD_MS;
        if (delay_time > 0)
        {
            vTaskDelayUntil(&last_wake_time, delay_time);
        }
*/
    }

    if (copy_encoder) {
        rmt_del_encoder(copy_encoder);
    }
    if (task_inputs->rmt_channel) {
        rmt_del_channel(task_inputs->rmt_channel);
    }
    if (task_inputs->pcnt_channel) {
        pcnt_del_channel(task_inputs->pcnt_channel);
    }
    if (task_inputs->pcnt_unit) {
        pcnt_del_unit(task_inputs->pcnt_unit);
    }
    free(rmt_items);
    free(task_inputs);  // TODO: avoid this if not dynamically allocated
    vTaskDelete(NULL);
}
