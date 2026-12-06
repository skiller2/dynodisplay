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
#include "esp_timer.h"

#define TAG "freq"

// RMT symbols per memory block (ESP32-S3 has 48 words per RMT memory block)
#define RMT_SYMBOLS_PER_BLOCK 48

static portMUX_TYPE pcn_spinlock = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t init_rmt(uint8_t tx_gpio, rmt_channel_handle_t *channel, uint8_t clk_div)
{
    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = tx_gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = 80000000 / clk_div,
        .mem_block_symbols = RMT_SYMBOLS_PER_BLOCK,
        .trans_queue_depth = 1,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, channel);
    if (err != ESP_OK) return err;
    return rmt_enable(*channel);
}

static int create_rmt_window(rmt_symbol_word_t *items, double window_s, double period)
{
    int num_items = 0;
    int32_t total = (int32_t)(window_s / period);
    while (total > 0) {
        uint32_t d = total > 32767 ? 32767 : (uint32_t)total;
        items[num_items].duration0 = d;
        items[num_items].level0 = 1;
        total -= (int32_t)d;
        if (total > 0) {
            d = total > 32767 ? 32767 : (uint32_t)total;
            items[num_items].duration1 = d;
            items[num_items].level1 = 1;
            total -= (int32_t)d;
        } else {
            items[num_items].duration1 = 0;
            items[num_items].level1 = 0;
        }
        num_items++;
    }
    return num_items;
}

static esp_err_t init_pcnt(uint8_t gpio, pcnt_unit_handle_t *unit, pcnt_channel_handle_t *ch, uint16_t filter_len)
{
    pcnt_unit_config_t uc = {
        .group_id = 0,
        .clk_src = PCNT_CLK_SRC_DEFAULT,
        .low_limit = -32768,
        .high_limit = 32767,
        .flags.accum_count = true,
    };
    esp_err_t err = pcnt_new_unit(&uc, unit);
    if (err != ESP_OK) return err;

    pcnt_chan_config_t cc = {
        .edge_gpio_num = gpio,
        .level_gpio_num = GPIO_NUM_NC,
    };
    err = pcnt_new_channel(*unit, &cc, ch);
    if (err != ESP_OK) return err;

    err = pcnt_channel_set_edge_action(*ch, PCNT_CHANNEL_EDGE_ACTION_HOLD, PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK) return err;
    err = pcnt_channel_set_level_action(*ch, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_KEEP);
    if (err != ESP_OK) return err;

    uint32_t max_glitch_ns = (uint32_t)filter_len * 25 / 2;
    pcnt_glitch_filter_config_t fc = { .max_glitch_ns = max_glitch_ns };
    err = pcnt_unit_set_glitch_filter(*unit, &fc);
    if (err != ESP_OK) return err;

    err = pcnt_unit_enable(*unit);
    if (err != ESP_OK) return err;
    return pcnt_unit_start(*unit);
}

uint32_t inline getMillis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void frequency_count_task_function(void *pvParameter)
{
    frequency_count_configuration_t *cfg = pvParameter;
    assert(cfg);

    ESP_LOGI(TAG, "Core ID %d", xPortGetCoreID());

    esp_err_t err = init_rmt(cfg->rmt_gpio, &cfg->rmt_channel, cfg->rmt_clk_div);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_rmt failed: %s", esp_err_to_name(err));
        cfg->rmt_channel = NULL;
    }

    err = init_pcnt(cfg->pcnt_gpio, &cfg->pcnt_unit, &cfg->pcnt_channel, cfg->filter_length);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init_pcnt failed: %s", esp_err_to_name(err));
        cfg->pcnt_unit = NULL;
        cfg->pcnt_channel = NULL;
    }

    const double rmt_period = (double)cfg->rmt_clk_div / 80000000.0;
    const size_t items_size = sizeof(rmt_symbol_word_t) * RMT_SYMBOLS_PER_BLOCK * cfg->rmt_max_blocks;
    rmt_symbol_word_t *rmt_items = malloc(items_size);
    assert(rmt_items);
    memset(rmt_items, 0, items_size);
    int num_items = create_rmt_window(rmt_items, cfg->sampling_window_seconds, rmt_period);
    assert(num_items <= cfg->rmt_max_blocks * RMT_SYMBOLS_PER_BLOCK);

    rmt_encoder_handle_t encoder = NULL;
    rmt_copy_encoder_config_t enc_cfg = {};
    err = rmt_new_copy_encoder(&enc_cfg, &encoder);
    if (err != ESP_OK) ESP_LOGE(TAG, "rmt_new_copy_encoder failed: %s", esp_err_to_name(err));

    const rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = { .eot_level = 0, .queue_nonblocking = 0 },
    };

    TickType_t last_wake = xTaskGetTickCount();
    sensor_data_t sd;

    while (1) {
        if (cfg->pcnt_unit) {
            portENTER_CRITICAL(&pcn_spinlock);
            err = pcnt_unit_clear_count(cfg->pcnt_unit);
            portEXIT_CRITICAL(&pcn_spinlock);
            if (err != ESP_OK) ESP_LOGE(TAG, "clear_count failed: %s", esp_err_to_name(err));
        }

        // hardware-gated sampling window (cycle-accurate RMT timing)
        if (cfg->rmt_channel && encoder) {
            err = rmt_transmit(cfg->rmt_channel, encoder, rmt_items,
                               num_items * sizeof(rmt_symbol_word_t), &tx_cfg);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "rmt_transmit failed: %s", esp_err_to_name(err));
            } else {
                err = rmt_tx_wait_all_done(cfg->rmt_channel, -1);
                if (err != ESP_OK) ESP_LOGE(TAG, "rmt_tx_wait_all_done failed: %s", esp_err_to_name(err));
            }
        }

        int count = 0;
        if (cfg->pcnt_unit) {
            portENTER_CRITICAL(&pcn_spinlock);
            err = pcnt_unit_get_count(cfg->pcnt_unit, &count);
            portEXIT_CRITICAL(&pcn_spinlock);
            if (err != ESP_OK) ESP_LOGE(TAG, "get_count failed: %s", esp_err_to_name(err));
        }

        if (count > 0) {
//            uint32_t freq = (uint32_t)((double)count / cfg->sampling_window_seconds);
//            ESP_LOGI(TAG, "cnt %4d, secs %f, frq %5d Hz", count, cfg->sampling_window_seconds, freq);
            sd.counter = (uint32_t)count;  //contains pulses accumulated during that window.
            sd.stamp = getMillis();
            xQueueSend(xQueueRPM, &sd, 0);
//            if (cfg->frequency_update_callback) cfg->frequency_update_callback((double)freq);
        }

        int delay_ms = (int)(cfg->sampling_period_seconds * 1000.0) -
                       (int)(cfg->sampling_window_seconds * 1000.0);
        if (delay_ms > 0) vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(delay_ms));
    }

    if (encoder) rmt_del_encoder(encoder);
    if (cfg->rmt_channel) rmt_del_channel(cfg->rmt_channel);
    if (cfg->pcnt_channel) pcnt_del_channel(cfg->pcnt_channel);
    if (cfg->pcnt_unit) pcnt_del_unit(cfg->pcnt_unit);
    free(rmt_items);
    vTaskDelete(NULL);
}
