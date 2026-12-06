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
#include <math.h>
#include <stdint.h>
#include <stdlib.h>

#define TAG "freq"

// RMT symbols per memory block (ESP32-S3 has 48 words per RMT memory block)
#define RMT_SYMBOLS_PER_BLOCK 48

static portMUX_TYPE pcn_spinlock = portMUX_INITIALIZER_UNLOCKED;

static esp_err_t init_rmt(
    uint8_t tx_gpio,
    rmt_channel_handle_t *channel,
    uint8_t clk_div)
{
    if (clk_div == 0)
    {
        return ESP_ERR_INVALID_ARG;
    }

    uint32_t resolution_hz =
        80000000UL / clk_div;

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = tx_gpio,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = resolution_hz,
        .mem_block_symbols = RMT_SYMBOLS_PER_BLOCK,
        .trans_queue_depth = 1,
    };

    esp_err_t err =
        rmt_new_tx_channel(&tx_cfg, channel);

    if (err != ESP_OK)
        return err;

    return rmt_enable(*channel);
}

static int create_rmt_window(
    rmt_symbol_word_t *items,
    size_t capacity,
    double window_s,
    uint32_t resolution_hz,
    uint64_t *high_ticks)
{
    if (!items || !high_ticks ||
        capacity == 0 ||
        resolution_hz == 0 ||
        !isfinite(window_s) ||
        window_s <= 0.0)
    {
        return -1;
    }

    double requested_ticks =
        window_s * (double)resolution_hz;

    if (!isfinite(requested_ticks) ||
        requested_ticks < 1.0 ||
        requested_ticks > 4294967295.0)
    {
        return -1;
    }

    uint64_t remaining =
        (uint64_t)llround(requested_ticks);

    *high_ticks = remaining;

    size_t n = 0;

    while (remaining > 0)
    {

        if (n >= capacity)
        {
            return -1;
        }

        uint32_t d0 =
            remaining > 32767 ? 32767 : (uint32_t)remaining;

        remaining -= d0;

        uint32_t d1 = 0;
        uint32_t level1 = 0;

        if (remaining > 0)
        {
            d1 = remaining > 32767
                     ? 32767
                     : (uint32_t)remaining;

            remaining -= d1;
            level1 = 1;
        }
        else
        {
            // Un tick LOW para finalizar la ventana
            d1 = 1;
            level1 = 0;
        }

        items[n].duration0 = d0;
        items[n].level0 = 1;
        items[n].duration1 = d1;
        items[n].level1 = level1;

        n++;
    }

    return (int)n;
}

static esp_err_t init_pcnt(
    uint8_t gpio,
    uint8_t gate_gpio,
    pcnt_unit_handle_t *unit,
    pcnt_channel_handle_t *ch,
    uint16_t filter_len)
{
    pcnt_unit_config_t uc = {
        .group_id = 0,
        .clk_src = PCNT_CLK_SRC_DEFAULT,
        .low_limit = -32768,
        .high_limit = 32767,
        .flags.accum_count = true,
    };

    esp_err_t err = pcnt_new_unit(&uc, unit);
    if (err != ESP_OK)
        return err;

    pcnt_chan_config_t cc = {
        .edge_gpio_num = gpio,
        .level_gpio_num = gate_gpio,
    };

    err = pcnt_new_channel(*unit, &cc, ch);
    if (err != ESP_OK)
        return err;

    // Contar solamente flancos descendentes
    err = pcnt_channel_set_edge_action(
        *ch,
        PCNT_CHANNEL_EDGE_ACTION_HOLD,
        PCNT_CHANNEL_EDGE_ACTION_INCREASE);
    if (err != ESP_OK)
        return err;

    // HIGH = contar, LOW = detener conteo
    err = pcnt_channel_set_level_action(
        *ch,
        PCNT_CHANNEL_LEVEL_ACTION_KEEP,
        PCNT_CHANNEL_LEVEL_ACTION_HOLD);
    if (err != ESP_OK)
        return err;

    if (filter_len > 0)
    {
        uint32_t max_glitch_ns =
            (uint32_t)filter_len * 25 / 2;

        pcnt_glitch_filter_config_t fc = {
            .max_glitch_ns = max_glitch_ns};

        err = pcnt_unit_set_glitch_filter(*unit, &fc);
        if (err != ESP_OK)
            return err;
    }

    err = pcnt_unit_enable(*unit);
    if (err != ESP_OK)
        return err;

    return pcnt_unit_start(*unit);
}

void frequency_count_task_function(void *pvParameter)
{
    frequency_count_configuration_t *cfg = pvParameter;
    assert(cfg);

    ESP_LOGI(TAG, "Core ID %d", xPortGetCoreID());

    esp_err_t err;

    // Inicializar RMT
    err = init_rmt(
        cfg->rmt_gpio,
        &cfg->rmt_channel,
        cfg->rmt_clk_div);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "RMT init failed: %s",
                 esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    // Inicializar PCNT usando RMT como gate
    err = init_pcnt(
        cfg->pcnt_gpio,
        cfg->rmt_gpio,
        &cfg->pcnt_unit,
        &cfg->pcnt_channel,
        cfg->filter_length);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "PCNT init failed: %s",
                 esp_err_to_name(err));
        vTaskDelete(NULL);
        return;
    }

    // Habilitar entrada del GPIO RMT para PCNT
    err = gpio_input_enable((gpio_num_t)cfg->rmt_gpio);

    if (err != ESP_OK)
    {
        ESP_LOGE(TAG, "GPIO input enable failed");
        vTaskDelete(NULL);
        return;
    }

    if (cfg->rmt_clk_div == 0)
    {
        ESP_LOGE(TAG, "Invalid RMT clock divider");
        vTaskDelete(NULL);
        return;
    }

    uint32_t resolution_hz = 80000000UL / cfg->rmt_clk_div;

    if (err != ESP_OK || resolution_hz == 0)
    {
        ESP_LOGE(TAG, "Invalid RMT resolution");
        vTaskDelete(NULL);
        return;
    }

    // Preparar símbolos
    const size_t capacity =
        RMT_SYMBOLS_PER_BLOCK * cfg->rmt_max_blocks;

    rmt_symbol_word_t *rmt_items =
        calloc(capacity, sizeof(rmt_symbol_word_t));

    assert(rmt_items);

    uint64_t high_ticks = 0;

    int num_items = create_rmt_window(
        rmt_items,
        capacity,
        cfg->sampling_window_seconds,
        resolution_hz,
        &high_ticks);

    if (num_items <= 0)
    {
        ESP_LOGE(TAG, "Invalid RMT sampling window");
        free(rmt_items);
        vTaskDelete(NULL);
        return;
    }

    // Duración exacta programada del gate HIGH
    double window_s =
        (double)high_ticks / (double)resolution_hz;

    ESP_LOGI(TAG,
             "Sampling window: %.9f seconds",
             window_s);

    rmt_encoder_handle_t encoder = NULL;

    rmt_copy_encoder_config_t enc_cfg = {};

    ESP_ERROR_CHECK(
        rmt_new_copy_encoder(&enc_cfg, &encoder));

    const rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags = {
            .eot_level = 0,
            .queue_nonblocking = 0},
    };

    const int64_t period_us =
        (int64_t)(cfg->sampling_period_seconds * 1000000.0);

    sensor_data_t sd = {0};

    while (1)
    {

        int64_t cycle_start = esp_timer_get_time();

        // Resetear PCNT mientras gate está LOW
        err = pcnt_unit_clear_count(cfg->pcnt_unit);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "PCNT clear failed");
            vTaskDelay(1);
            continue;
        }

        // Iniciar ventana hardware
        err = rmt_transmit(
            cfg->rmt_channel,
            encoder,
            rmt_items,
            num_items * sizeof(rmt_symbol_word_t),
            &tx_cfg);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "RMT transmit failed");
            vTaskDelay(1);
            continue;
        }

        // Esperar finalización del gate
        err = rmt_tx_wait_all_done(
            cfg->rmt_channel,
            -1);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "RMT wait failed");
            vTaskDelay(1);
            continue;
        }

        // Leer contador ya detenido por gate LOW
        int count = 0;

        err = pcnt_unit_get_count(
            cfg->pcnt_unit,
            &count);

        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "PCNT read failed");
            continue;
        }

        // Registrar muestra
        sd.counter = count > 0 ? (uint32_t)count : 0;

        // Timestamp aproximado del centro de ventana
        int64_t end_us = esp_timer_get_time();

        sd.stamp = end_us -
                   (int64_t)(window_s * 500000.0);

        // Duración efectiva programada
        sd.window_us =
            (uint32_t)llround(window_s * 1000000.0);

        // Enviar incluso cuando RPM = 0, pero solo 10 ceros seguidos
        static int zero_count = 0;

        if (sd.counter == 0)
        {
            if (zero_count >= 10)
            {
                // Ya se enviaron 10 ceros; no enviar mas hasta que vuelva a contar
                int64_t elapsed_us =
                    esp_timer_get_time() - cycle_start;

                int64_t remaining_us =
                    period_us - elapsed_us;

                if (remaining_us > 0)
                {
                    TickType_t ticks =
                        pdMS_TO_TICKS(remaining_us / 1000);

                    if (ticks > 0)
                    {
                        vTaskDelay(ticks);
                    }
                }
                continue;
            }

            zero_count++;
        }
        else
        {
            zero_count = 0;
        }

        if (xQueueSend(xQueueRPM, &sd, 0) != pdTRUE)
        {
            ESP_LOGW(TAG, "RPM queue full");
        }

        // Mantener período aproximado
        int64_t elapsed_us =
            esp_timer_get_time() - cycle_start;

        int64_t remaining_us =
            period_us - elapsed_us;

        if (remaining_us > 0)
        {
            TickType_t ticks =
                pdMS_TO_TICKS(remaining_us / 1000);

            if (ticks > 0)
            {
                vTaskDelay(ticks);
            }
        }
    }
}