#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <stdbool.h>
#include <stdint.h>
#include <time.h>
#include <sys/time.h>
#include <assert.h>

#include "esp_timer.h"
#include "esp_random.h"
#include "esp_sntp.h"
#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"

#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_touch_cst816s.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"

#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "driver/ledc.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"

#include "lvgl.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "main.h"
#include "counter.h"
#include "main_screen.h"
#include "conf_screen.h"
#include "gauge_screen.h"

/* -------------------------------------------------------
 * Hardware configuration
 * ------------------------------------------------------- */

#define LCD_MOSI_GPIO       38
#define LCD_SCLK_GPIO       39
#define LCD_MISO_GPIO       40

#define LCD_SPI_HOST        SPI2_HOST

#define TOUCH_I2C_NUM       0
#define TOUCH_SDA_GPIO      48
#define TOUCH_SCL_GPIO      47

#define LCD_PIXEL_CLOCK_HZ  (80 * 1000 * 1000)

#define LCD_DC_GPIO         42
#define LCD_RST_GPIO        -1
#define LCD_CS_GPIO         45

#define LCD_CMD_BITS        8
#define LCD_PARAM_BITS      8

#define LCD_H_RES           240
#define LCD_V_RES           320

#define LCD_BACKLIGHT_GPIO  1

/* -------------------------------------------------------
 * UART
 * ------------------------------------------------------- */

#define UART_NUM            UART_NUM_2
#define UART_RX_GPIO        13
#define UART_TX_GPIO        14
#define UART_BUF_SIZE       1024

/* -------------------------------------------------------
 * Backlight PWM
 * ------------------------------------------------------- */

#define LCD_BL_LEDC_TIMER       LEDC_TIMER_0
#define LCD_BL_LEDC_MODE        LEDC_LOW_SPEED_MODE
#define LCD_BL_LEDC_CHANNEL     LEDC_CHANNEL_0
#define LCD_BL_LEDC_DUTY_RES    LEDC_TIMER_10_BIT

#define LCD_BL_LEDC_MAX_DUTY    1023
#define LCD_BL_LEDC_FREQUENCY   10000

/* -------------------------------------------------------
 * LVGL configuration
 * ------------------------------------------------------- */

#define LVGL_TICK_PERIOD_MS       2

#define LVGL_TASK_MAX_DELAY_MS    100
#define LVGL_TASK_MIN_DELAY_MS    1

#define LVGL_TASK_STACK_SIZE      (1024 * 12)
#define LVGL_TASK_PRIORITY        5
#define LVGL_TASK_CORE            1

/*
 * Number of display lines per rendering buffer.
 *
 * 240 * 40 * 2 bytes = 19,200 bytes per buffer.
 *
 * Two buffers = 38,400 bytes.
 */

#define LCD_DRAW_BUFFER_LINES     40

#define LCD_DRAW_BUFFER_SIZE \
    (LCD_H_RES * LCD_DRAW_BUFFER_LINES * 2)

/*
 * SPI queue depth.
 *
 * Two LVGL buffers allow asynchronous rendering
 * while the previous buffer is being transferred.
 */

#define LCD_SPI_QUEUE_DEPTH       4

/* -------------------------------------------------------
 * Frequency queue
 * ------------------------------------------------------- */

#define RPM_QUEUE_LENGTH          2000

/* -------------------------------------------------------
 * Globals
 * ------------------------------------------------------- */

static const char *TAG = "dyno";

static lv_indev_t *indev = NULL;
static lv_display_t *display = NULL;

static SemaphoreHandle_t lvgl_api_mux = NULL;

static esp_timer_handle_t lvgl_tick_timer = NULL;

esp_lcd_panel_handle_t panel_handle = NULL;
esp_lcd_touch_handle_t tp = NULL;

QueueHandle_t xQueueRPM = NULL;

bool display_off = false;

int last_brightness = 80;

time_t last_touch_time = 0;

/* -------------------------------------------------------
 * Display buffers
 * ------------------------------------------------------- */

static uint8_t *draw_buf1 = NULL;
static uint8_t *draw_buf2 = NULL;

/* -------------------------------------------------------
 * LVGL locking
 * ------------------------------------------------------- */

bool lvgl_lock(int timeout_ms)
{
    if (!lvgl_api_mux)
        return false;

    TickType_t timeout_ticks;

    if (timeout_ms < 0)
    {
        timeout_ticks = portMAX_DELAY;
    }
    else
    {
        timeout_ticks = pdMS_TO_TICKS(timeout_ms);

        if (timeout_ms > 0 && timeout_ticks == 0)
            timeout_ticks = 1;
    }

    return xSemaphoreTakeRecursive(
        lvgl_api_mux,
        timeout_ticks
    ) == pdTRUE;
}

void lvgl_unlock(void)
{
    if (lvgl_api_mux)
    {
        xSemaphoreGiveRecursive(lvgl_api_mux);
    }
}

/* -------------------------------------------------------
 * SPI transfer complete callback
 * ------------------------------------------------------- */

static bool lcd_flush_ready_cb(
    esp_lcd_panel_io_handle_t panel_io,
    esp_lcd_panel_io_event_data_t *edata,
    void *user_ctx)
{
    (void)panel_io;
    (void)edata;
    (void)user_ctx;

    if (display != NULL)
    {
        lv_display_flush_ready(display);
    }

    return false;
}


/* -------------------------------------------------------
 * LVGL tick callback
 * ------------------------------------------------------- */

static void lvgl_tick_cb(void *arg)
{
    (void)arg;

    lv_tick_inc(LVGL_TICK_PERIOD_MS);
}

/* -------------------------------------------------------
 * LVGL display flush
 * ------------------------------------------------------- */

static void lvgl_flush_cb(
    lv_display_t *disp,
    const lv_area_t *area,
    uint8_t *color_map)
{
    esp_err_t err = esp_lcd_panel_draw_bitmap(
        panel_handle,
        area->x1,
        area->y1,
        area->x2 + 1,
        area->y2 + 1,
        color_map
    );

    /*
     * Normal operation is asynchronous.
     *
     * The SPI completion callback notifies LVGL
     * when the buffer can be reused.
     */

    if (err != ESP_OK)
    {
        ESP_LOGE(
            TAG,
            "LCD flush failed: %s",
            esp_err_to_name(err)
        );

        /*
         * No transfer was queued successfully.
         * Release LVGL's flush state.
         */

        lv_display_flush_ready(disp);
    }
}

/* -------------------------------------------------------
 * Touch callback
 * ------------------------------------------------------- */

static void lvgl_touch_cb(
    lv_indev_t *drv,
    lv_indev_data_t *data)
{
    (void)drv;

    uint16_t touch_x = 0;
    uint16_t touch_y = 0;

    uint8_t touch_count = 0;

    esp_lcd_touch_read_data(tp);

    bool pressed = esp_lcd_touch_get_coordinates(
        tp,
        &touch_x,
        &touch_y,
        NULL,
        &touch_count,
        1
    );

    if (!pressed || touch_count == 0)
    {
        data->state = LV_INDEV_STATE_RELEASED;
        return;
    }

    /*
     * Any touch resets the inactivity timer.
     */

    last_touch_time = time(NULL);

    /*
     * First touch wakes the display.
     *
     * Do not forward this touch to LVGL.
     * This prevents accidental button presses
     * while waking the screen.
     */

    if (display_off)
    {
        display_set_off(false);

        data->state = LV_INDEV_STATE_RELEASED;

        return;
    }

    data->point.x = touch_x;
    data->point.y = touch_y;

    data->state = LV_INDEV_STATE_PRESSED;
}

/* -------------------------------------------------------
 * LVGL display initialization
 * ------------------------------------------------------- */

void lv_port_disp_init(void)
{
    /*
     * Allocate two small DMA-capable buffers.
     *
     * Internal RAM is used instead of PSRAM.
     */

    draw_buf1 = heap_caps_malloc(
        LCD_DRAW_BUFFER_SIZE,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA
    );

    draw_buf2 = heap_caps_malloc(
        LCD_DRAW_BUFFER_SIZE,
        MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA
    );

    assert(draw_buf1 != NULL);
    assert(draw_buf2 != NULL);

    display = lv_display_create(
        LCD_H_RES,
        LCD_V_RES
    );

    assert(display != NULL);

    lv_display_set_flush_cb(
        display,
        lvgl_flush_cb
    );

    lv_display_set_buffers(
        display,
        draw_buf1,
        draw_buf2,
        LCD_DRAW_BUFFER_SIZE,
        LV_DISPLAY_RENDER_MODE_PARTIAL
    );

    ESP_LOGI(
        TAG,
        "LVGL buffers: %u bytes each",
        (unsigned)LCD_DRAW_BUFFER_SIZE
    );
}

/* -------------------------------------------------------
 * LVGL touch initialization
 * ------------------------------------------------------- */

void lv_port_indev_init(void)
{
    indev = lv_indev_create();

    assert(indev != NULL);

    lv_indev_set_type(
        indev,
        LV_INDEV_TYPE_POINTER
    );

    lv_indev_set_read_cb(
        indev,
        lvgl_touch_cb
    );

    lv_indev_set_user_data(
        indev,
        tp
    );

    lv_indev_set_display(
        indev,
        display
    );
}

/* -------------------------------------------------------
 * LCD initialization
 * ------------------------------------------------------- */

void display_init(void)
{
    ESP_LOGI(TAG, "Initializing SPI bus");

    spi_bus_config_t buscfg = {
        .sclk_io_num = LCD_SCLK_GPIO,
        .mosi_io_num = LCD_MOSI_GPIO,
        .miso_io_num = LCD_MISO_GPIO,

        .quadwp_io_num = -1,
        .quadhd_io_num = -1,

        .max_transfer_sz = LCD_DRAW_BUFFER_SIZE
    };

    ESP_ERROR_CHECK(
        spi_bus_initialize(
            LCD_SPI_HOST,
            &buscfg,
            SPI_DMA_CH_AUTO
        )
    );

    ESP_LOGI(TAG, "Initializing LCD panel IO");

    esp_lcd_panel_io_handle_t io_handle = NULL;

    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = LCD_DC_GPIO,
        .cs_gpio_num = LCD_CS_GPIO,

        .pclk_hz = LCD_PIXEL_CLOCK_HZ,

        .lcd_cmd_bits = LCD_CMD_BITS,
        .lcd_param_bits = LCD_PARAM_BITS,

        .spi_mode = 0,

        .trans_queue_depth = LCD_SPI_QUEUE_DEPTH,

        .on_color_trans_done = lcd_flush_ready_cb,

        /*
         * display is created later, so the
         * callback uses the global display pointer.
         */
        .user_ctx = NULL
    };

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_spi(
            (esp_lcd_spi_bus_handle_t)LCD_SPI_HOST,
            &io_config,
            &io_handle
        )
    );

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = LCD_RST_GPIO,

        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,

        .bits_per_pixel = 16
    };

    ESP_LOGI(TAG, "Initializing ST7789");

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_st7789(
            io_handle,
            &panel_config,
            &panel_handle
        )
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_reset(panel_handle)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_init(panel_handle)
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_mirror(
            panel_handle,
            false,
            false
        )
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_swap_xy(
            panel_handle,
            false
        )
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_invert_color(
            panel_handle,
            true
        )
    );

    ESP_ERROR_CHECK(
        esp_lcd_panel_disp_on_off(
            panel_handle,
            true
        )
    );
}

/* -------------------------------------------------------
 * Touch initialization
 * ------------------------------------------------------- */

void touch_init(void)
{
    ESP_LOGI(TAG, "Initializing I2C bus");

    i2c_master_bus_handle_t i2c_bus_handle = NULL;

    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = TOUCH_I2C_NUM,

        .sda_io_num = TOUCH_SDA_GPIO,
        .scl_io_num = TOUCH_SCL_GPIO,

        .clk_source = I2C_CLK_SRC_DEFAULT,

        .glitch_ignore_cnt = 7,

        .flags.enable_internal_pullup = true
    };

    ESP_ERROR_CHECK(
        i2c_new_master_bus(
            &i2c_bus_config,
            &i2c_bus_handle
        )
    );

    esp_lcd_panel_io_handle_t tp_io_handle = NULL;

    esp_lcd_panel_io_i2c_config_t tp_io_config =
        ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();

    tp_io_config.scl_speed_hz = 400000;

    ESP_ERROR_CHECK(
        esp_lcd_new_panel_io_i2c(
            i2c_bus_handle,
            &tp_io_config,
            &tp_io_handle
        )
    );

    esp_lcd_touch_config_t tp_cfg = {
        /*
         * Preserve the original touch geometry.
         */

        .x_max = LCD_V_RES,
        .y_max = LCD_H_RES,

        .rst_gpio_num = -1,
        .int_gpio_num = -1,

        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0
        }
    };

    ESP_LOGI(TAG, "Initializing CST816S");

    ESP_ERROR_CHECK(
        esp_lcd_touch_new_i2c_cst816s(
            tp_io_handle,
            &tp_cfg,
            &tp
        )
    );
}

/* -------------------------------------------------------
 * Brightness control
 * ------------------------------------------------------- */

void bsp_brightness_set_level(int level)
{
    if (level < 0)
        level = 0;

    if (level > 100)
        level = 100;

    uint32_t duty =
        ((uint32_t)level * LCD_BL_LEDC_MAX_DUTY) /
        100;

    ESP_ERROR_CHECK(
        ledc_set_duty(
            LCD_BL_LEDC_MODE,
            LCD_BL_LEDC_CHANNEL,
            duty
        )
    );

    ESP_ERROR_CHECK(
        ledc_update_duty(
            LCD_BL_LEDC_MODE,
            LCD_BL_LEDC_CHANNEL
        )
    );
}

/* -------------------------------------------------------
 * Backlight initialization
 * ------------------------------------------------------- */

void bsp_brightness_init(void)
{
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LCD_BL_LEDC_MODE,

        .timer_num = LCD_BL_LEDC_TIMER,

        .duty_resolution = LCD_BL_LEDC_DUTY_RES,

        .freq_hz = LCD_BL_LEDC_FREQUENCY,

        .clk_cfg = LEDC_AUTO_CLK
    };

    ESP_ERROR_CHECK(
        ledc_timer_config(&ledc_timer)
    );

    ledc_channel_config_t ledc_channel = {
        .speed_mode = LCD_BL_LEDC_MODE,

        .channel = LCD_BL_LEDC_CHANNEL,

        .timer_sel = LCD_BL_LEDC_TIMER,

        .intr_type = LEDC_INTR_DISABLE,

        .gpio_num = LCD_BACKLIGHT_GPIO,

        .duty = 0,

        .hpoint = 0
    };

    ESP_ERROR_CHECK(
        ledc_channel_config(&ledc_channel)
    );
}

/* -------------------------------------------------------
 * Display power state
 * ------------------------------------------------------- */

void display_set_off(bool off)
{
    if (off == display_off)
        return;

    display_off = off;

    if (off)
    {
        bsp_brightness_set_level(0);
    }
    else
    {
        last_touch_time = time(NULL);

        bsp_brightness_set_level(
            last_brightness
        );
    }
}

/* -------------------------------------------------------
 * Idle timeout
 * ------------------------------------------------------- */

void idle_timer_cb(void *timer)
{
    (void)timer;

    if (display_off)
        return;

    if (idle_timeout_sec <= 0)
        return;

    time_t now = time(NULL);

    if (last_touch_time == 0)
    {
        last_touch_time = now;
        return;
    }

    if ((now - last_touch_time) >= idle_timeout_sec)
    {
        display_set_off(true);
    }
}

/* -------------------------------------------------------
 * LVGL tick timer
 * ------------------------------------------------------- */

void lvgl_tick_timer_init(uint32_t ms)
{
    /*
     * Keep timer period consistent with
     * lv_tick_inc().
     */

    assert(ms == LVGL_TICK_PERIOD_MS);

    esp_timer_create_args_t timer_args = {
        .callback = lvgl_tick_cb,
        .name = "lvgl_tick"
    };

    ESP_ERROR_CHECK(
        esp_timer_create(
            &timer_args,
            &lvgl_tick_timer
        )
    );

    ESP_ERROR_CHECK(
        esp_timer_start_periodic(
            lvgl_tick_timer,
            ms * 1000
        )
    );
}

/* -------------------------------------------------------
 * LVGL task
 * ------------------------------------------------------- */

void task(void *param)
{
    (void)param;

    while (1)
    {
        uint32_t delay_ms =
            LVGL_TASK_MAX_DELAY_MS;

        if (lvgl_lock(-1))
        {
            delay_ms = lv_timer_handler();

            lvgl_unlock();
        }

        if (delay_ms > LVGL_TASK_MAX_DELAY_MS)
        {
            delay_ms = LVGL_TASK_MAX_DELAY_MS;
        }

        if (delay_ms < LVGL_TASK_MIN_DELAY_MS)
        {
            delay_ms = LVGL_TASK_MIN_DELAY_MS;
        }

        TickType_t ticks = pdMS_TO_TICKS(delay_ms);

        if (ticks == 0)
            ticks = 1;

        vTaskDelay(ticks);
    }
}

/* -------------------------------------------------------
 * Frequency callbacks
 * ------------------------------------------------------- */

static void window_start_callback(void)
{
    /*
     * Reserved for future use.
     */
}

static void frequency_callback(double hz)
{
    /*
     * Avoid logging every frequency sample.
     *
     * High-frequency logging can interfere
     * with measurement timing.
     */

    (void)hz;
}

/* -------------------------------------------------------
 * Main
 * ------------------------------------------------------- */

int app_main(void)
{
    ESP_LOGI(TAG, "Starting DynoDisplay");

    /* -----------------------------------------------
     * LVGL mutex
     * ----------------------------------------------- */

    lvgl_api_mux =
        xSemaphoreCreateRecursiveMutex();

    assert(lvgl_api_mux != NULL);

    /* -----------------------------------------------
     * LVGL initialization
     * ----------------------------------------------- */

    lv_init();

    /* -----------------------------------------------
     * Hardware initialization
     * ----------------------------------------------- */

    display_init();

    touch_init();

    lv_port_disp_init();

    lv_port_indev_init();

    lvgl_tick_timer_init(
        LVGL_TICK_PERIOD_MS
    );

    /* -----------------------------------------------
     * Backlight
     * ----------------------------------------------- */

    bsp_brightness_init();

    bsp_brightness_set_level(
        last_brightness
    );

    /* -----------------------------------------------
     * Timezone
     * ----------------------------------------------- */

    setenv("TZ", "UTC-0", 1);

    tzset();

    last_touch_time = time(NULL);

    /* -----------------------------------------------
     * NVS initialization
     * ----------------------------------------------- */

    esp_err_t nvs_err = nvs_flash_init();

    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(
            nvs_flash_erase()
        );

        nvs_err = nvs_flash_init();
    }

    ESP_ERROR_CHECK(nvs_err);

    /* -----------------------------------------------
     * Configuration
     * ----------------------------------------------- */

    conf_screen_init();

    gauge_screen_init();

    /* -----------------------------------------------
     * Main screen
     * ----------------------------------------------- */

    if (lvgl_lock(-1))
    {
        main_screen_init(
            lv_screen_active()
        );

        lvgl_unlock();
    }

    /* -----------------------------------------------
     * RPM queue
     * ----------------------------------------------- */

    xQueueRPM = xQueueCreate(
        RPM_QUEUE_LENGTH,
        sizeof(sensor_data_t)
    );

    assert(xQueueRPM != NULL);

    /* -----------------------------------------------
     * LVGL task
     * ----------------------------------------------- */

    BaseType_t result;

    result = xTaskCreatePinnedToCore(
        task,
        "lvgl_task",
        LVGL_TASK_STACK_SIZE,
        NULL,
        LVGL_TASK_PRIORITY,
        NULL,
        LVGL_TASK_CORE
    );

    assert(result == pdPASS);

    /* -----------------------------------------------
     * Measurement display task
     * ----------------------------------------------- */

    result = xTaskCreate(
        freq_display_task,
        "freq_display_task",
        1024 * 4,
        NULL,
        10,
        NULL
    );

    assert(result == pdPASS);

    /* -----------------------------------------------
     * Frequency counter configuration
     * ----------------------------------------------- */

    frequency_count_configuration_t *config =
        calloc(1, sizeof(*config));

    assert(config != NULL);

    config->pcnt_gpio =
        GPIO_SIGNAL_INPUT;

    config->rmt_gpio =
        GPIO_RMT_GATE;

    config->rmt_clk_div =
        RMT_CLK_DIV;

    config->rmt_max_blocks =
        RMT_MAX_BLOCKS;

    config->sampling_period_seconds =
        SAMPLE_PERIOD;

    config->sampling_window_seconds =
        WINDOW_DURATION;

    config->filter_length =
        FILTER_LENGTH;

    config->window_start_callback =
        window_start_callback;

    config->frequency_update_callback =
        frequency_callback;

    /* -----------------------------------------------
     * Frequency counter task
     * ----------------------------------------------- */

    result = xTaskCreate(
        frequency_count_task_function,
        "frequency_count_task",
        1024 * 8,
        config,
        15,
        NULL
    );

    assert(result == pdPASS);

    ESP_LOGI(TAG, "DynoDisplay initialized");

    return 0;
}