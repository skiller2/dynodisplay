#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <time.h>
#include <sys/time.h>

#include "esp_timer.h"
#include "esp_random.h"
#include "esp_sntp.h"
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


#define EXAMPLE_PIN_NUM_MOSI 38
#define EXAMPLE_PIN_NUM_SCLK 39
#define EXAMPLE_PIN_NUM_MISO 40

#define EXAMPLE_SPI_HOST SPI2_HOST

#define EXAMPLE_I2C_NUM 0 // I2C number
#define EXAMPLE_PIN_NUM_I2C_SDA 48
#define EXAMPLE_PIN_NUM_I2C_SCL 47

#define EXAMPLE_LCD_PIXEL_CLOCK_HZ (80 * 1000 * 1000)

#define EXAMPLE_PIN_NUM_LCD_DC 42
#define EXAMPLE_PIN_NUM_LCD_RST -1
#define EXAMPLE_PIN_NUM_LCD_CS 45

#define EXAMPLE_LCD_CMD_BITS 8
#define EXAMPLE_LCD_PARAM_BITS 8

#define EXAMPLE_LCD_H_RES 240
#define EXAMPLE_LCD_V_RES 320

#define EXAMPLE_PIN_NUM_BK_LIGHT 1

#define UART_NUM UART_NUM_2
#define UART_RX_GPIO 13
#define UART_TX_GPIO 14
#define UART_BUF_SIZE 1024

#define LCD_BL_LEDC_TIMER LEDC_TIMER_0
#define LCD_BL_LEDC_MODE LEDC_LOW_SPEED_MODE

#define LCD_BL_LEDC_CHANNEL LEDC_CHANNEL_0
#define LCD_BL_LEDC_DUTY_RES LEDC_TIMER_10_BIT // Set duty resolution to 13 bits
#define LCD_BL_LEDC_DUTY (1024)                // Set duty to 50%. (2 ** 13) * 50% = 4096
#define LCD_BL_LEDC_FREQUENCY (10000)          // Frequency in Hertz. Set frequency at 5 kHz

#define EXAMPLE_LVGL_TICK_PERIOD_MS 2
#define EXAMPLE_LVGL_TASK_MAX_DELAY_MS 500
#define EXAMPLE_LVGL_TASK_MIN_DELAY_MS 1

static const char *TAG = "dyno";
static lv_indev_drv_t indev_drv; // Input device driver (Touch)
static lv_disp_drv_t disp_drv;   /*Descriptor of a display driver*/
static SemaphoreHandle_t lvgl_api_mux = NULL;

esp_lcd_panel_handle_t panel_handle;
esp_lcd_touch_handle_t tp;

QueueHandle_t xQueueRPM;

lv_obj_t *label_brightness;

lv_timer_t *brightness_timer = NULL;
lv_obj_t *cont_scroll;
static lv_style_t style_band;
static bool style_band_init_done = false;
lv_obj_t *label_time;
#define NVS_NAMESPACE "cfg"
#define NVS_KEY_IDLE_TIMEOUT "idle_timeout"
#define NVS_KEY_PINION "pinion"
#define NVS_KEY_RING "ring"
#define NVS_KEY_MOI "moi"
#define DEFAULT_IDLE_TIMEOUT_SEC 30

// drivetrain / decoder constants (from dyna.html reference)
#define RANURAS_DECODER 60.0
#define DIAMETRO_M 0.043

// graph Y ranges
static const lv_coord_t rpm_chart_max = 40000;
static const lv_coord_t torque_chart_max = 20;
static const lv_coord_t pot_chart_max = 60;

static lv_obj_t *chart_rpm;
static lv_obj_t *chart_torque;
static lv_obj_t *chart_pot;
static lv_chart_series_t *ser_rpm;
static lv_chart_series_t *ser_torque;
static lv_chart_series_t *ser_pot;
static lv_obj_t *label_maxvals;

static lv_obj_t *main_screen = NULL;
static lv_obj_t *config_screen = NULL;
static lv_obj_t *idle_roller = NULL;
static int32_t idle_timeout_sec = DEFAULT_IDLE_TIMEOUT_SEC;

static int32_t cfg_pinion = 12;
static int32_t cfg_ring = 48;
static double cfg_moi = 0.0627148;

static lv_obj_t *val_pinion = NULL;
static lv_obj_t *val_ring = NULL;
static lv_obj_t *val_moi = NULL;

static const int32_t idle_values[] = {0, 5, 10, 15, 30, 60, 120, 300, 600, 1800, 3600};
#define IDLE_OPTION_COUNT ((int32_t)(sizeof(idle_values) / sizeof(idle_values[0])))
static bool display_off = false;
static int last_brightness = 80;
static time_t last_touch_time = 0;

// measurement accumulators
static uint32_t sample_count = 0;
static double max_rpm = 0, max_torque = 0, max_pot = 0, max_kph = 0;

static void display_set_off(bool off);
static void config_load(void);
static void config_save_all(void);
static void reset_measurements(void);



bool lvgl_lock(int timeout_ms)
{
    // Convert timeout in milliseconds to FreeRTOS ticks
    // If `timeout_ms` is set to -1, the program will block until the condition is met
    const TickType_t timeout_ticks = (timeout_ms == -1) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);
    return xSemaphoreTakeRecursive(lvgl_api_mux, timeout_ticks) == pdTRUE;
}

void lvgl_unlock(void)
{
    xSemaphoreGiveRecursive(lvgl_api_mux);
}

static bool example_notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io, esp_lcd_panel_io_event_data_t *edata, void *user_ctx)
{
    lv_disp_flush_ready(&disp_drv);
    return false;
}

static void example_increase_lvgl_tick(void *arg)
{
    /* Tell LVGL how many milliseconds has elapsed */
    lv_tick_inc(EXAMPLE_LVGL_TICK_PERIOD_MS);
}

static void example_lvgl_flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map)
{
    int offsetx1 = area->x1;
    int offsetx2 = area->x2;
    int offsety1 = area->y1;
    int offsety2 = area->y2;
    // copy a buffer's content to a specific area of the display

    esp_lcd_panel_draw_bitmap(panel_handle, offsetx1, offsety1, offsetx2 + 1, offsety2 + 1, color_map);
}

static void example_lvgl_touch_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    uint16_t touchpad_x[1] = {0};
    uint16_t touchpad_y[1] = {0};
    uint8_t touchpad_cnt = 0;
    esp_lcd_touch_read_data(tp);
    /* Get coordinates */
    bool touchpad_pressed = esp_lcd_touch_get_coordinates(tp, touchpad_x, touchpad_y, NULL, &touchpad_cnt, 1);

    if (touchpad_pressed && touchpad_cnt > 0)
    {
        last_touch_time = time(NULL);
        if (display_off)
        {
            display_set_off(false);
        }
        data->point.x = touchpad_x[0];
        data->point.y = touchpad_y[0];
        data->state = LV_INDEV_STATE_PRESSED;
    }
    else
    {
        data->state = LV_INDEV_STATE_RELEASED;
    }
}

void lv_port_disp_init(void)
{
    static lv_disp_draw_buf_t draw_buf;
    lv_color_t *buf1 = heap_caps_malloc(EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    assert(buf1);
    lv_color_t *buf2 = heap_caps_malloc(EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES * sizeof(lv_color_t), MALLOC_CAP_SPIRAM);
    assert(buf2);
    lv_disp_draw_buf_init(&draw_buf, buf1, buf2,
                          EXAMPLE_LCD_H_RES * EXAMPLE_LCD_V_RES); /*Initialize the display buffer*/

    /*-----------------------------------
     * Register the display in LVGL
     *----------------------------------*/

    lv_disp_drv_init(&disp_drv); /*Basic initialization*/

    /*Set up the functions to access to your display*/

    /*Set the resolution of the display*/
    disp_drv.hor_res = EXAMPLE_LCD_H_RES;
    disp_drv.ver_res = EXAMPLE_LCD_V_RES;

    /*Used to copy the buffer's content to the display*/
    disp_drv.flush_cb = example_lvgl_flush_cb;

    /*Set a display buffer*/
    disp_drv.draw_buf = &draw_buf;

    /*Required for Example 3)*/
    disp_drv.full_refresh = 1;
    // disp_drv.direct_mode = 1;

    /* Fill a memory array with a color if you have GPU.
     * Note that, in lv_conf.h you can enable GPUs that has built-in support in LVGL.
     * But if you have a different GPU you can use with this callback.*/
    // disp_drv.gpu_fill_cb = gpu_fill;

    /*Finally register the driver*/
    lv_disp_drv_register(&disp_drv);
}

void lv_port_indev_init(void)
{
    lv_indev_drv_init(&indev_drv);
    indev_drv.type = LV_INDEV_TYPE_POINTER;
    // indev_drv.disp = disp;
    indev_drv.read_cb = example_lvgl_touch_cb;
    indev_drv.user_data = tp;

    lv_indev_drv_register(&indev_drv);
}

void display_init(void)
{
    ESP_LOGI(TAG, "SPI BUS init");
    spi_bus_config_t buscfg = {
        .sclk_io_num = EXAMPLE_PIN_NUM_SCLK,
        .mosi_io_num = EXAMPLE_PIN_NUM_MOSI,
        .miso_io_num = EXAMPLE_PIN_NUM_MISO,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = 4000,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(EXAMPLE_SPI_HOST, &buscfg, SPI_DMA_CH_AUTO));
    ESP_LOGI(TAG, "Install panel IO");

    esp_lcd_panel_io_handle_t io_handle = NULL;

    esp_lcd_panel_io_spi_config_t io_config = {
        .dc_gpio_num = EXAMPLE_PIN_NUM_LCD_DC,
        .cs_gpio_num = EXAMPLE_PIN_NUM_LCD_CS,
        .pclk_hz = EXAMPLE_LCD_PIXEL_CLOCK_HZ,
        .lcd_cmd_bits = EXAMPLE_LCD_CMD_BITS,
        .lcd_param_bits = EXAMPLE_LCD_PARAM_BITS,
        .spi_mode = 0,
        .trans_queue_depth = 10,
        .on_color_trans_done = example_notify_lvgl_flush_ready,
    };
    // Attach the LCD to the SPI bus
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_spi((esp_lcd_spi_bus_handle_t)EXAMPLE_SPI_HOST, &io_config, &io_handle));

    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = EXAMPLE_PIN_NUM_LCD_RST,
        .rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB,
        .bits_per_pixel = 16,
    };
    ESP_LOGI(TAG, "Install ST7789 panel driver");
    ESP_ERROR_CHECK(esp_lcd_new_panel_st7789(io_handle, &panel_config, &panel_handle));

    ESP_ERROR_CHECK(esp_lcd_panel_reset(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_mirror(panel_handle, false, false));
    ESP_ERROR_CHECK(esp_lcd_panel_swap_xy(panel_handle, false));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));
    ESP_ERROR_CHECK(esp_lcd_panel_invert_color(panel_handle, true));
}

void touch_init(void)
{
    esp_lcd_panel_io_handle_t tp_io_handle = NULL;

    ESP_LOGI(TAG, "Initialize I2C bus");
    i2c_master_bus_handle_t i2c_bus_handle = NULL;
    i2c_master_bus_config_t i2c_bus_config = {
        .i2c_port = EXAMPLE_I2C_NUM,
        .sda_io_num = EXAMPLE_PIN_NUM_I2C_SDA,
        .scl_io_num = EXAMPLE_PIN_NUM_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_bus_handle));

    ESP_LOGI(TAG, "Initialize touch IO (I2C)");
    esp_lcd_panel_io_i2c_config_t tp_io_config = ESP_LCD_TOUCH_IO_I2C_CST816S_CONFIG();
    tp_io_config.scl_speed_hz = 400000;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_handle, &tp_io_config, &tp_io_handle));

    esp_lcd_touch_config_t tp_cfg = {
        .x_max = EXAMPLE_LCD_V_RES,
        .y_max = EXAMPLE_LCD_H_RES,
        .rst_gpio_num = -1,
        .int_gpio_num = -1,
        .flags = {
            .swap_xy = 0,
            .mirror_x = 0,
            .mirror_y = 0,
        },
    };

    ESP_LOGI(TAG, "Initialize touch controller CST816");
    ESP_ERROR_CHECK(esp_lcd_touch_new_i2c_cst816s(tp_io_handle, &tp_cfg, &tp));
}

void bsp_brightness_set_level(int level)
{
    if (level > 100)
    {
        ESP_LOGE(TAG, "Brightness value out of range");
        return;
    }
    if (level < 0) level = 0;

    uint32_t duty = (level * (LCD_BL_LEDC_DUTY - 1)) / 100;

    ESP_ERROR_CHECK(ledc_set_duty(LCD_BL_LEDC_MODE, LCD_BL_LEDC_CHANNEL, duty));
    ESP_ERROR_CHECK(ledc_update_duty(LCD_BL_LEDC_MODE, LCD_BL_LEDC_CHANNEL));
}

void bsp_brightness_init(void)
{
    gpio_set_direction(EXAMPLE_PIN_NUM_BK_LIGHT, GPIO_MODE_OUTPUT);
    gpio_set_level(EXAMPLE_PIN_NUM_BK_LIGHT, 1);

    // Prepare and then apply the LEDC PWM timer configuration
    ledc_timer_config_t ledc_timer = {
        .speed_mode = LCD_BL_LEDC_MODE,
        .timer_num = LCD_BL_LEDC_TIMER,
        .duty_resolution = LCD_BL_LEDC_DUTY_RES,
        .freq_hz = LCD_BL_LEDC_FREQUENCY, // Set output frequency at 5 kHz
        .clk_cfg = LEDC_AUTO_CLK};
    ESP_ERROR_CHECK(ledc_timer_config(&ledc_timer));

    // Prepare and then apply the LEDC PWM channel configuration
    ledc_channel_config_t ledc_channel = {
        .speed_mode = LCD_BL_LEDC_MODE,
        .channel = LCD_BL_LEDC_CHANNEL,
        .timer_sel = LCD_BL_LEDC_TIMER,
        .intr_type = LEDC_INTR_DISABLE,
        .gpio_num = EXAMPLE_PIN_NUM_BK_LIGHT,
        .duty = 0, // Set duty to 0%
        .hpoint = 0};
    ESP_ERROR_CHECK(ledc_channel_config(&ledc_channel));
}

static void time_update_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    time_t now = time(NULL);
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    if (label_time == NULL) {
        return;
    }
    if (lvgl_lock(10))
    {
        char buf[16];
        strftime(buf, sizeof(buf), "%H:%M:%S", &timeinfo);
        lv_label_set_text(label_time, buf);
        lvgl_unlock();
    }
}

static void clear_display_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        if (cont_scroll != NULL)
        {
            lv_obj_clean(cont_scroll);
        }
        if (chart_rpm != NULL && ser_rpm != NULL)
        {
            lv_chart_set_all_value(chart_rpm, ser_rpm, LV_CHART_POINT_NONE);
        }
        if (chart_torque != NULL && ser_torque != NULL)
        {
            lv_chart_set_all_value(chart_torque, ser_torque, LV_CHART_POINT_NONE);
        }
        if (chart_pot != NULL && ser_pot != NULL)
        {
            lv_chart_set_all_value(chart_pot, ser_pot, LV_CHART_POINT_NONE);
        }
        reset_measurements();
        if (label_maxvals != NULL)
        {
            lv_label_set_text(label_maxvals, "Max: --");
        }
        lvgl_unlock();
    }
}

static void display_set_off(bool off)
{
    if (off == display_off)
    {
        return;
    }
    display_off = off;
    if (off)
    {
        bsp_brightness_set_level(0);
    }
    else
    {
        last_touch_time = time(NULL);
        bsp_brightness_set_level(last_brightness);
    }
}

static void config_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READONLY, &h) == ESP_OK)
    {
        int32_t v = DEFAULT_IDLE_TIMEOUT_SEC;
        if (nvs_get_i32(h, NVS_KEY_IDLE_TIMEOUT, &v) == ESP_OK)
        {
            if (v < 0) v = 0;
            idle_timeout_sec = v;
        }
        int32_t p = cfg_pinion;
        if (nvs_get_i32(h, NVS_KEY_PINION, &p) == ESP_OK && p > 0)
        {
            cfg_pinion = p;
        }
        int32_t c = cfg_ring;
        if (nvs_get_i32(h, NVS_KEY_RING, &c) == ESP_OK && c > 0)
        {
            cfg_ring = c;
        }
        int32_t m = (int32_t)(cfg_moi * 1000000.0);
        if (nvs_get_i32(h, NVS_KEY_MOI, &m) == ESP_OK && m >= 0)
        {
            cfg_moi = (double)m / 1000000.0;
        }
        nvs_close(h);
    }
}

static void config_save_all(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE, NVS_READWRITE, &h) == ESP_OK)
    {
        nvs_set_i32(h, NVS_KEY_IDLE_TIMEOUT, idle_timeout_sec);
        nvs_set_i32(h, NVS_KEY_PINION, cfg_pinion);
        nvs_set_i32(h, NVS_KEY_RING, cfg_ring);
        nvs_set_i32(h, NVS_KEY_MOI, (int32_t)(cfg_moi * 1000000.0));
        nvs_commit(h);
        nvs_close(h);
    }
}

static void reset_measurements(void)
{
    sample_count = 0;
    max_rpm = 0;
    max_torque = 0;
    max_pot = 0;
    max_kph = 0;
}

static void idle_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    if (display_off)
    {
        return;
    }
    if (idle_timeout_sec <= 0)
    {
        return;
    }
    if (last_touch_time == 0)
    {
        last_touch_time = time(NULL);
        return;
    }
    if (time(NULL) - last_touch_time >= idle_timeout_sec)
    {
        display_set_off(true);
    }
}

static void config_back_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        config_load();
        if (main_screen != NULL)
        {
            lv_scr_load(main_screen);
        }
        lvgl_unlock();
    }
}

static void config_update_value_labels(void)
{
    if (val_pinion)
    {
        lv_label_set_text_fmt(val_pinion, "%ld", (long)cfg_pinion);
    }
    if (val_ring)
    {
        lv_label_set_text_fmt(val_ring, "%ld", (long)cfg_ring);
    }
    if (val_moi)
    {
        lv_label_set_text_fmt(val_moi, "%.7f", cfg_moi);
    }
}

// user_data encodes (param * 2 + dir): param 0=pinion,1=ring,2=moi; dir 0=minus,1=plus
static void stepper_cb(lv_event_t *e)
{
    intptr_t code = (intptr_t)lv_event_get_user_data(e);
    int param = (int)(code / 2);
    int dir = (int)(code % 2);
    if (lvgl_lock(-1))
    {
        if (param == 0)
        {
            cfg_pinion += dir ? 1 : -1;
            if (cfg_pinion < 1) cfg_pinion = 1;
            if (cfg_pinion > 100) cfg_pinion = 100;
        }
        else if (param == 1)
        {
            cfg_ring += dir ? 1 : -1;
            if (cfg_ring < 1) cfg_ring = 1;
            if (cfg_ring > 100) cfg_ring = 100;
        }
        else
        {
            cfg_moi += dir ? 0.001 : -0.001;
            if (cfg_moi < 0.0) cfg_moi = 0.0;
            if (cfg_moi > 9.9999) cfg_moi = 9.9999;
        }
        config_update_value_labels();
        lvgl_unlock();
    }
}

static int32_t idle_index_for_value(int32_t value)
{
    int32_t idx = 0;
    int32_t best = INT32_MAX;
    for (int32_t i = 0; i < IDLE_OPTION_COUNT; i++)
    {
        int32_t d = idle_values[i] - value;
        if (d < 0) d = -d;
        if (d < best)
        {
            best = d;
            idx = i;
        }
    }
    return idx;
}

static void config_save_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        int32_t value = idle_timeout_sec;
        if (idle_roller)
        {
            uint32_t idx = lv_roller_get_selected(idle_roller);
            if (idx < IDLE_OPTION_COUNT)
            {
                value = idle_values[idx];
            }
        }
        if (value < 0) value = 0;
        idle_timeout_sec = value;
        config_save_all();
        reset_measurements();
        last_touch_time = time(NULL);
        if (main_screen != NULL)
        {
            lv_scr_load(main_screen);
        }
        lvgl_unlock();
    }
}

static lv_obj_t *create_stepper_row(lv_obj_t *parent, lv_coord_t y, const char *name,
                                    int param, lv_obj_t **out_val)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, name);
    lv_obj_align(lbl, LV_ALIGN_TOP_LEFT, 8, y);

    lv_obj_t *btn_minus = lv_btn_create(parent);
    lv_obj_set_size(btn_minus, 30, 28);
    lv_obj_align(btn_minus, LV_ALIGN_TOP_LEFT, 102, y - 2);
    lv_obj_t *ml = lv_label_create(btn_minus);
    lv_label_set_text(ml, "-");
    lv_obj_center(ml);
    lv_obj_add_event_cb(btn_minus, stepper_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(param * 2 + 0));

    lv_obj_t *val = lv_label_create(parent);
    lv_obj_set_style_text_align(val, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(val, &lv_font_montserrat_12, 0);
    lv_obj_set_width(val, 70);
    lv_obj_align(val, LV_ALIGN_TOP_LEFT, 136, y - 2);

    lv_obj_t *btn_plus = lv_btn_create(parent);
    lv_obj_set_size(btn_plus, 30, 28);
    lv_obj_align(btn_plus, LV_ALIGN_TOP_LEFT, 210, y - 2);
    lv_obj_t *pl = lv_label_create(btn_plus);
    lv_label_set_text(pl, "+");
    lv_obj_center(pl);
    lv_obj_add_event_cb(btn_plus, stepper_cb, LV_EVENT_CLICKED, (void *)(intptr_t)(param * 2 + 1));

    if (out_val)
    {
        *out_val = val;
    }
    return val;
}

static void desc_btn_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        if (config_screen == NULL)
        {
            config_screen = lv_obj_create(NULL);
            lv_obj_set_style_bg_color(config_screen, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(config_screen, LV_OPA_COVER, 0);

            lv_obj_t *title = lv_label_create(config_screen);
            lv_label_set_text(title, "Configuration");
            lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 4);

            lv_obj_t *lbl_idle = lv_label_create(config_screen);
            lv_label_set_text(lbl_idle, "Idle off:");
            lv_obj_align(lbl_idle, LV_ALIGN_TOP_LEFT, 8, 30);

            idle_roller = lv_roller_create(config_screen);
            lv_roller_set_options(idle_roller,
                                  "Never\n5 s\n10 s\n15 s\n30 s\n60 s\n2 min\n5 min\n10 min\n30 min\n60 min",
                                  LV_ROLLER_MODE_NORMAL);
            lv_roller_set_visible_row_count(idle_roller, 3);
            lv_obj_set_width(idle_roller, 110);
            lv_obj_align(idle_roller, LV_ALIGN_TOP_LEFT, 96, 24);

            create_stepper_row(config_screen, 150, "Pinion Teeth", 0, &val_pinion);
            create_stepper_row(config_screen, 192, "Ring Teeth", 1, &val_ring);
            create_stepper_row(config_screen, 234, "MoI", 2, &val_moi);

            lv_obj_t *btn_save = lv_btn_create(config_screen);
            lv_obj_set_size(btn_save, 90, 30);
            lv_obj_align(btn_save, LV_ALIGN_BOTTOM_LEFT, 10, -10);
            lv_obj_t *save_lbl = lv_label_create(btn_save);
            lv_label_set_text(save_lbl, "Save");
            lv_obj_center(save_lbl);
            lv_obj_add_event_cb(btn_save, config_save_cb, LV_EVENT_CLICKED, NULL);

            lv_obj_t *btn_back = lv_btn_create(config_screen);
            lv_obj_set_size(btn_back, 90, 30);
            lv_obj_align(btn_back, LV_ALIGN_BOTTOM_RIGHT, -10, -10);
            lv_obj_t *back_lbl = lv_label_create(btn_back);
            lv_label_set_text(back_lbl, "Back");
            lv_obj_center(back_lbl);
            lv_obj_add_event_cb(btn_back, config_back_cb, LV_EVENT_CLICKED, NULL);

            config_update_value_labels();
        }
        else
        {
            lv_roller_set_selected(idle_roller, idle_index_for_value(idle_timeout_sec), LV_ANIM_OFF);
            config_update_value_labels();
        }
        lv_scr_load(config_screen);
        lvgl_unlock();
    }
}


void uart_init(void)
{
    const uart_config_t uart_config = {
        .baud_rate = 9600,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM, UART_BUF_SIZE * 2, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM, &uart_config));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM, UART_TX_GPIO, UART_RX_GPIO, -1, -1));
}

void lvgl_tick_timer_init(uint32_t ms)
{
    ESP_LOGI(TAG, "Install LVGL tick timer");
    // Tick interface for LVGL (using esp_timer to generate 2ms periodic event)
    const esp_timer_create_args_t lvgl_tick_timer_args = {
        .callback = &example_increase_lvgl_tick,
        .name = "lvgl_tick"};
    esp_timer_handle_t lvgl_tick_timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&lvgl_tick_timer_args, &lvgl_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(lvgl_tick_timer, ms * 1000));
}

void task(void *param)
{
    // ESP_LOGI(TAG, "run");
    while (1)
    {
        uint32_t task_delay_ms = EXAMPLE_LVGL_TASK_MAX_DELAY_MS;
        while (1)
        {
            // Lock the mutex due to the LVGL APIs are not thread-safe
            if (lvgl_lock(-1))
            {
                task_delay_ms = lv_timer_handler();
                // Release the mutex
                lvgl_unlock();
            }
            if (task_delay_ms > EXAMPLE_LVGL_TASK_MAX_DELAY_MS)
            {
                task_delay_ms = EXAMPLE_LVGL_TASK_MAX_DELAY_MS;
            }
            else if (task_delay_ms < EXAMPLE_LVGL_TASK_MIN_DELAY_MS)
            {
                task_delay_ms = EXAMPLE_LVGL_TASK_MIN_DELAY_MS;
            }
            vTaskDelay(pdMS_TO_TICKS(task_delay_ms));
        }
    }
}

void slider_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_VALUE_CHANGED)
    {
        // Get the current slider value
        lv_obj_t *slider = lv_event_get_target(e);
        int value = lv_slider_get_value(slider);
        // printf("Slider value: %d\n", value);

        lv_label_set_text_fmt(label_brightness, "%d %%", value);
        // bsp_lcd_brightness_set(value);
        last_brightness = value;
        if (!display_off)
        {
            bsp_brightness_set_level(value);
        }
        // Prevent the event from bubbling up
        lv_event_stop_bubbling(e);
    }
}

void lvgl_brightness_ui_init(lv_obj_t *parent)
{
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_set_size(obj, lv_pct(90), lv_pct(50));
    lv_obj_align(obj, LV_ALIGN_CENTER, 0, 0); 
    // Create the slider
    lv_obj_t *slider = lv_slider_create(obj);

    // Set the slider orientation to horizontal
    lv_slider_set_range(slider, 1, 100);          
    lv_slider_set_value(slider, 80, LV_ANIM_OFF); 

    // Adjust the slider size and position
    lv_obj_set_size(slider, lv_pct(90), 20);    
    lv_obj_align(slider, LV_ALIGN_CENTER, 0, 0); 

    lv_obj_set_style_pad_top(obj, 20, 0);
    lv_obj_set_style_pad_bottom(obj, 20, 0);
    // lv_obj_set_style_pad_left(parent, 50, 0);
    // lv_obj_set_style_pad_right(parent, 50, 0);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_GESTURE_BUBBLE);
    // Add an event callback (optional)
    lv_obj_add_event_cb(slider, slider_event_cb, LV_EVENT_VALUE_CHANGED, NULL);

    label_brightness = lv_label_create(obj);
    lv_label_set_text(label_brightness, "80%");
    lv_obj_align(label_brightness, LV_ALIGN_TOP_MID, 0, 0);
}

static lv_obj_t *create_graph(lv_obj_t *parent, lv_coord_t y, const char *title,
                              lv_color_t color, lv_coord_t maxv,
                              lv_chart_series_t **out_series)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, title);
    lv_obj_align(lbl, LV_ALIGN_TOP_LEFT, 2, y);

    lv_obj_t *chart = lv_chart_create(parent);
    lv_obj_set_size(chart, 236, 56);
    lv_obj_align(chart, LV_ALIGN_TOP_LEFT, 2, y + 12);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, 40);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, maxv);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_X, 0, 40);
    *out_series = lv_chart_add_series(chart, color, LV_CHART_AXIS_PRIMARY_Y);
    return chart;
}

void lvgl_uart_ui_init(lv_obj_t *parent)
{
    label_time = lv_label_create(parent);
    lv_obj_align(label_time, LV_ALIGN_TOP_RIGHT, -4, 2);
    lv_label_set_text(label_time, "--:--:--");

    lv_obj_t *btn_clear = lv_btn_create(parent);
    lv_obj_set_size(btn_clear, 70, 25);
    lv_obj_align(btn_clear, LV_ALIGN_TOP_LEFT, 2, 2);
    lv_obj_t *btn_label = lv_label_create(btn_clear);
    lv_label_set_text(btn_label, "Clear");
    lv_obj_center(btn_label);
    lv_obj_add_event_cb(btn_clear, clear_display_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_desc = lv_btn_create(parent);
    lv_obj_set_size(btn_desc, 70, 25);
    lv_obj_align(btn_desc, LV_ALIGN_TOP_LEFT, 74, 2);
    lv_obj_set_style_bg_color(btn_desc, lv_color_make(255, 0, 0), 0);
    lv_obj_t *btn_desc_label = lv_label_create(btn_desc);
    lv_label_set_text(btn_desc_label, "DESC");
    lv_obj_center(btn_desc_label);
    lv_obj_add_event_cb(btn_desc, desc_btn_cb, LV_EVENT_CLICKED, NULL);

    chart_rpm = create_graph(parent, 28, "RPM", lv_palette_main(LV_PALETTE_ORANGE), rpm_chart_max, &ser_rpm);
    chart_torque = create_graph(parent, 98, "TORQUE", lv_palette_main(LV_PALETTE_TEAL), torque_chart_max, &ser_torque);
    chart_pot = create_graph(parent, 168, "POWER", lv_palette_main(LV_PALETTE_RED), pot_chart_max, &ser_pot);

    label_maxvals = lv_label_create(parent);
    lv_label_set_text(label_maxvals, "Max: --");
    lv_obj_align(label_maxvals, LV_ALIGN_TOP_LEFT, 2, 238);

    cont_scroll = lv_obj_create(parent);
    lv_obj_set_size(cont_scroll, 236, 66);
    lv_obj_align(cont_scroll, LV_ALIGN_TOP_LEFT, 2, 252);
    lv_obj_set_flex_flow(cont_scroll, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(cont_scroll, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START, LV_FLEX_ALIGN_START);
    lv_obj_set_scroll_dir(cont_scroll, LV_DIR_VER);
    lv_obj_set_scrollbar_mode(cont_scroll, LV_SCROLLBAR_MODE_AUTO);
    lv_obj_clear_flag(cont_scroll, LV_OBJ_FLAG_SCROLL_ELASTIC);
    lv_obj_set_style_pad_row(cont_scroll, 3, 0);
    lv_obj_set_style_pad_all(cont_scroll, 4, 0);

    lv_timer_create(time_update_timer_cb, 1000, NULL);
    lv_timer_create(idle_timer_cb, 1000, NULL);
}

void uart_rx_task(void *arg)
{
    uint8_t data[UART_BUF_SIZE];
    char line[UART_BUF_SIZE];
    size_t line_len = 0;

    while (1)
    {
        int len = uart_read_bytes(UART_NUM, data, UART_BUF_SIZE - 1, pdMS_TO_TICKS(50));
        if (len > 0)
        {
            for (int i = 0; i < len; i++)
            {
                char c = (char)data[i];
                if (c == '\r' || c == '\n')
                {
                    if (line_len > 0)
                    {
                        line[line_len] = '\0';
                        if (lvgl_lock(-1))
                        {
                            if (cont_scroll != NULL)
                            {
                                lv_obj_t *band = lv_obj_create(cont_scroll);
                                lv_obj_set_width(band, LV_PCT(100));
                                lv_obj_set_height(band, LV_SIZE_CONTENT);
                                lv_obj_set_style_bg_opa(band, LV_OPA_COVER, 0);
                                lv_obj_set_style_radius(band, 4, 0);
                                lv_obj_set_style_pad_all(band, 4, 0);

                                uint32_t r = (esp_random() % 156) + 50;
                                uint32_t g = (esp_random() % 156) + 50;
                                uint32_t bcol = (esp_random() % 156) + 50;
                                lv_obj_set_style_bg_color(band, lv_color_make(r, g, bcol), 0);

                                lv_obj_t *lbl = lv_label_create(band);
                                lv_label_set_long_mode(lbl, LV_LABEL_LONG_WRAP);
                                lv_obj_set_width(lbl, LV_PCT(100));
                                lv_label_set_text(lbl, line);

                                lv_obj_scroll_to_view(band, LV_ANIM_ON);
                            }
                            lvgl_unlock();
                        }
                        line_len = 0;
                    }
                }
                else
                {
                    if (line_len < (UART_BUF_SIZE - 1))
                    {
                        line[line_len++] = c;
                    }
                }
            }
        }
    }
}

static void freq_display_task(void *arg)
{
    (void)arg;
    const double PI = 3.14159265358979323846;
    sensor_data_t sd;
    while (1)
    {
        if (xQueueReceive(xQueueRPM, &sd, pdMS_TO_TICKS(200)) == pdTRUE)
        {
            double rpm = (double)sd.counter * (1.0 / WINDOW_DURATION) * 60.0 / RANURAS_DECODER;
            if (rpm < 0) rpm = 0;
            double velang = 2.0 * PI * rpm / 60.0;
            sample_count++;
            double torque = velang / (WINDOW_DURATION * (double)sample_count) * cfg_moi / 1000.0;
            double power = rpm * torque / 7127.0;
            double kph = DIAMETRO_M * PI / 1000.0 * rpm * 60.0;

            if (rpm > max_rpm) max_rpm = rpm;
            if (torque > max_torque) max_torque = torque;
            if (power > max_pot) max_pot = power;
            if (kph > max_kph) max_kph = kph;

            if (lvgl_lock(-1))
            {
                if (chart_rpm && ser_rpm)
                    lv_chart_set_next_value(chart_rpm, ser_rpm,
                        (lv_coord_t)(rpm > rpm_chart_max ? rpm_chart_max : rpm));
                if (chart_torque && ser_torque)
                    lv_chart_set_next_value(chart_torque, ser_torque,
                        (lv_coord_t)(torque > torque_chart_max ? torque_chart_max : torque));
                if (chart_pot && ser_pot)
                    lv_chart_set_next_value(chart_pot, ser_pot,
                        (lv_coord_t)(power > pot_chart_max ? pot_chart_max : power));

                if (label_maxvals)
                {
                    int32_t max_motor_rpm = cfg_pinion > 0 ? (int32_t)(max_rpm * cfg_ring / cfg_pinion) : 0;
                    lv_label_set_text_fmt(label_maxvals,
                        "%drpm %.1fkmh %.2fNm %.2fHP",
                        (int)max_motor_rpm, max_kph, max_torque, max_pot);
                }
                lvgl_unlock();
            }
        }
    }
}

static void window_start_callback(void)
{
  //   ESP_LOGI(TAG, "Begin sampling");
}

static void frequency_callback(double hz)
{
    if (hz >0)
        ESP_LOGI(TAG, "Frequency %f Hz", hz);
}

int app_main(void){
    lvgl_api_mux = xSemaphoreCreateRecursiveMutex();
    lv_init();
    display_init();
    touch_init();
    lv_port_disp_init();
    lv_port_indev_init();
    lvgl_tick_timer_init(EXAMPLE_LVGL_TICK_PERIOD_MS);
    bsp_brightness_init();
    bsp_brightness_set_level(80);
    uart_init();
    setenv("TZ", "UTC-0", 1);
    tzset();

    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES || nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND)
    {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(nvs_err);
    config_load();

    //sntp_setoperatingmode(SNTP_OPMODE_POLL);
    //sntp_setservername(0, "pool.ntp.org");
    //sntp_init();
    if (lvgl_lock(-1))
    {
        main_screen = lv_scr_act();
        lvgl_uart_ui_init(main_screen);
        lvgl_unlock();
    }
    xQueueRPM = xQueueCreate(2000, sizeof(sensor_data_t));

    xTaskCreatePinnedToCore(task, "bsp_lv_port_task", 1024 * 20, NULL, 5, NULL, 1);
    xTaskCreate(uart_rx_task, "uart_rx_task", 1024 * 8, NULL, 10, NULL);
    xTaskCreate(freq_display_task, "freq_display_task", 1024 * 4, NULL, 10, NULL);







    frequency_count_configuration_t * config = calloc(1, sizeof(*config));
    config->pcnt_gpio = GPIO_SIGNAL_INPUT;
    config->rmt_gpio = GPIO_RMT_GATE;
    config->rmt_clk_div = RMT_CLK_DIV;
    config->rmt_max_blocks = RMT_MAX_BLOCKS;
    config->sampling_period_seconds = SAMPLE_PERIOD;
    config->sampling_window_seconds = WINDOW_DURATION;
    config->filter_length = FILTER_LENGTH;
    config->window_start_callback = &window_start_callback;
    config->frequency_update_callback = &frequency_callback;


    // task takes ownership of allocated memory
    // TEMP ISOLATION: frequency task disabled to locate heap corruptor
     xTaskCreate(&frequency_count_task_function, "frequency_count_task", 1024 * 8, config, 15, NULL);















    return  0;
}

