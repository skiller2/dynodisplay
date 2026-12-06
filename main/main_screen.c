#include <time.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#include "lvgl.h"

#include "main.h"
#include "main_screen.h"
#include "conf_screen.h"
#include "gauge_screen.h"

/* -------------------------------------------------------
 * Configuration
 * ------------------------------------------------------- */

#define SCREEN_W 240
#define SCREEN_H 320

#define RANURAS_DECODER 60.0

#define CHART_POINTS 40

#define RPM_CHART_MAX    60000
#define TORQUE_CHART_MAX 100
#define POWER_CHART_MAX  200

#define PI_VALUE 3.14159265358979323846
#define HP_WATTS 745.699872

/* -------------------------------------------------------
 * Colors
 * ------------------------------------------------------- */

#define COLOR_BG       lv_color_hex(0x080D16)
#define COLOR_CARD     lv_color_hex(0x141E2C)
#define COLOR_BUTTON   lv_color_hex(0x263344)
#define COLOR_BORDER   lv_color_hex(0x344458)

#define COLOR_CYAN     lv_color_hex(0x00D9FF)
#define COLOR_GREEN    lv_color_hex(0x00FFAA)
#define COLOR_ORANGE   lv_color_hex(0xFFAA33)
#define COLOR_RED      lv_color_hex(0xFF354A)

#define COLOR_TEXT     lv_color_hex(0xFFFFFF)
#define COLOR_MUTED    lv_color_hex(0x78889A)

/* -------------------------------------------------------
 * Layout
 * ------------------------------------------------------- */

#define HEADER_H 32

#define CHART_X 8
#define CHART_W 224
#define CHART_H 44

#define RPM_Y    38
#define TORQUE_Y 105
#define POWER_Y  172

#define STATS_Y 241
#define STATS_H 72

/* -------------------------------------------------------
 * Globals
 * ------------------------------------------------------- */

static lv_obj_t *main_screen = NULL;

lv_obj_t *label_brightness = NULL;
lv_obj_t *cont_scroll = NULL;
lv_obj_t *label_time = NULL;

static lv_obj_t *chart_rpm = NULL;
static lv_obj_t *chart_torque = NULL;
static lv_obj_t *chart_pot = NULL;

static lv_chart_series_t *ser_rpm = NULL;
static lv_chart_series_t *ser_torque = NULL;
static lv_chart_series_t *ser_pot = NULL;

static lv_obj_t *label_max_col1 = NULL;
static lv_obj_t *label_max_col2 = NULL;

/* -------------------------------------------------------
 * Measurements
 * ------------------------------------------------------- */

static double max_rpm = 0.0;
static double max_torque = 0.0;
static double max_pot = 0.0;
static double max_kph = 0.0;

static double current_rpm = 0.0;

static double previous_velang = 0.0;
static int64_t previous_stamp = 0;
static bool have_previous = false;

/* -------------------------------------------------------
 * UI helpers
 * ------------------------------------------------------- */

static lv_obj_t *create_label(
    lv_obj_t *parent,
    const char *text,
    const lv_font_t *font,
    lv_color_t color)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);

    lv_obj_set_style_text_font(
        label,
        font,
        0
    );

    lv_obj_set_style_text_color(
        label,
        color,
        0
    );

    return label;
}

/* -------------------------------------------------------
 * Button helper
 * ------------------------------------------------------- */

static lv_obj_t *create_button(
    lv_obj_t *parent,
    const char *text,
    int x,
    int y,
    int w,
    int h,
    lv_color_t bg,
    lv_color_t fg)
{
    lv_obj_t *btn = lv_button_create(parent);

    lv_obj_set_pos(btn, x, y);
    lv_obj_set_size(btn, w, h);

    lv_obj_set_style_bg_color(
        btn,
        bg,
        0
    );

    lv_obj_set_style_bg_opa(
        btn,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_radius(
        btn,
        6,
        0
    );

    lv_obj_set_style_border_width(
        btn,
        0,
        0
    );

    lv_obj_set_style_shadow_width(
        btn,
        0,
        0
    );

    lv_obj_set_style_pad_all(
        btn,
        0,
        0
    );

    lv_obj_set_style_bg_opa(
        btn,
        LV_OPA_70,
        LV_STATE_PRESSED
    );

    lv_obj_t *label = create_label(
        btn,
        text,
        &lv_font_montserrat_12,
        fg
    );

    lv_obj_center(label);

    return btn;
}

/* -------------------------------------------------------
 * Card helper
 * ------------------------------------------------------- */

static lv_obj_t *create_card(
    lv_obj_t *parent,
    int x,
    int y,
    int w,
    int h)
{
    lv_obj_t *card = lv_obj_create(parent);

    lv_obj_set_pos(card, x, y);
    lv_obj_set_size(card, w, h);

    lv_obj_set_style_bg_color(
        card,
        COLOR_CARD,
        0
    );

    lv_obj_set_style_bg_opa(
        card,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_radius(
        card,
        8,
        0
    );

    lv_obj_set_style_border_color(
        card,
        COLOR_BORDER,
        0
    );

    lv_obj_set_style_border_width(
        card,
        1,
        0
    );

    lv_obj_set_style_pad_all(
        card,
        0,
        0
    );

    /* LVGL 9.6 */

    lv_obj_set_scrollable(card, false);

    return card;
}

/* -------------------------------------------------------
 * Chart creation
 * ------------------------------------------------------- */

static lv_obj_t *create_graph(
    lv_obj_t *parent,
    int y,
    const char *title,
    const char *unit,
    lv_color_t color,
    int32_t max_value,
    lv_chart_series_t **out_series)
{
    /* Section title */

    lv_obj_t *label = create_label(
        parent,
        title,
        &lv_font_montserrat_12,
        color
    );

    lv_obj_set_pos(
        label,
        CHART_X + 2,
        y
    );

    /* Unit label */

    lv_obj_t *unit_label = create_label(
        parent,
        unit,
        &lv_font_montserrat_12,
        COLOR_MUTED
    );

    lv_obj_align(
        unit_label,
        LV_ALIGN_TOP_RIGHT,
        -10,
        y
    );

    /* Chart */

    lv_obj_t *chart = lv_chart_create(parent);

    lv_obj_set_pos(
        chart,
        CHART_X,
        y + 17
    );

    lv_obj_set_size(
        chart,
        CHART_W,
        CHART_H
    );

    /* Chart appearance */

    lv_obj_set_style_bg_color(
        chart,
        COLOR_CARD,
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_opa(
        chart,
        LV_OPA_COVER,
        LV_PART_MAIN
    );

    lv_obj_set_style_border_color(
        chart,
        COLOR_BORDER,
        LV_PART_MAIN
    );

    lv_obj_set_style_border_width(
        chart,
        1,
        LV_PART_MAIN
    );

    lv_obj_set_style_radius(
        chart,
        6,
        LV_PART_MAIN
    );

    lv_obj_set_style_pad_all(
        chart,
        4,
        LV_PART_MAIN
    );

    /* Chart configuration */

    lv_chart_set_type(
        chart,
        LV_CHART_TYPE_LINE
    );

    lv_chart_set_point_count(
        chart,
        CHART_POINTS
    );

    lv_chart_set_range(
        chart,
        LV_CHART_AXIS_PRIMARY_Y,
        0,
        max_value
    );

    /* Minimal horizontal grid */

    lv_chart_set_div_line_count(
        chart,
        2,
        0
    );

    lv_obj_set_style_line_color(
        chart,
        COLOR_BORDER,
        LV_PART_MAIN
    );

    lv_obj_set_style_line_width(
        chart,
        1,
        LV_PART_MAIN
    );

    lv_obj_set_style_line_opa(
        chart,
        LV_OPA_40,
        LV_PART_MAIN
    );

    /* Series line */

    lv_obj_set_style_line_width(
        chart,
        2,
        LV_PART_ITEMS
    );

    lv_obj_set_style_line_rounded(
        chart,
        true,
        LV_PART_ITEMS
    );

    /*
     * LVGL 9.6:
     * Width and height are separate arguments.
     *
     * Hide chart point markers.
     */

    lv_obj_set_style_size(
        chart,
        0,
        0,
        LV_PART_INDICATOR
    );

    /* LVGL 9.6 */

    lv_obj_set_scrollable(chart, false);

    /* Series */

    *out_series = lv_chart_add_series(
        chart,
        color,
        LV_CHART_AXIS_PRIMARY_Y
    );

    lv_chart_set_all_value(
        chart,
        *out_series,
        LV_CHART_POINT_NONE
    );

    return chart;
}

/* -------------------------------------------------------
 * Chart update helper
 * ------------------------------------------------------- */

static void chart_add_value(
    lv_obj_t *chart,
    lv_chart_series_t *series,
    double value,
    int32_t maximum)
{
    if (!chart || !series)
        return;

    if (!isfinite(value) || value < 0.0)
        value = 0.0;

    if (value > maximum)
        value = maximum;

    lv_chart_set_next_value(
        chart,
        series,
        (int32_t)value
    );
}

/* -------------------------------------------------------
 * Update statistics
 * ------------------------------------------------------- */

static void update_statistics(void)
{
    if (!label_max_col1 || !label_max_col2)
        return;

    int32_t max_motor_rpm = 0;

    if (cfg_pinion_t > 0)
    {
        max_motor_rpm = (int32_t)(
            max_rpm *
            (double)cfg_spur_gear_t /
            cfg_pinion_t
        );
    }

    lv_label_set_text_fmt(
        label_max_col1,
        "Roller: %.0f\n"
        "Motor: %ld\n"
        "Speed: %.1f km/h",
        max_rpm,
        (long)max_motor_rpm,
        max_kph
    );

    lv_label_set_text_fmt(
        label_max_col2,
        "Torque: %.2f Nm\n"
        "Power: %.2f HP",
        max_torque,
        max_pot
    );
}

/* -------------------------------------------------------
 * Time update
 * ------------------------------------------------------- */

static void time_update_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    if (!label_time)
        return;

    if (lv_screen_active() != main_screen)
        return;

    time_t now = time(NULL);

    struct tm timeinfo;

    localtime_r(
        &now,
        &timeinfo
    );

    char buffer[16];

    strftime(
        buffer,
        sizeof(buffer),
        "%H:%M:%S",
        &timeinfo
    );

    lv_label_set_text(
        label_time,
        buffer
    );
}

/* -------------------------------------------------------
 * Clear measurements
 * ------------------------------------------------------- */

static void clear_display_cb(lv_event_t *e)
{
    (void)e;

    if (cont_scroll)
    {
        lv_obj_clean(cont_scroll);
    }

    if (chart_rpm && ser_rpm)
    {
        lv_chart_set_all_value(
            chart_rpm,
            ser_rpm,
            LV_CHART_POINT_NONE
        );
    }

    if (chart_torque && ser_torque)
    {
        lv_chart_set_all_value(
            chart_torque,
            ser_torque,
            LV_CHART_POINT_NONE
        );
    }

    if (chart_pot && ser_pot)
    {
        lv_chart_set_all_value(
            chart_pot,
            ser_pot,
            LV_CHART_POINT_NONE
        );
    }

    reset_measurements();

    if (label_max_col1)
    {
        lv_label_set_text(
            label_max_col1,
            "--"
        );
    }

    if (label_max_col2)
    {
        lv_label_set_text(
            label_max_col2,
            "--"
        );
    }
}

/* -------------------------------------------------------
 * Brightness slider
 * ------------------------------------------------------- */

void slider_event_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) !=
        LV_EVENT_VALUE_CHANGED)
        return;

    lv_obj_t *slider =
        lv_event_get_target(e);

    int value =
        lv_slider_get_value(slider);

    if (label_brightness)
    {
        lv_label_set_text_fmt(
            label_brightness,
            "%d %%",
            value
        );
    }

    last_brightness = value;

    if (!display_off)
    {
        bsp_brightness_set_level(value);
    }

    lv_event_stop_bubbling(e);
}

/* -------------------------------------------------------
 * Brightness UI
 * ------------------------------------------------------- */

void lvgl_brightness_ui_init(lv_obj_t *parent)
{
    lv_obj_t *obj = create_card(
        parent,
        12,
        100,
        216,
        110
    );

    lv_obj_t *title = create_label(
        obj,
        "BRIGHTNESS",
        &lv_font_montserrat_14,
        COLOR_CYAN
    );

    lv_obj_align(
        title,
        LV_ALIGN_TOP_MID,
        0,
        10
    );

    label_brightness = create_label(
        obj,
        "",
        &lv_font_montserrat_14,
        COLOR_TEXT
    );

    lv_obj_align(
        label_brightness,
        LV_ALIGN_TOP_MID,
        0,
        35
    );

    lv_obj_t *slider =
        lv_slider_create(obj);

    lv_slider_set_range(
        slider,
        1,
        100
    );

    int brightness = last_brightness;

    if (brightness < 1)
        brightness = 1;

    if (brightness > 100)
        brightness = 100;

    lv_slider_set_value(
        slider,
        brightness,
        LV_ANIM_OFF
    );

    lv_label_set_text_fmt(
        label_brightness,
        "%d %%",
        brightness
    );

    lv_obj_set_size(
        slider,
        184,
        12
    );

    lv_obj_align(
        slider,
        LV_ALIGN_BOTTOM_MID,
        0,
        -18
    );

    lv_obj_set_style_bg_color(
        slider,
        COLOR_BUTTON,
        LV_PART_MAIN
    );

    lv_obj_set_style_bg_color(
        slider,
        COLOR_CYAN,
        LV_PART_INDICATOR
    );

    lv_obj_set_style_bg_color(
        slider,
        COLOR_GREEN,
        LV_PART_KNOB
    );

    /*
     * LVGL 9.6:
     * Dedicated gesture bubbling setter.
     */

    lv_obj_set_gesture_bubble(obj, false);

    lv_obj_add_event_cb(
        slider,
        slider_event_cb,
        LV_EVENT_VALUE_CHANGED,
        NULL
    );
}

/* -------------------------------------------------------
 * Navigation
 * ------------------------------------------------------- */

static void config_btn_cb(lv_event_t *e)
{
    (void)e;

    conf_screen_show();
}

static void gauge_btn_cb(lv_event_t *e)
{
    (void)e;

    gauge_screen_show();
}

/* -------------------------------------------------------
 * Header
 * ------------------------------------------------------- */

static void create_header(lv_obj_t *parent)
{
    lv_obj_t *btn_clear = create_button(
        parent,
        "Clear",
        4,
        3,
        52,
        25,
        COLOR_BUTTON,
        COLOR_TEXT
    );

    lv_obj_add_event_cb(
        btn_clear,
        clear_display_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *btn_config = create_button(
        parent,
        "Config",
        60,
        3,
        57,
        25,
        COLOR_BUTTON,
        COLOR_CYAN
    );

    lv_obj_add_event_cb(
        btn_config,
        config_btn_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *btn_gauge = create_button(
        parent,
        "Gauge",
        121,
        3,
        57,
        25,
        COLOR_BUTTON,
        COLOR_GREEN
    );

    lv_obj_add_event_cb(
        btn_gauge,
        gauge_btn_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    label_time = create_label(
        parent,
        "--:--",
        &lv_font_montserrat_12,
        COLOR_MUTED
    );

    lv_obj_align(
        label_time,
        LV_ALIGN_TOP_RIGHT,
        -4,
        9
    );
}

/* -------------------------------------------------------
 * Statistics panel
 * ------------------------------------------------------- */

static void create_statistics(lv_obj_t *parent)
{
    lv_obj_t *card = create_card(
        parent,
        CHART_X,
        STATS_Y,
        CHART_W,
        STATS_H
    );

    lv_obj_t *title = create_label(
        card,
        "MAXIMUM VALUES",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_pos(
        title,
        8,
        5
    );

    label_max_col1 = create_label(
        card,
        "--",
        &lv_font_montserrat_12,
        COLOR_TEXT
    );

    lv_obj_set_pos(
        label_max_col1,
        8,
        23
    );

    lv_obj_set_width(
        label_max_col1,
        118
    );

    lv_label_set_long_mode(
        label_max_col1,
        LV_LABEL_LONG_WRAP
    );

    label_max_col2 = create_label(
        card,
        "--",
        &lv_font_montserrat_12,
        COLOR_TEXT
    );

    lv_obj_set_pos(
        label_max_col2,
        128,
        23
    );

    lv_obj_set_width(
        label_max_col2,
        90
    );

    lv_label_set_long_mode(
        label_max_col2,
        LV_LABEL_LONG_WRAP
    );
}

/* -------------------------------------------------------
 * Main screen initialization
 * ------------------------------------------------------- */

void main_screen_init(lv_obj_t *screen)
{
    main_screen = screen;

    /* Background */

    lv_obj_set_style_bg_color(
        screen,
        COLOR_BG,
        0
    );

    lv_obj_set_style_bg_opa(
        screen,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_border_width(
        screen,
        0,
        0
    );

    lv_obj_set_style_pad_all(
        screen,
        0,
        0
    );

    /* LVGL 9.6 */

    lv_obj_set_scrollable(screen, false);

    /* Header */

    create_header(screen);

    /* RPM */

    chart_rpm = create_graph(
        screen,
        RPM_Y,
        "RPM",
        "0 - 60K",
        COLOR_ORANGE,
        RPM_CHART_MAX,
        &ser_rpm
    );

    /* Torque */

    chart_torque = create_graph(
        screen,
        TORQUE_Y,
        "TORQUE",
        "Nm",
        COLOR_CYAN,
        TORQUE_CHART_MAX,
        &ser_torque
    );

    /* Power */

    chart_pot = create_graph(
        screen,
        POWER_Y,
        "POWER",
        "HP",
        COLOR_GREEN,
        POWER_CHART_MAX,
        &ser_pot
    );

    /* Maximum measurements */

    create_statistics(screen);

    /* Timers */

    lv_timer_create(
        time_update_timer_cb,
        1000,
        NULL
    );

    lv_timer_create(
        (lv_timer_cb_t)idle_timer_cb,
        1000,
        NULL
    );
}

/* -------------------------------------------------------
 * Screen access
 * ------------------------------------------------------- */

lv_obj_t *main_screen_get(void)
{
    return main_screen;
}

double main_screen_get_current_rpm(void)
{
    return current_rpm;
}

/* -------------------------------------------------------
 * Show main screen
 * ------------------------------------------------------- */

void main_screen_show(void)
{
    if (main_screen)
    {
        lv_screen_load(main_screen);
    }
}

/* -------------------------------------------------------
 * Reset measurements
 * ------------------------------------------------------- */

void reset_measurements(void)
{
    max_rpm = 0.0;
    max_torque = 0.0;
    max_pot = 0.0;
    max_kph = 0.0;

    current_rpm = 0.0;

    previous_velang = 0.0;
    previous_stamp = 0;
    have_previous = false;
}

/* -------------------------------------------------------
 * Frequency display task
 * ------------------------------------------------------- */

void freq_display_task(void *arg)
{
    (void)arg;

    sensor_data_t sd;

    while (1)
    {
        if (xQueueReceive(
                xQueueRPM,
                &sd,
                pdMS_TO_TICKS(200)) != pdTRUE)
        {
            continue;
        }

        /* Validate sampling window */

        if (sd.window_us == 0)
            continue;

        double window_s =
            (double)sd.window_us / 1000000.0;

        /* Roller RPM */

        double rpm =
            (double)sd.counter * 60.0 /
            (window_s * RANURAS_DECODER);

        /* Angular velocity */

        double velang =
            2.0 * PI_VALUE * rpm / 60.0;

        /* Angular acceleration */

        double acceleration = 0.0;

        if (have_previous)
        {
            int64_t elapsed_us =
                sd.stamp - previous_stamp;

            if (elapsed_us <= 0)
                continue;

            double elapsed_s =
                (double)elapsed_us / 1000000.0;

            acceleration =
                (velang - previous_velang) /
                elapsed_s;
        }

        /* Moment of inertia */

        double moi =
            cfg_moi / 1000.0;

        /* Torque */

        double torque =
            moi * acceleration;

        if (torque < 0.0)
            torque = 0.0;

        /* Power */

        double power =
            torque * velang / HP_WATTS;

        /* Roller speed */

        double kph =
            DIAMETRO_M *
            PI_VALUE *
            rpm *
            0.06;

        /* Store previous measurement */

        previous_velang = velang;
        previous_stamp = sd.stamp;
        have_previous = true;

        /* Update measurements */

        if (lvgl_lock(-1))
        {
            current_rpm = rpm;

            if (rpm > max_rpm)
                max_rpm = rpm;

            if (torque > max_torque)
                max_torque = torque;

            if (power > max_pot)
                max_pot = power;

            if (kph > max_kph)
                max_kph = kph;

            /* Update charts only when visible */

            if (lv_screen_active() == main_screen)
            {
                chart_add_value(
                    chart_rpm,
                    ser_rpm,
                    rpm,
                    RPM_CHART_MAX
                );

                chart_add_value(
                    chart_torque,
                    ser_torque,
                    torque,
                    TORQUE_CHART_MAX
                );

                chart_add_value(
                    chart_pot,
                    ser_pot,
                    power,
                    POWER_CHART_MAX
                );

                update_statistics();
            }

            lvgl_unlock();
        }
    }
}