#include <time.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include <limits.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "lvgl.h"

#include "main.h"
#include "main_screen.h"
#include "conf_screen.h"
#include "gauge_screen.h"

/* =========================================================
 * CONFIGURATION
 * ========================================================= */

#define SCREEN_W 320
#define SCREEN_H 240

#define CHART_POINTS 200
#define CHART_HISTORY_US 4000000LL
#define CHART_UPDATE_US (CHART_HISTORY_US / CHART_POINTS)

#define RPM_CHART_MAX 5000
#define TORQUE_CHART_MAX 100

#define POWER_CHART_MAX 1000
#define POWER_CHART_SCALE 100.0

#define PI_VALUE 3.14159265358979323846
#define HP_WATTS 745.699872

#define TORQUE_CHART_SCALE 1000.0

#define RPM_WINDOW_US 50000LL
#define ACCEL_WINDOW_US 100000LL

#define RAW_HISTORY_SIZE 512
#define ACCEL_HISTORY_SIZE 256

#define ACCEL_MIN_SPAN_US 40000LL
#define ACCEL_MIN_SAMPLES 5

#define MAX_SAMPLE_GAP_US 1000000LL

/*
 * Total moment of inertia:
 * 2 rollers, 0.2656 kg each
 * External diameter: 40 mm
 * Internal diameter: 17 mm
 * Unit: kg*m^2
 */
#define DYNO_MOI 0.0001254376

/* =========================================================
 * COLORS
 * ========================================================= */

#define COLOR_BG lv_color_hex(0x080D16)
#define COLOR_CARD lv_color_hex(0x141E2C)
#define COLOR_BUTTON lv_color_hex(0x263344)
#define COLOR_BORDER lv_color_hex(0x344458)

#define COLOR_CYAN lv_color_hex(0x00D9FF)
#define COLOR_GREEN lv_color_hex(0x00FFAA)
#define COLOR_ORANGE lv_color_hex(0xFFAA33)
#define COLOR_RED lv_color_hex(0xFF354A)

#define COLOR_TEXT lv_color_hex(0xFFFFFF)
#define COLOR_MUTED lv_color_hex(0x78889A)

/* =========================================================
 * LANDSCAPE LAYOUT
 * ========================================================= */

#define CHART_X 4
#define CHART_W 274
#define CHART_H 58

#define RPM_Y 4
#define TORQUE_Y 66
#define POWER_Y 128

#define STATS_Y 190
#define STATS_H 46

#define TOOLBAR_X 282
#define TOOLBAR_W 34
#define TOOLBAR_BTN_H 34

/* =========================================================
 * UI GLOBALS
 * ========================================================= */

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

static lv_obj_t *label_distance = NULL;

/* =========================================================
 * MEASUREMENTS
 * ========================================================= */

static double max_rpm = 0.0;
static double max_torque = 0.0;
static double max_pot = 0.0;
static double max_kph = 0.0;

static double current_rpm = 0.0;

static int64_t last_chart_stamp = 0;

/* =========================================================
 * DISTANCE MEASUREMENT
 * ========================================================= */

/*
 * Total equivalent distance traveled.
 */
static double distance_m = 0.0;

/*
 * Distance when maximum roller RPM was reached.
 */
static double distance_at_max_rpm_m = 0.0;

/* =========================================================
 * RAW PULSE HISTORY
 * ========================================================= */

typedef struct {
    double pulses;
    int64_t start_us;
    int64_t end_us;
} raw_sample_t;

static raw_sample_t raw_history[RAW_HISTORY_SIZE];

static uint16_t raw_head = 0;
static uint16_t raw_count = 0;

static int64_t previous_sample_end = 0;
static bool have_sample_end = false;

/* =========================================================
 * ACCELERATION HISTORY
 * ========================================================= */

typedef struct {
    double omega;
    int64_t stamp_us;
} accel_sample_t;

static accel_sample_t accel_history[ACCEL_HISTORY_SIZE];

static uint16_t accel_head = 0;
static uint16_t accel_count = 0;

/* =========================================================
 * RESET HISTORY
 * ========================================================= */

static void measurement_history_reset(void)
{
    raw_head = 0;
    raw_count = 0;

    accel_head = 0;
    accel_count = 0;

    previous_sample_end = 0;
    have_sample_end = false;

    memset(raw_history, 0, sizeof(raw_history));
    memset(accel_history, 0, sizeof(accel_history));
}

/* =========================================================
 * RAW HISTORY
 * ========================================================= */

static void raw_history_add(
    double pulses,
    int64_t start_us,
    int64_t end_us)
{
    if (end_us <= start_us) {
        return;
    }

    raw_sample_t *sample = &raw_history[raw_head];

    sample->pulses = pulses;
    sample->start_us = start_us;
    sample->end_us = end_us;

    raw_head = (raw_head + 1) % RAW_HISTORY_SIZE;

    if (raw_count < RAW_HISTORY_SIZE) {
        raw_count++;
    }
}

/* =========================================================
 * RPM ESTIMATION
 * ========================================================= */

static double calculate_rolling_rpm(
    int64_t now_us,
    int64_t *effective_stamp)
{
    *effective_stamp = now_us;

    if (raw_count == 0 || ENCODER_SLOTS <= 0) {
        return 0.0;
    }

    int64_t window_start = now_us - RPM_WINDOW_US;

    double total_pulses = 0.0;
    double total_time_us = 0.0;

    int64_t earliest_start = now_us;
    int64_t latest_end = window_start;

    for (uint16_t i = 0; i < raw_count; i++) {

        int index =
            ((int)raw_head - 1 - (int)i +
             RAW_HISTORY_SIZE) % RAW_HISTORY_SIZE;

        const raw_sample_t *sample =
            &raw_history[index];

        if (sample->end_us <= window_start) {
            break;
        }

        int64_t start = sample->start_us;
        int64_t end = sample->end_us;

        if (start < window_start) {
            start = window_start;
        }

        if (end > now_us) {
            end = now_us;
        }

        if (end <= start) {
            continue;
        }

        int64_t sample_duration =
            sample->end_us - sample->start_us;

        if (sample_duration <= 0) {
            continue;
        }

        int64_t overlap_us = end - start;

        double fraction =
            (double)overlap_us /
            (double)sample_duration;

        total_pulses +=
            sample->pulses * fraction;

        total_time_us += (double)overlap_us;

        if (start < earliest_start) {
            earliest_start = start;
        }

        if (end > latest_end) {
            latest_end = end;
        }
    }

    if (total_time_us <= 0.0) {
        return 0.0;
    }

    *effective_stamp =
        earliest_start +
        (latest_end - earliest_start) / 2;

    double rpm =
        total_pulses * 60000000.0 /
        ((double)ENCODER_SLOTS * total_time_us);

    if (!isfinite(rpm) || rpm < 0.0) {
        return 0.0;
    }

    return rpm;
}

/* =========================================================
 * ACCELERATION HISTORY
 * ========================================================= */

static void acceleration_history_add(
    double omega,
    int64_t stamp_us)
{
    if (accel_count > 0) {

        int previous =
            ((int)accel_head - 1 +
             ACCEL_HISTORY_SIZE) % ACCEL_HISTORY_SIZE;

        if (stamp_us <=
            accel_history[previous].stamp_us) {
            return;
        }
    }

    accel_sample_t *sample =
        &accel_history[accel_head];

    sample->omega = omega;
    sample->stamp_us = stamp_us;

    accel_head =
        (accel_head + 1) % ACCEL_HISTORY_SIZE;

    if (accel_count < ACCEL_HISTORY_SIZE) {
        accel_count++;
    }
}

/* =========================================================
 * ANGULAR ACCELERATION
 * ========================================================= */

static double calculate_acceleration(int64_t now_us)
{
    double sum_t = 0.0;
    double sum_w = 0.0;
    double sum_tt = 0.0;
    double sum_tw = 0.0;

    int n = 0;
    int64_t oldest_stamp = now_us;

    for (uint16_t i = 0; i < accel_count; i++) {

        int index =
            ((int)accel_head - 1 - (int)i +
             ACCEL_HISTORY_SIZE) % ACCEL_HISTORY_SIZE;

        const accel_sample_t *sample =
            &accel_history[index];

        int64_t age_us =
            now_us - sample->stamp_us;

        if (age_us < 0) {
            continue;
        }

        if (age_us > ACCEL_WINDOW_US) {
            break;
        }

        double t =
            -(double)age_us / 1000000.0;

        double w = sample->omega;

        sum_t += t;
        sum_w += w;

        sum_tt += t * t;
        sum_tw += t * w;

        oldest_stamp = sample->stamp_us;
        n++;
    }

    if (n < ACCEL_MIN_SAMPLES) {
        return 0.0;
    }

    if (now_us - oldest_stamp < ACCEL_MIN_SPAN_US) {
        return 0.0;
    }

    double count = (double)n;

    double denominator =
        count * sum_tt - sum_t * sum_t;

    if (fabs(denominator) < 1e-12) {
        return 0.0;
    }

    double acceleration =
        (count * sum_tw - sum_t * sum_w) /
        denominator;

    if (!isfinite(acceleration)) {
        return 0.0;
    }

    return acceleration;
}

/* =========================================================
 * UI HELPERS
 * ========================================================= */

static lv_obj_t *create_label(
    lv_obj_t *parent,
    const char *text,
    const lv_font_t *font,
    lv_color_t color)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, text);

    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, color, 0);

    return label;
}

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

    lv_obj_set_style_bg_color(btn, bg, 0);
    lv_obj_set_style_bg_opa(btn, LV_OPA_COVER, 0);

    lv_obj_set_style_radius(btn, 6, 0);
    lv_obj_set_style_border_width(btn, 0, 0);
    lv_obj_set_style_shadow_width(btn, 0, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);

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

    lv_obj_set_style_bg_color(card, COLOR_CARD, 0);
    lv_obj_set_style_bg_opa(card, LV_OPA_COVER, 0);

    lv_obj_set_style_radius(card, 8, 0);

    lv_obj_set_style_border_color(
        card,
        COLOR_BORDER,
        0
    );

    lv_obj_set_style_border_width(card, 1, 0);
    lv_obj_set_style_pad_all(card, 0, 0);
    lv_obj_set_scrollable(card, false);

    return card;
}

/* =========================================================
 * CHART CREATION
 * ========================================================= */

static lv_obj_t *create_graph(
    lv_obj_t *parent,
    int y,
    const char *title,
    const char *unit,
    lv_color_t color,
    int32_t max_value,
    lv_chart_series_t **out_series)
{
    lv_obj_t *chart = lv_chart_create(parent);

    lv_obj_set_pos(chart, CHART_X, y);
    lv_obj_set_size(chart, CHART_W, CHART_H);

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

    lv_obj_set_style_size(
        chart,
        0,
        0,
        LV_PART_INDICATOR
    );

    lv_obj_set_scrollable(chart, false);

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

    lv_obj_t *watermark = lv_label_create(chart);

    lv_label_set_text(watermark, title);

    lv_obj_set_style_text_font(
        watermark,
        &lv_font_montserrat_20,
        0
    );

    lv_obj_set_style_text_color(
        watermark,
        color,
        0
    );

    lv_obj_set_style_text_opa(
        watermark,
        LV_OPA_30,
        0
    );

    lv_obj_align(
        watermark,
        LV_ALIGN_LEFT_MID,
        10,
        0
    );

    lv_obj_remove_flag(
        watermark,
        LV_OBJ_FLAG_CLICKABLE
    );

    lv_obj_t *unit_label = lv_label_create(chart);

    lv_label_set_text(unit_label, unit);

    lv_obj_set_style_text_font(
        unit_label,
        &lv_font_montserrat_12,
        0
    );

    lv_obj_set_style_text_color(
        unit_label,
        COLOR_MUTED,
        0
    );

    lv_obj_align(
        unit_label,
        LV_ALIGN_TOP_RIGHT,
        -8,
        4
    );

    lv_obj_remove_flag(
        unit_label,
        LV_OBJ_FLAG_CLICKABLE
    );

    return chart;
}

/* =========================================================
 * CHART UPDATE
 * ========================================================= */

static void chart_add_value(
    lv_obj_t *chart,
    lv_chart_series_t *series,
    double value,
    int32_t maximum)
{
    if (!chart || !series) {
        return;
    }

    if (!isfinite(value) || value < 0.0) {
        value = 0.0;
    }

    if (value > maximum) {
        value = maximum;
    }

    lv_chart_set_next_value(
        chart,
        series,
        (int32_t)lround(value)
    );
}

/* =========================================================
 * STATISTICS
 * ========================================================= */

static void update_statistics(void)
{
    if (!label_max_col1 || !label_max_col2) {
        return;
    }

    int32_t max_motor_rpm = 0;

    if (cfg_pinion_t > 0) {

        double motor_rpm =
            max_rpm *
            (double)cfg_spur_gear_t /
            (double)cfg_pinion_t;

        if (isfinite(motor_rpm) &&
            motor_rpm >= 0.0 &&
            motor_rpm <= INT32_MAX) {

            max_motor_rpm = (int32_t)motor_rpm;
        }
    }

    lv_label_set_text_fmt(
        label_max_col1,
        "Roll: %.0f\n"
        "Motor: %ld",
        max_rpm,
        (long)max_motor_rpm
    );

    lv_label_set_text_fmt(
        label_max_col2,
        "%.1f km/h\n"
        "%.3f Nm / %.3f HP",
        max_kph,
        max_torque,
        max_pot
    );

    if (label_distance) {

        lv_label_set_text_fmt(
            label_distance,
            "%.1f m",
            distance_at_max_rpm_m
        );
    }
}

/* =========================================================
 * TIME UPDATE
 * ========================================================= */

static void time_update_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    if (!label_time || !main_screen) {
        return;
    }

    if (lv_screen_active() != main_screen) {
        return;
    }

    time_t now = time(NULL);

    struct tm timeinfo;

    if (localtime_r(&now, &timeinfo) == NULL) {
        return;
    }

    char buffer[16];

    strftime(
        buffer,
        sizeof(buffer),
        "%H:%M",
        &timeinfo
    );

    lv_label_set_text(label_time, buffer);
}

/* =========================================================
 * RESET MEASUREMENTS
 * ========================================================= */

void reset_measurements(void)
{
    max_rpm = 0.0;
    max_torque = 0.0;
    max_pot = 0.0;
    max_kph = 0.0;

    current_rpm = 0.0;

    last_chart_stamp = 0;

    distance_m = 0.0;
    distance_at_max_rpm_m = 0.0;

    measurement_history_reset();
}

/* =========================================================
 * CLEAR DISPLAY
 * ========================================================= */

static void clear_display_cb(lv_event_t *e)
{
    (void)e;

    if (cont_scroll) {
        lv_obj_clean(cont_scroll);
    }

    if (chart_rpm && ser_rpm) {
        lv_chart_set_all_value(
            chart_rpm,
            ser_rpm,
            LV_CHART_POINT_NONE
        );
    }

    if (chart_torque && ser_torque) {
        lv_chart_set_all_value(
            chart_torque,
            ser_torque,
            LV_CHART_POINT_NONE
        );
    }

    if (chart_pot && ser_pot) {
        lv_chart_set_all_value(
            chart_pot,
            ser_pot,
            LV_CHART_POINT_NONE
        );
    }

    reset_measurements();

    if (label_max_col1) {
        lv_label_set_text(label_max_col1, "--");
    }

    if (label_max_col2) {
        lv_label_set_text(label_max_col2, "--");
    }

    if (label_distance) {
        lv_label_set_text(label_distance, "0.0 m");
    }
}

/* =========================================================
 * BRIGHTNESS SLIDER
 * ========================================================= */

void slider_event_cb(lv_event_t *e)
{
    if (lv_event_get_code(e) !=
        LV_EVENT_VALUE_CHANGED) {
        return;
    }

    lv_obj_t *slider = lv_event_get_target(e);

    int value = lv_slider_get_value(slider);

    if (label_brightness) {
        lv_label_set_text_fmt(
            label_brightness,
            "%d %%",
            value
        );
    }

    last_brightness = value;

    if (!display_off) {
        bsp_brightness_set_level(value);
    }

    lv_event_stop_bubbling(e);
}

/* =========================================================
 * BRIGHTNESS UI
 * ========================================================= */

void lvgl_brightness_ui_init(lv_obj_t *parent)
{
    lv_obj_t *obj = create_card(
        parent,
        52,
        65,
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

    lv_obj_t *slider = lv_slider_create(obj);

    lv_slider_set_range(
        slider,
        1,
        100
    );

    int brightness = last_brightness;

    if (brightness < 1) {
        brightness = 1;
    }

    if (brightness > 100) {
        brightness = 100;
    }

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

    lv_obj_set_gesture_bubble(obj, false);

    lv_obj_add_event_cb(
        slider,
        slider_event_cb,
        LV_EVENT_VALUE_CHANGED,
        NULL
    );
}

/* =========================================================
 * NAVIGATION
 * ========================================================= */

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

/* =========================================================
 * RIGHT TOOLBAR
 * ========================================================= */

static void create_header(lv_obj_t *parent)
{
    lv_obj_t *btn_clear = create_button(
        parent,
        LV_SYMBOL_TRASH,
        TOOLBAR_X,
        4,
        TOOLBAR_W,
        TOOLBAR_BTN_H,
        COLOR_BUTTON,
        COLOR_RED
    );

    lv_obj_add_event_cb(
        btn_clear,
        clear_display_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *btn_config = create_button(
        parent,
        LV_SYMBOL_SETTINGS,
        TOOLBAR_X,
        44,
        TOOLBAR_W,
        TOOLBAR_BTN_H,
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
        LV_SYMBOL_IMAGE,
        TOOLBAR_X,
        84,
        TOOLBAR_W,
        TOOLBAR_BTN_H,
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

    lv_obj_set_pos(
        label_time,
        TOOLBAR_X,
        142
    );

    lv_obj_set_width(
        label_time,
        TOOLBAR_W
    );

    lv_obj_set_style_text_align(
        label_time,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    /*
     * Distance to maximum RPM.
     */
    label_distance = create_label(
        parent,
        "0.0 m",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_pos(
        label_distance,
        TOOLBAR_X - 4,
        164
    );

    lv_obj_set_width(
        label_distance,
        TOOLBAR_W + 8
    );

    lv_obj_set_style_text_align(
        label_distance,
        LV_TEXT_ALIGN_CENTER,
        0
    );
}

/* =========================================================
 * STATISTICS PANEL
 * ========================================================= */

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
        "MAX",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_pos(title, 8, 4);

    label_max_col1 = create_label(
        card,
        "--",
        &lv_font_montserrat_12,
        COLOR_TEXT
    );

    lv_obj_set_pos(
        label_max_col1,
        48,
        4
    );

    lv_obj_set_width(
        label_max_col1,
        105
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
        156,
        4
    );

    lv_obj_set_width(
        label_max_col2,
        112
    );

    lv_label_set_long_mode(
        label_max_col2,
        LV_LABEL_LONG_WRAP
    );
}

/* =========================================================
 * MAIN SCREEN INITIALIZATION
 * ========================================================= */

void main_screen_init(lv_obj_t *screen)
{
    main_screen = screen;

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

    lv_obj_set_scrollable(screen, false);

    create_header(screen);

    char cfg_label_graph_rpm[32];

    snprintf(
        cfg_label_graph_rpm,
        sizeof(cfg_label_graph_rpm),
        "0 - %dK",
        RPM_CHART_MAX / 1000
    );

    chart_rpm = create_graph(
        screen,
        RPM_Y,
        "ROLL RPM",
        cfg_label_graph_rpm,
        COLOR_ORANGE,
        RPM_CHART_MAX,
        &ser_rpm
    );

    chart_torque = create_graph(
        screen,
        TORQUE_Y,
        "TORQUE",
        "mNm",
        COLOR_CYAN,
        TORQUE_CHART_MAX,
        &ser_torque
    );

    chart_pot = create_graph(
        screen,
        POWER_Y,
        "POWER",
        "0-10 W",
        COLOR_GREEN,
        POWER_CHART_MAX,
        &ser_pot
    );

    create_statistics(screen);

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

/* =========================================================
 * SCREEN ACCESS
 * ========================================================= */

lv_obj_t *main_screen_get(void)
{
    return main_screen;
}

double main_screen_get_current_rpm(void)
{
    return current_rpm;
}

/* =========================================================
 * SHOW MAIN SCREEN
 * ========================================================= */

void main_screen_show(void)
{
    if (main_screen) {
        lv_screen_load(main_screen);
    }
}

/* =========================================================
 * FREQUENCY DISPLAY TASK
 * ========================================================= */

void freq_display_task(void *arg)
{
    (void)arg;

    sensor_data_t sd;

    while (true) {

        if (xQueueReceive(
                xQueueRPM,
                &sd,
                pdMS_TO_TICKS(200)
            ) != pdTRUE) {
            continue;
        }

        if (sd.window_us == 0) {
            continue;
        }

        /*
         * Reconstruct acquisition interval.
         */
        int64_t sample_end =
            sd.stamp + (int64_t)sd.window_us / 2;

        int64_t sample_start =
            sample_end - (int64_t)sd.window_us;

        if (sample_end <= sample_start) {
            continue;
        }

        if (!lvgl_lock(-1)) {
            continue;
        }

        /*
         * Reject out-of-order samples.
         */
        if (have_sample_end &&
            sample_end <= previous_sample_end) {

            lvgl_unlock();
            continue;
        }

        /*
         * Adjust pulse count when intervals overlap.
         */
        double adjusted_pulses =
            (double)sd.counter;

        if (have_sample_end) {

            int64_t gap_us =
                sample_start - previous_sample_end;

            if (gap_us > MAX_SAMPLE_GAP_US) {

                measurement_history_reset();

            } else if (gap_us > 0) {

                raw_history_add(
                    0.0,
                    previous_sample_end,
                    sample_start
                );

            } else if (gap_us < 0) {

                sample_start = previous_sample_end;

                if (sample_start >= sample_end) {
                    lvgl_unlock();
                    continue;
                }

                adjusted_pulses *=
                    (double)(sample_end - sample_start) /
                    (double)sd.window_us;
            }
        }

        raw_history_add(
            adjusted_pulses,
            sample_start,
            sample_end
        );

        previous_sample_end = sample_end;
        have_sample_end = true;

        /*
         * =================================================
         * RPM
         * =================================================
         */

        int64_t rpm_stamp = sample_end;

        double rpm =
            calculate_rolling_rpm(
                sample_end,
                &rpm_stamp
            );

        double omega =
            2.0 * PI_VALUE * rpm / 60.0;

        /*
         * =================================================
         * ANGULAR ACCELERATION
         * =================================================
         */

        acceleration_history_add(
            omega,
            rpm_stamp
        );

        double alpha =
            calculate_acceleration(rpm_stamp);

        /*
         * =================================================
         * TORQUE
         * =================================================
         */

        double torque_signed =
            DYNO_MOI * alpha;

        if (!isfinite(torque_signed)) {
            torque_signed = 0.0;
        }

        double torque_display =
            fmax(0.0, torque_signed);

        /*
         * =================================================
         * POWER
         * =================================================
         */

        double power_watts =
            torque_display * omega;

        if (!isfinite(power_watts) ||
            power_watts < 0.0) {

            power_watts = 0.0;
        }

        double power_hp =
            power_watts / HP_WATTS;

        /*
         * =================================================
         * SPEED
         * =================================================
         */

        double kph =
            DIAMETRO_M *
            PI_VALUE *
            rpm *
            0.06;

        if (!isfinite(kph) || kph < 0.0) {
            kph = 0.0;
        }

        /*
         * =================================================
         * DISTANCE
         * =================================================
         *
         * Calculate distance directly from encoder pulses.
         *
         * Each pulse represents:
         *
         * PI * roller diameter / encoder slots
         *
         * No RPM averaging or time integration.
         */

        if (ENCODER_SLOTS > 0) {

            double distance_per_pulse =
                PI_VALUE *
                DIAMETRO_M /
                (double)ENCODER_SLOTS;

            distance_m +=
                (double)sd.counter *
                distance_per_pulse;
        }

        /*
         * =================================================
         * CHART VALUES
         * =================================================
         */

        double torque_mnm =
            torque_display * TORQUE_CHART_SCALE;

        double power_chart =
            power_watts * POWER_CHART_SCALE;

        /*
         * =================================================
         * MAXIMUM MEASUREMENTS
         * =================================================
         */

        current_rpm = rpm;

        /*
         * Record distance when a new maximum
         * roller RPM is reached.
         */
        if (rpm > max_rpm) {

            max_rpm = rpm;

            distance_at_max_rpm_m = distance_m;
        }

        if (torque_display > max_torque) {
            max_torque = torque_display;
        }

        if (power_hp > max_pot) {
            max_pot = power_hp;
        }

        if (kph > max_kph) {
            max_kph = kph;
        }

        /*
         * =================================================
         * OPTIONAL DEBUG OUTPUT
         * =================================================
         */

#if 0
        static uint32_t debug_counter = 0;

        if (++debug_counter >= 20) {

            debug_counter = 0;

            printf(
                "RPM=%.1f | "
                "ALPHA=%.2f | "
                "TORQUE=%.5f Nm | "
                "POWER=%.3f W | "
                "HP=%.5f | "
                "DIST=%.2f m\n",
                rpm,
                alpha,
                torque_display,
                power_watts,
                power_hp,
                distance_at_max_rpm_m
            );
        }
#endif

        /*
         * =================================================
         * DISPLAY
         * =================================================
         */

        if (lv_screen_active() == main_screen) {

            if (last_chart_stamp == 0 ||
                sample_end - last_chart_stamp >=
                CHART_UPDATE_US) {

                last_chart_stamp = sample_end;

                chart_add_value(
                    chart_rpm,
                    ser_rpm,
                    rpm,
                    RPM_CHART_MAX
                );

                chart_add_value(
                    chart_torque,
                    ser_torque,
                    torque_mnm,
                    TORQUE_CHART_MAX
                );

                chart_add_value(
                    chart_pot,
                    ser_pot,
                    power_chart,
                    POWER_CHART_MAX
                );
            }

            update_statistics();
        }

        lvgl_unlock();
    }
}