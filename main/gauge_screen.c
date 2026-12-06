#include "lvgl.h"

#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#include "main.h"
#include "main_screen.h"
#include "gauge_screen.h"

/* -------------------------------------------------------
 * Configuration
 * ------------------------------------------------------- */

#define GAUGE_MAX          50000
#define RED_ZONE_START     42000

#define UPDATE_INTERVAL    40

#define SCREEN_W           240
#define SCREEN_H           320

#define GAUGE_SIZE         124
#define GAUGE_RADIUS       62
#define NEEDLE_LENGTH      48
#define SCALE_RADIUS       45

#define GAUGE_CENTER_X     (SCREEN_W / 2)

#define RPM_CENTER_Y       100
#define KPH_CENTER_Y       252

#define GAUGE_START_ANGLE  180
#define GAUGE_SWEEP        180

#define COLOR_BG           lv_color_hex(0x080D16)
#define COLOR_TRACK        lv_color_hex(0x263344)
#define COLOR_CYAN         lv_color_hex(0x00D9FF)
#define COLOR_GREEN        lv_color_hex(0x00FFAA)
#define COLOR_RED          lv_color_hex(0xFF354A)
#define COLOR_TEXT         lv_color_hex(0xFFFFFF)
#define COLOR_MUTED        lv_color_hex(0x78889A)

#ifndef DIAMETRO_M
#error "Define DIAMETRO_M in meters"
#endif

#ifndef PI
#define PI 3.14159265358979323846
#endif

/* -------------------------------------------------------
 * Gauge structure
 * ------------------------------------------------------- */

typedef struct
{
    lv_obj_t *arc;
    lv_obj_t *needle;
    lv_obj_t *hub;
    lv_obj_t *value_label;
    lv_obj_t *zone_label;

    lv_point_precise_t needle_points[2];

    int center_y;

    double max_value;
    double displayed_value;

    lv_color_t color;

} gauge_t;

/* -------------------------------------------------------
 * Globals
 * ------------------------------------------------------- */

static lv_obj_t *gauge_screen = NULL;
static lv_timer_t *update_timer = NULL;

static gauge_t rpm_gauge;
static gauge_t kph_gauge;

/* -------------------------------------------------------
 * Helpers
 * ------------------------------------------------------- */

static double clamp_value(double value, double max)
{
    if (!isfinite(value) || value < 0.0)
        return 0.0;

    if (value > max)
        return max;

    return value;
}

static double value_to_angle(double value, double max)
{
    value = clamp_value(value, max);

    return GAUGE_START_ANGLE +
           (value / max) * GAUGE_SWEEP;
}

static double rpm_to_kph(double rpm)
{
    return DIAMETRO_M * PI * rpm * 0.06;
}

/* -------------------------------------------------------
 * Needle update
 * ------------------------------------------------------- */

static void update_needle(gauge_t *g, double value)
{
    double angle = value_to_angle(value, g->max_value);
    double rad = angle * PI / 180.0;

    g->needle_points[0].x = GAUGE_CENTER_X;
    g->needle_points[0].y = g->center_y;

    g->needle_points[1].x =
        GAUGE_CENTER_X + cos(rad) * NEEDLE_LENGTH;

    g->needle_points[1].y =
        g->center_y + sin(rad) * NEEDLE_LENGTH;

    lv_line_set_points(
        g->needle,
        g->needle_points,
        2
    );
}

/* -------------------------------------------------------
 * Arc creation
 * ------------------------------------------------------- */

static void create_arc(gauge_t *g, lv_obj_t *parent)
{
    int x = GAUGE_CENTER_X - GAUGE_RADIUS;
    int y = g->center_y - GAUGE_RADIUS;

    g->arc = lv_arc_create(parent);

    lv_obj_set_size(
        g->arc,
        GAUGE_SIZE,
        GAUGE_SIZE
    );

    lv_obj_set_pos(g->arc, x, y);

    lv_arc_set_rotation(
        g->arc,
        GAUGE_START_ANGLE
    );

    lv_arc_set_bg_angles(
        g->arc,
        0,
        GAUGE_SWEEP
    );

    lv_arc_set_range(g->arc, 0, 1000);
    lv_arc_set_value(g->arc, 0);

    lv_obj_set_style_arc_color(
        g->arc,
        COLOR_TRACK,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_width(
        g->arc,
        8,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_rounded(
        g->arc,
        true,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_color(
        g->arc,
        g->color,
        LV_PART_INDICATOR
    );

    lv_obj_set_style_arc_width(
        g->arc,
        8,
        LV_PART_INDICATOR
    );

    lv_obj_set_style_arc_rounded(
        g->arc,
        true,
        LV_PART_INDICATOR
    );

    lv_obj_remove_style(
        g->arc,
        NULL,
        LV_PART_KNOB
    );

    lv_obj_remove_flag(
        g->arc,
        LV_OBJ_FLAG_CLICKABLE
    );
}

/* -------------------------------------------------------
 * Red zone
 * ------------------------------------------------------- */

static void create_red_zone(lv_obj_t *parent)
{
    lv_obj_t *red_arc = lv_arc_create(parent);

    lv_obj_set_size(
        red_arc,
        GAUGE_SIZE,
        GAUGE_SIZE
    );

    lv_obj_set_pos(
        red_arc,
        GAUGE_CENTER_X - GAUGE_RADIUS,
        RPM_CENTER_Y - GAUGE_RADIUS
    );

    lv_arc_set_rotation(
        red_arc,
        GAUGE_START_ANGLE
    );

    int start =
        RED_ZONE_START * GAUGE_SWEEP / GAUGE_MAX;

    lv_arc_set_bg_angles(
        red_arc,
        start,
        GAUGE_SWEEP
    );

    lv_obj_set_style_arc_color(
        red_arc,
        COLOR_RED,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_width(
        red_arc,
        8,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_rounded(
        red_arc,
        true,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_opa(
        red_arc,
        LV_OPA_TRANSP,
        LV_PART_INDICATOR
    );

    lv_obj_remove_style(
        red_arc,
        NULL,
        LV_PART_KNOB
    );

    lv_obj_remove_flag(
        red_arc,
        LV_OBJ_FLAG_CLICKABLE
    );
}

/* -------------------------------------------------------
 * Scale labels
 * ------------------------------------------------------- */

static void create_scale_labels(
    lv_obj_t *parent,
    gauge_t *g,
    const char *left,
    const char *middle,
    const char *right)
{
    const char *texts[3] = {
        left,
        middle,
        right
    };

    for (int i = 0; i < 3; i++)
    {
        double angle = 180.0 + i * 90.0;
        double rad = angle * PI / 180.0;

        int x =
            GAUGE_CENTER_X +
            cos(rad) * SCALE_RADIUS;

        int y =
            g->center_y +
            sin(rad) * SCALE_RADIUS;

        lv_obj_t *label = lv_label_create(parent);

        lv_label_set_text(label, texts[i]);

        lv_obj_set_style_text_font(
            label,
            &lv_font_montserrat_14,
            0
        );

        lv_obj_set_style_text_color(
            label,
            COLOR_MUTED,
            0
        );

        lv_obj_update_layout(label);

        lv_obj_set_pos(
            label,
            x - lv_obj_get_width(label) / 2,
            y - lv_obj_get_height(label) / 2
        );
    }
}

/* -------------------------------------------------------
 * Needle creation
 * ------------------------------------------------------- */

static void create_needle(gauge_t *g, lv_obj_t *parent)
{
    g->needle = lv_line_create(parent);

    g->needle_points[0].x = GAUGE_CENTER_X;
    g->needle_points[0].y = g->center_y;

    g->needle_points[1] = g->needle_points[0];

    lv_line_set_points(
        g->needle,
        g->needle_points,
        2
    );

    lv_obj_set_style_line_width(
        g->needle,
        3,
        0
    );

    lv_obj_set_style_line_color(
        g->needle,
        g->color,
        0
    );

    lv_obj_set_style_line_rounded(
        g->needle,
        true,
        0
    );

    g->hub = lv_obj_create(parent);

    lv_obj_set_size(g->hub, 12, 12);

    lv_obj_set_pos(
        g->hub,
        GAUGE_CENTER_X - 6,
        g->center_y - 6
    );

    lv_obj_set_style_radius(
        g->hub,
        LV_RADIUS_CIRCLE,
        0
    );

    lv_obj_set_style_bg_color(
        g->hub,
        g->color,
        0
    );

    lv_obj_set_style_border_width(
        g->hub,
        2,
        0
    );

    lv_obj_set_style_border_color(
        g->hub,
        COLOR_BG,
        0
    );

    lv_obj_set_style_pad_all(g->hub, 0, 0);

    lv_obj_remove_flag(
        g->hub,
        LV_OBJ_FLAG_SCROLLABLE
    );
}

/* -------------------------------------------------------
 * Gauge title
 * ------------------------------------------------------- */

static void create_gauge_title(
    lv_obj_t *parent,
    gauge_t *g,
    const char *title)
{
    lv_obj_t *label = lv_label_create(parent);

    lv_label_set_text(label, title);

    lv_obj_set_style_text_font(
        label,
        &lv_font_montserrat_14,
        0
    );

    lv_obj_set_style_text_color(
        label,
        g->color,
        0
    );

    /*
     * Same positioning for both gauges.
     * Title remains above the gray arc.
     */

    lv_obj_align(
        label,
        LV_ALIGN_TOP_MID,
        0,
        g->center_y - GAUGE_RADIUS - 20
    );
}

/* -------------------------------------------------------
 * Digital value labels
 * ------------------------------------------------------- */

static void create_value_label(
    gauge_t *g,
    lv_obj_t *parent,
    const char *unit)
{
    g->value_label = lv_label_create(parent);

    lv_label_set_text(g->value_label, "0");

    lv_obj_set_style_text_font(
        g->value_label,
        &lv_font_montserrat_20,
        0
    );

    lv_obj_set_style_text_color(
        g->value_label,
        COLOR_TEXT,
        0
    );

    lv_obj_align(
        g->value_label,
        LV_ALIGN_TOP_MID,
        0,
        g->center_y + 7
    );

    lv_obj_t *unit_label = lv_label_create(parent);

    lv_label_set_text(unit_label, unit);

    lv_obj_set_style_text_font(
        unit_label,
        &lv_font_montserrat_14,
        0
    );

    lv_obj_set_style_text_color(
        unit_label,
        COLOR_MUTED,
        0
    );

    lv_obj_align(
        unit_label,
        LV_ALIGN_TOP_MID,
        0,
        g->center_y + 31
    );
}

/* -------------------------------------------------------
 * Gauge update
 * ------------------------------------------------------- */

static void update_gauge(gauge_t *g, double target)
{
    target = clamp_value(target, g->max_value);

    double difference = target - g->displayed_value;

    g->displayed_value += difference * 0.18;

    if (fabs(difference) < 0.1)
        g->displayed_value = target;

    update_needle(g, g->displayed_value);

    int arc_value =
        (int)(g->displayed_value * 1000.0 /
              g->max_value);

    lv_arc_set_value(g->arc, arc_value);

    char buffer[32];

    snprintf(
        buffer,
        sizeof(buffer),
        "%.0f",
        g->displayed_value
    );

    lv_label_set_text(g->value_label, buffer);
}

/* -------------------------------------------------------
 * Timer
 * ------------------------------------------------------- */

static void gauge_update_cb(lv_timer_t *timer)
{
    (void)timer;

    if (!gauge_screen ||
        lv_screen_active() != gauge_screen)
        return;

    double rpm = main_screen_get_current_rpm();

    if (!isfinite(rpm) || rpm < 0.0)
        rpm = 0.0;

    double kph = rpm_to_kph(rpm);

    update_gauge(&rpm_gauge, rpm);
    update_gauge(&kph_gauge, kph);

    bool red =
        rpm_gauge.displayed_value >= RED_ZONE_START;

    lv_color_t rpm_color =
        red ? COLOR_RED : COLOR_CYAN;

    lv_obj_set_style_line_color(
        rpm_gauge.needle,
        rpm_color,
        0
    );

    lv_obj_set_style_bg_color(
        rpm_gauge.hub,
        rpm_color,
        0
    );

    lv_obj_set_style_text_color(
        rpm_gauge.value_label,
        red ? COLOR_RED : COLOR_TEXT,
        0
    );

    lv_label_set_text(
        rpm_gauge.zone_label,
        red ? "RED ZONE" : ""
    );
}

/* -------------------------------------------------------
 * Back button
 * ------------------------------------------------------- */

static void gauge_back_cb(lv_event_t *e)
{
    (void)e;

    main_screen_show();
}

/* -------------------------------------------------------
 * Init
 * ------------------------------------------------------- */

void gauge_screen_init(void)
{
}

/* -------------------------------------------------------
 * Show
 * ------------------------------------------------------- */

void gauge_screen_show(void)
{
    if (!lvgl_lock(-1))
        return;

    if (gauge_screen == NULL)
    {
        gauge_screen = lv_obj_create(NULL);

        lv_obj_set_style_bg_color(
            gauge_screen,
            COLOR_BG,
            0
        );

        lv_obj_set_style_bg_opa(
            gauge_screen,
            LV_OPA_COVER,
            0
        );

        lv_obj_set_style_border_width(
            gauge_screen,
            0,
            0
        );

        lv_obj_set_style_pad_all(
            gauge_screen,
            0,
            0
        );

        lv_obj_remove_flag(
            gauge_screen,
            LV_OBJ_FLAG_SCROLLABLE
        );

        /* -----------------------------------------------
         * Gauge configuration
         * ----------------------------------------------- */

        rpm_gauge.center_y = RPM_CENTER_Y;
        rpm_gauge.max_value = GAUGE_MAX;
        rpm_gauge.displayed_value = 0;
        rpm_gauge.color = COLOR_CYAN;

        kph_gauge.center_y = KPH_CENTER_Y;
        kph_gauge.max_value = rpm_to_kph(GAUGE_MAX);
        kph_gauge.displayed_value = 0;
        kph_gauge.color = COLOR_GREEN;

        /* -----------------------------------------------
         * RPM title
         * ----------------------------------------------- */

        create_gauge_title(
            gauge_screen,
            &rpm_gauge,
            "TACHOMETER"
        );

        /* -----------------------------------------------
         * RPM gauge
         * ----------------------------------------------- */

        create_arc(
            &rpm_gauge,
            gauge_screen
        );

        create_red_zone(gauge_screen);

        create_scale_labels(
            gauge_screen,
            &rpm_gauge,
            "0",
            "25k",
            "50k"
        );

        create_needle(
            &rpm_gauge,
            gauge_screen
        );

        create_value_label(
            &rpm_gauge,
            gauge_screen,
            "RPM"
        );

        /* -----------------------------------------------
         * Red zone label
         * ----------------------------------------------- */

        rpm_gauge.zone_label =
            lv_label_create(gauge_screen);

        lv_label_set_text(
            rpm_gauge.zone_label,
            ""
        );

        lv_obj_set_style_text_font(
            rpm_gauge.zone_label,
            &lv_font_montserrat_14,
            0
        );

        lv_obj_set_style_text_color(
            rpm_gauge.zone_label,
            COLOR_RED,
            0
        );

        lv_obj_align(
            rpm_gauge.zone_label,
            LV_ALIGN_TOP_MID,
            0,
            149
        );

        /* -----------------------------------------------
         * SPEED title
         * ----------------------------------------------- */

        create_gauge_title(
            gauge_screen,
            &kph_gauge,
            "SPEED"
        );

        /* -----------------------------------------------
         * SPEED gauge
         * ----------------------------------------------- */

        create_arc(
            &kph_gauge,
            gauge_screen
        );

        char mid_text[16];
        char max_text[16];

        snprintf(
            mid_text,
            sizeof(mid_text),
            "%.0f",
            kph_gauge.max_value / 2.0
        );

        snprintf(
            max_text,
            sizeof(max_text),
            "%.0f",
            kph_gauge.max_value
        );

        create_scale_labels(
            gauge_screen,
            &kph_gauge,
            "0",
            mid_text,
            max_text
        );

        create_needle(
            &kph_gauge,
            gauge_screen
        );

        create_value_label(
            &kph_gauge,
            gauge_screen,
            "km/h"
        );

        /* -----------------------------------------------
         * Back button
         * ----------------------------------------------- */

        lv_obj_t *btn =
            lv_button_create(gauge_screen);

        lv_obj_set_size(btn, 65, 26);

        lv_obj_align(
            btn,
            LV_ALIGN_BOTTOM_LEFT,
            6,
            -5
        );

        lv_obj_set_style_bg_color(
            btn,
            COLOR_TRACK,
            0
        );

        lv_obj_set_style_radius(
            btn,
            6,
            0
        );

        lv_obj_t *btn_label =
            lv_label_create(btn);

        lv_label_set_text(
            btn_label,
            "Back"
        );

        lv_obj_center(btn_label);

        lv_obj_add_event_cb(
            btn,
            gauge_back_cb,
            LV_EVENT_CLICKED,
            NULL
        );

        /* -----------------------------------------------
         * Update timer
         * ----------------------------------------------- */

        update_timer = lv_timer_create(
            gauge_update_cb,
            UPDATE_INTERVAL,
            NULL
        );

        update_needle(&rpm_gauge, 0);
        update_needle(&kph_gauge, 0);
    }

    lv_screen_load(gauge_screen);

    lvgl_unlock();
}