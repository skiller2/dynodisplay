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

#define SCREEN_W           320
#define SCREEN_H           240

#define GAUGE_SIZE         124
#define GAUGE_RADIUS       62

#define NEEDLE_LENGTH      48
#define SCALE_RADIUS       45

#define RPM_CENTER_X       80
#define KPH_CENTER_X       240

#define RPM_CENTER_Y       110
#define KPH_CENTER_Y       110

#define GAUGE_START_ANGLE  180
#define GAUGE_SWEEP        180

/* -------------------------------------------------------
 * Colors
 * ------------------------------------------------------- */

#define COLOR_BG       lv_color_hex(0x080D16)
#define COLOR_CARD     lv_color_hex(0x141E2C)
#define COLOR_TRACK    lv_color_hex(0x263344)

#define COLOR_CYAN     lv_color_hex(0x00D9FF)
#define COLOR_GREEN    lv_color_hex(0x00FFAA)
#define COLOR_RED      lv_color_hex(0xFF354A)

#define COLOR_TEXT     lv_color_hex(0xFFFFFF)
#define COLOR_MUTED    lv_color_hex(0x78889A)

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

    int center_x;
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
    double angle = value_to_angle(
        value,
        g->max_value
    );

    double rad = angle * PI / 180.0;

    g->needle_points[0].x = g->center_x;
    g->needle_points[0].y = g->center_y;

    g->needle_points[1].x =
        g->center_x +
        cos(rad) * NEEDLE_LENGTH;

    g->needle_points[1].y =
        g->center_y +
        sin(rad) * NEEDLE_LENGTH;

    lv_line_set_points(
        g->needle,
        g->needle_points,
        2
    );
}

/* -------------------------------------------------------
 * Arc creation
 * ------------------------------------------------------- */

static void create_arc(
    gauge_t *g,
    lv_obj_t *parent)
{
    int x = g->center_x - GAUGE_RADIUS;
    int y = g->center_y - GAUGE_RADIUS;

    g->arc = lv_arc_create(parent);

    lv_obj_set_size(
        g->arc,
        GAUGE_SIZE,
        GAUGE_SIZE
    );

    lv_obj_set_pos(
        g->arc,
        x,
        y
    );

    lv_arc_set_rotation(
        g->arc,
        GAUGE_START_ANGLE
    );

    lv_arc_set_bg_angles(
        g->arc,
        0,
        GAUGE_SWEEP
    );

    lv_arc_set_range(
        g->arc,
        0,
        1000
    );

    lv_arc_set_value(
        g->arc,
        0
    );

    /* Background track */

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

    /* Active indicator */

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

    /* Remove knob */

    lv_obj_remove_style(
        g->arc,
        NULL,
        LV_PART_KNOB
    );

    /* Disable interaction */

    lv_obj_set_clickable(
        g->arc,
        false
    );

    lv_obj_set_scrollable(
        g->arc,
        false
    );
}

/* -------------------------------------------------------
 * RPM red zone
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
        RPM_CENTER_X - GAUGE_RADIUS,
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

    lv_obj_set_clickable(
        red_arc,
        false
    );

    lv_obj_set_scrollable(
        red_arc,
        false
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
        double angle =
            180.0 + i * 90.0;

        double rad =
            angle * PI / 180.0;

        int x =
            g->center_x +
            cos(rad) * SCALE_RADIUS;

        int y =
            g->center_y +
            sin(rad) * SCALE_RADIUS;

        lv_obj_t *label =
            lv_label_create(parent);

        lv_label_set_text(
            label,
            texts[i]
        );

        lv_obj_set_style_text_font(
            label,
            &lv_font_montserrat_12,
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

static void create_needle(
    gauge_t *g,
    lv_obj_t *parent)
{
    g->needle = lv_line_create(parent);

    g->needle_points[0].x = g->center_x;
    g->needle_points[0].y = g->center_y;

    g->needle_points[1] =
        g->needle_points[0];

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

    /* Center hub */

    g->hub = lv_obj_create(parent);

    lv_obj_set_size(
        g->hub,
        12,
        12
    );

    lv_obj_set_pos(
        g->hub,
        g->center_x - 6,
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

    lv_obj_set_style_bg_opa(
        g->hub,
        LV_OPA_COVER,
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

    lv_obj_set_style_pad_all(
        g->hub,
        0,
        0
    );

    lv_obj_set_scrollable(
        g->hub,
        false
    );

    lv_obj_set_clickable(
        g->hub,
        false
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
    lv_obj_t *label =
        lv_label_create(parent);

    lv_label_set_text(
        label,
        title
    );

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

    lv_obj_set_width(
        label,
        150
    );

    lv_obj_set_style_text_align(
        label,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_set_pos(
        label,
        g->center_x - 75,
        12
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
    /* Numeric value */

    g->value_label =
        lv_label_create(parent);

    lv_label_set_text(
        g->value_label,
        "0"
    );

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

    lv_obj_set_width(
        g->value_label,
        140
    );

    lv_obj_set_style_text_align(
        g->value_label,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_set_pos(
        g->value_label,
        g->center_x - 70,
        166
    );

    /* Unit */

    lv_obj_t *unit_label =
        lv_label_create(parent);

    lv_label_set_text(
        unit_label,
        unit
    );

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

    lv_obj_set_width(
        unit_label,
        140
    );

    lv_obj_set_style_text_align(
        unit_label,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_set_pos(
        unit_label,
        g->center_x - 70,
        190
    );
}

/* -------------------------------------------------------
 * Gauge update
 * ------------------------------------------------------- */

static void update_gauge(
    gauge_t *g,
    double target)
{
    target = clamp_value(
        target,
        g->max_value
    );

    double difference =
        target - g->displayed_value;

    /* Smooth needle movement */

    g->displayed_value +=
        difference * 0.18;

    if (fabs(difference) < 0.1)
    {
        g->displayed_value = target;
    }

    update_needle(
        g,
        g->displayed_value
    );

    /* Update arc */

    int arc_value =
        (int)(
            g->displayed_value *
            1000.0 /
            g->max_value
        );

    lv_arc_set_value(
        g->arc,
        arc_value
    );

    /* Update digital value */

    char buffer[32];

    snprintf(
        buffer,
        sizeof(buffer),
        "%.0f",
        g->displayed_value
    );

    lv_label_set_text(
        g->value_label,
        buffer
    );
}

/* -------------------------------------------------------
 * Update timer
 * ------------------------------------------------------- */

static void gauge_update_cb(lv_timer_t *timer)
{
    (void)timer;

    if (!gauge_screen)
        return;

    if (lv_screen_active() != gauge_screen)
        return;

    double rpm =
        main_screen_get_current_rpm();

    if (!isfinite(rpm) || rpm < 0.0)
    {
        rpm = 0.0;
    }

    double kph =
        rpm_to_kph(rpm);

    /* Update both gauges */

    update_gauge(
        &rpm_gauge,
        rpm
    );

    update_gauge(
        &kph_gauge,
        kph
    );

    /* RPM red zone */

    bool red =
        rpm_gauge.displayed_value >=
        RED_ZONE_START;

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
 * Initialization
 * ------------------------------------------------------- */

void gauge_screen_init(void)
{
    /* Screen created on first show */
}

/* -------------------------------------------------------
 * Show gauge screen
 * ------------------------------------------------------- */

void gauge_screen_show(void)
{
    if (!lvgl_lock(-1))
        return;

    if (gauge_screen == NULL)
    {
        /* -----------------------------------------------
         * Screen
         * ----------------------------------------------- */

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

        lv_obj_set_scrollable(
            gauge_screen,
            false
        );

        /* -----------------------------------------------
         * Gauge configuration
         * ----------------------------------------------- */

        rpm_gauge.center_x = RPM_CENTER_X;
        rpm_gauge.center_y = RPM_CENTER_Y;

        rpm_gauge.max_value = GAUGE_MAX;
        rpm_gauge.displayed_value = 0.0;

        rpm_gauge.color = COLOR_CYAN;

        kph_gauge.center_x = KPH_CENTER_X;
        kph_gauge.center_y = KPH_CENTER_Y;

        kph_gauge.max_value =
            rpm_to_kph(GAUGE_MAX);

        kph_gauge.displayed_value = 0.0;

        kph_gauge.color = COLOR_GREEN;

        /* -----------------------------------------------
         * TACHOMETER title
         * ----------------------------------------------- */

        create_gauge_title(
            gauge_screen,
            &rpm_gauge,
            "TACHOMETER"
        );

        /* -----------------------------------------------
         * RPM arc
         * ----------------------------------------------- */

        create_arc(
            &rpm_gauge,
            gauge_screen
        );

        create_red_zone(
            gauge_screen
        );

        /* -----------------------------------------------
         * RPM scale
         * ----------------------------------------------- */

        create_scale_labels(
            gauge_screen,
            &rpm_gauge,
            "0",
            "25k",
            "50k"
        );

        /* -----------------------------------------------
         * RPM needle
         * ----------------------------------------------- */

        create_needle(
            &rpm_gauge,
            gauge_screen
        );

        /* -----------------------------------------------
         * RPM digital value
         * ----------------------------------------------- */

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
            &lv_font_montserrat_12,
            0
        );

        lv_obj_set_style_text_color(
            rpm_gauge.zone_label,
            COLOR_RED,
            0
        );

        lv_obj_set_width(
            rpm_gauge.zone_label,
            140
        );

        lv_obj_set_style_text_align(
            rpm_gauge.zone_label,
            LV_TEXT_ALIGN_CENTER,
            0
        );

        lv_obj_set_pos(
            rpm_gauge.zone_label,
            RPM_CENTER_X - 70,
            211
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
         * SPEED arc
         * ----------------------------------------------- */

        create_arc(
            &kph_gauge,
            gauge_screen
        );

        /* -----------------------------------------------
         * SPEED scale labels
         * ----------------------------------------------- */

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

        /* -----------------------------------------------
         * SPEED needle
         * ----------------------------------------------- */

        create_needle(
            &kph_gauge,
            gauge_screen
        );

        /* -----------------------------------------------
         * SPEED digital value
         * ----------------------------------------------- */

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

        lv_obj_set_size(
            btn,
            60,
            26
        );

        lv_obj_align(
            btn,
            LV_ALIGN_BOTTOM_RIGHT,
            -6,
            -5
        );

        lv_obj_set_style_bg_color(
            btn,
            COLOR_TRACK,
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

        lv_obj_t *btn_label =
            lv_label_create(btn);

        lv_label_set_text(
            btn_label,
            "Back"
        );

        lv_obj_set_style_text_font(
            btn_label,
            &lv_font_montserrat_12,
            0
        );

        lv_obj_set_style_text_color(
            btn_label,
            COLOR_TEXT,
            0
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

        /* Initial needle positions */

        update_needle(
            &rpm_gauge,
            0
        );

        update_needle(
            &kph_gauge,
            0
        );
    }

    lv_screen_load(gauge_screen);

    lvgl_unlock();
}