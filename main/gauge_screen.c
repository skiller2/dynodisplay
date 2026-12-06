#include "lvgl.h"
#include <math.h>
#include <stdint.h>

#include "main.h"
#include "main_screen.h"
#include "gauge_screen.h"

#define GAUGE_MAX          50000
#define RED_ZONE_START     42000

#define GAUGE_SIZE         200
#define GAUGE_RADIUS       90
#define GAUGE_CENTER       110
#define GAUGE_CENTER_Y     135

#define GAUGE_START_ANGLE  180
#define GAUGE_SWEEP        180

#define UPDATE_INTERVAL    40

#define COLOR_BG           lv_color_hex(0x080D16)
#define COLOR_TRACK        lv_color_hex(0x263344)
#define COLOR_CYAN         lv_color_hex(0x00D9FF)
#define COLOR_RED          lv_color_hex(0xFF354A)
#define COLOR_TEXT         lv_color_hex(0xFFFFFF)
#define COLOR_MUTED        lv_color_hex(0x78889A)

static lv_obj_t *gauge_screen = NULL;
static lv_obj_t *arc_progress = NULL;
static lv_obj_t *needle = NULL;
static lv_obj_t *needle_hub = NULL;
static lv_obj_t *label_rpm = NULL;
static lv_obj_t *label_zone = NULL;

static lv_timer_t *update_timer = NULL;

static lv_point_precise_t needle_points[2];

static float displayed_rpm = 0.0f;

/* -------------------------------------------------------
 * Helpers
 * ------------------------------------------------------- */

static float clamp_rpm(float rpm)
{
    if (!isfinite(rpm) || rpm < 0.0f)
        return 0.0f;

    if (rpm > GAUGE_MAX)
        return GAUGE_MAX;

    return rpm;
}

static float rpm_to_angle(float rpm)
{
    rpm = clamp_rpm(rpm);

    return GAUGE_START_ANGLE +
           (rpm / GAUGE_MAX) * GAUGE_SWEEP;
}

/* -------------------------------------------------------
 * Needle
 * ------------------------------------------------------- */

static void update_needle(float rpm)
{
    float angle = rpm_to_angle(rpm);
    float rad = angle * (float)M_PI / 180.0f;

    const float length = 78.0f;

    needle_points[0].x = GAUGE_CENTER;
    needle_points[0].y = GAUGE_CENTER_Y;

    needle_points[1].x =
        GAUGE_CENTER + cosf(rad) * length;

    needle_points[1].y =
        GAUGE_CENTER_Y + sinf(rad) * length;

    lv_line_set_points(needle, needle_points, 2);

    lv_color_t color =
        rpm >= RED_ZONE_START ? COLOR_RED : COLOR_CYAN;

    lv_obj_set_style_line_color(needle, color, 0);

    lv_obj_set_style_bg_color(needle_hub, color, 0);
}

/* -------------------------------------------------------
 * Scale ticks
 * ------------------------------------------------------- */

static void create_ticks(lv_obj_t *parent)
{
    for (int i = 0; i <= 10; i++)
    {
        float rpm = i * 5000.0f;
        float angle = rpm_to_angle(rpm);
        float rad = angle * (float)M_PI / 180.0f;

        bool major = (i % 2 == 0);

        float r1 = major ? 76.0f : 81.0f;
        float r2 = 88.0f;

        lv_point_precise_t points[2] = {
            {
                GAUGE_CENTER + cosf(rad) * r1,
                GAUGE_CENTER_Y + sinf(rad) * r1
            },
            {
                GAUGE_CENTER + cosf(rad) * r2,
                GAUGE_CENTER_Y + sinf(rad) * r2
            }
        };

        lv_obj_t *tick = lv_line_create(parent);

        lv_line_set_points(tick, points, 2);

        lv_obj_set_style_line_width(
            tick, major ? 3 : 1, 0
        );

        lv_obj_set_style_line_color(
            tick,
            rpm >= RED_ZONE_START ? COLOR_RED : COLOR_MUTED,
            0
        );

        lv_obj_set_style_line_rounded(tick, true, 0);
    }
}

/* -------------------------------------------------------
 * Scale labels
 * ------------------------------------------------------- */

static void create_scale_labels(lv_obj_t *parent)
{
    for (int i = 0; i <= 5; i++)
    {
        float rpm = i * 10000.0f;
        float angle = rpm_to_angle(rpm);
        float rad = angle * (float)M_PI / 180.0f;

        float radius = 60.0f;

        int x = GAUGE_CENTER + cosf(rad) * radius;
        int y = GAUGE_CENTER_Y + sinf(rad) * radius;

        lv_obj_t *label = lv_label_create(parent);

        lv_label_set_text_fmt(label, "%d", i * 10);

        lv_obj_set_style_text_font(
            label, &lv_font_montserrat_14, 0
        );

        lv_obj_set_style_text_color(
            label,
            rpm >= RED_ZONE_START ? COLOR_RED : COLOR_MUTED,
            0
        );

        lv_obj_set_pos(label, x - 9, y - 8);
    }
}

/* -------------------------------------------------------
 * Arc
 * ------------------------------------------------------- */

static void create_arc(lv_obj_t *parent)
{
    /* Background track */

    lv_obj_t *track = lv_arc_create(parent);

    lv_obj_set_size(track, GAUGE_SIZE, GAUGE_SIZE);
    lv_obj_set_pos(track, 10, 35);

    lv_arc_set_rotation(track, GAUGE_START_ANGLE);
    lv_arc_set_bg_angles(track, 0, GAUGE_SWEEP);

    lv_obj_set_style_arc_color(
        track, COLOR_TRACK, LV_PART_MAIN
    );

    lv_obj_set_style_arc_width(
        track, 10, LV_PART_MAIN
    );

    lv_obj_set_style_arc_rounded(
        track, true, LV_PART_MAIN
    );

    lv_obj_set_style_arc_opa(
        track, LV_OPA_TRANSP, LV_PART_INDICATOR
    );

    lv_obj_remove_style(track, NULL, LV_PART_KNOB);
    lv_obj_remove_flag(track, LV_OBJ_FLAG_CLICKABLE);

    /* Active RPM arc */

    arc_progress = lv_arc_create(parent);

    lv_obj_set_size(
        arc_progress, GAUGE_SIZE, GAUGE_SIZE
    );

    lv_obj_set_pos(arc_progress, 10, 35);

    lv_arc_set_rotation(
        arc_progress, GAUGE_START_ANGLE
    );

    lv_arc_set_bg_angles(
        arc_progress, 0, GAUGE_SWEEP
    );

    lv_arc_set_range(arc_progress, 0, GAUGE_MAX);
    lv_arc_set_value(arc_progress, 0);

    lv_obj_set_style_arc_opa(
        arc_progress,
        LV_OPA_TRANSP,
        LV_PART_MAIN
    );

    lv_obj_set_style_arc_color(
        arc_progress,
        COLOR_CYAN,
        LV_PART_INDICATOR
    );

    lv_obj_set_style_arc_width(
        arc_progress,
        10,
        LV_PART_INDICATOR
    );

    lv_obj_set_style_arc_rounded(
        arc_progress,
        true,
        LV_PART_INDICATOR
    );

    lv_obj_remove_style(
        arc_progress, NULL, LV_PART_KNOB
    );

    lv_obj_remove_flag(
        arc_progress, LV_OBJ_FLAG_CLICKABLE
    );

    /* Red zone segment */

    lv_obj_t *red_arc = lv_arc_create(parent);

    lv_obj_set_size(red_arc, GAUGE_SIZE, GAUGE_SIZE);
    lv_obj_set_pos(red_arc, 10, 35);

    lv_arc_set_rotation(
        red_arc, GAUGE_START_ANGLE
    );

    int red_start =
        (RED_ZONE_START * GAUGE_SWEEP) / GAUGE_MAX;

    lv_arc_set_bg_angles(
        red_arc, red_start, GAUGE_SWEEP
    );

    lv_obj_set_style_arc_color(
        red_arc, COLOR_RED, LV_PART_MAIN
    );

    lv_obj_set_style_arc_width(
        red_arc, 10, LV_PART_MAIN
    );

    lv_obj_set_style_arc_rounded(
        red_arc, true, LV_PART_MAIN
    );

    lv_obj_set_style_arc_opa(
        red_arc,
        LV_OPA_TRANSP,
        LV_PART_INDICATOR
    );

    lv_obj_remove_style(
        red_arc, NULL, LV_PART_KNOB
    );

    lv_obj_remove_flag(
        red_arc, LV_OBJ_FLAG_CLICKABLE
    );
}

/* -------------------------------------------------------
 * Needle creation
 * ------------------------------------------------------- */

static void create_needle(lv_obj_t *parent)
{
    needle = lv_line_create(parent);

    needle_points[0].x = GAUGE_CENTER;
    needle_points[0].y = GAUGE_CENTER_Y;

    needle_points[1] = needle_points[0];

    lv_line_set_points(needle, needle_points, 2);

    lv_obj_set_style_line_width(needle, 4, 0);

    lv_obj_set_style_line_color(
        needle, COLOR_CYAN, 0
    );

    lv_obj_set_style_line_rounded(
        needle, true, 0
    );

    /* Center hub */

    needle_hub = lv_obj_create(parent);

    lv_obj_set_size(needle_hub, 16, 16);

    lv_obj_set_pos(
        needle_hub,
        GAUGE_CENTER - 8,
        GAUGE_CENTER_Y - 8
    );

    lv_obj_set_style_radius(
        needle_hub, LV_RADIUS_CIRCLE, 0
    );

    lv_obj_set_style_bg_color(
        needle_hub, COLOR_CYAN, 0
    );

    lv_obj_set_style_border_width(
        needle_hub, 3, 0
    );

    lv_obj_set_style_border_color(
        needle_hub, COLOR_BG, 0
    );

    lv_obj_remove_flag(
        needle_hub, LV_OBJ_FLAG_SCROLLABLE
    );
}

/* -------------------------------------------------------
 * Update
 * ------------------------------------------------------- */

static void gauge_update_cb(lv_timer_t *timer)
{
    (void)timer;

    if (!gauge_screen ||
        lv_screen_active() != gauge_screen)
        return;

    float target =
        clamp_rpm((float)main_screen_get_current_rpm());

    /* Smooth needle movement */

    float difference = target - displayed_rpm;

    displayed_rpm += difference * 0.18f;

    if (fabsf(difference) < 1.0f)
        displayed_rpm = target;

    update_needle(displayed_rpm);

    lv_arc_set_value(
        arc_progress, (int32_t)displayed_rpm
    );

    lv_label_set_text_fmt(
        label_rpm, "%.0f", (double)displayed_rpm
    );

    if (displayed_rpm >= RED_ZONE_START)
    {
        lv_label_set_text(label_zone, "RED ZONE");

        lv_obj_set_style_text_color(
            label_rpm, COLOR_RED, 0
        );
    }
    else
    {
        lv_label_set_text(label_zone, " ");

        lv_obj_set_style_text_color(
            label_rpm, COLOR_TEXT, 0
        );
    }
}

/* -------------------------------------------------------
 * Back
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
    /* No global styles required */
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
            gauge_screen, COLOR_BG, 0
        );

        lv_obj_set_style_bg_opa(
            gauge_screen, LV_OPA_COVER, 0
        );

        lv_obj_set_style_border_width(
            gauge_screen, 0, 0
        );

        lv_obj_set_style_pad_all(
            gauge_screen, 0, 0
        );

        lv_obj_remove_flag(
            gauge_screen, LV_OBJ_FLAG_SCROLLABLE
        );

        /* Title */

        lv_obj_t *title =
            lv_label_create(gauge_screen);

        lv_label_set_text(title, "TACHOMETER");

        lv_obj_set_style_text_font(
            title, &lv_font_montserrat_14, 0
        );

        lv_obj_set_style_text_color(
            title, COLOR_MUTED, 0
        );

        lv_obj_align(
            title, LV_ALIGN_TOP_MID, 0, 8
        );

        /* Gauge container */

        lv_obj_t *dial =
            lv_obj_create(gauge_screen);

        lv_obj_set_size(dial, 220, 210);

        lv_obj_align(
            dial, LV_ALIGN_TOP_MID, 0, 24
        );

        lv_obj_set_style_bg_opa(
            dial, LV_OPA_TRANSP, 0
        );

        lv_obj_set_style_border_width(
            dial, 0, 0
        );

        lv_obj_set_style_pad_all(
            dial, 0, 0
        );

        lv_obj_remove_flag(
            dial, LV_OBJ_FLAG_SCROLLABLE
        );

        create_arc(dial);
        create_ticks(dial);
        create_scale_labels(dial);
        create_needle(dial);

        /* Digital RPM */

        label_rpm = lv_label_create(dial);

        lv_label_set_text(label_rpm, "0");

        lv_obj_set_style_text_font(
            label_rpm,
            &lv_font_montserrat_20,
            0
        );

        lv_obj_set_style_text_color(
            label_rpm, COLOR_TEXT, 0
        );

        lv_obj_align(
            label_rpm,
            LV_ALIGN_TOP_MID,
            0,
            150
        );

        /* RPM unit */

        lv_obj_t *unit = lv_label_create(dial);

        lv_label_set_text(unit, "RPM");

        lv_obj_set_style_text_font(
            unit, &lv_font_montserrat_14, 0
        );

        lv_obj_set_style_text_color(
            unit, COLOR_MUTED, 0
        );

        lv_obj_align(
            unit, LV_ALIGN_TOP_MID, 0, 184
        );

        /* Red zone warning */

        label_zone = lv_label_create(gauge_screen);

        lv_label_set_text(label_zone, " ");

        lv_obj_set_style_text_font(
            label_zone,
            &lv_font_montserrat_14,
            0
        );

        lv_obj_set_style_text_color(
            label_zone, COLOR_RED, 0
        );

        lv_obj_align(
            label_zone,
            LV_ALIGN_BOTTOM_MID,
            0,
            -48
        );

        /* Back button */

        lv_obj_t *btn =
            lv_button_create(gauge_screen);

        lv_obj_set_size(btn, 90, 30);

        lv_obj_align(
            btn, LV_ALIGN_BOTTOM_LEFT, 10, -8
        );

        lv_obj_set_style_bg_color(
            btn, COLOR_TRACK, 0
        );

        lv_obj_set_style_radius(btn, 8, 0);

        lv_obj_t *btn_label =
            lv_label_create(btn);

        lv_label_set_text(btn_label, "Back");

        lv_obj_center(btn_label);

        lv_obj_add_event_cb(
            btn,
            gauge_back_cb,
            LV_EVENT_CLICKED,
            NULL
        );

        /* Timer */

        update_timer = lv_timer_create(
            gauge_update_cb,
            UPDATE_INTERVAL,
            NULL
        );

        displayed_rpm = 0.0f;
        update_needle(0);
    }

    lv_screen_load(gauge_screen);

    lvgl_unlock();
}
