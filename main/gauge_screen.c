#include "lvgl.h"
#include <math.h>

#include "main.h"
#include "main_screen.h"
#include "gauge_screen.h"

#define GAUGE_MAX 50000
#define GAUGE_MIN 0
#define RED_ZONE_START 42000
#define GAUGE_CENTER_X 100
#define GAUGE_CENTER_Y 100
#define GAUGE_RADIUS 90
#define LABEL_RADIUS 115
#define GAUGE_Y_OFFSET -30

static lv_obj_t *gauge_screen = NULL;
static lv_obj_t *arc_bg = NULL;
static lv_obj_t *line_needle = NULL;
static lv_obj_t *label_rpm = NULL;
static lv_obj_t *label_zone = NULL;
static lv_obj_t *scale_labels[6];
static lv_timer_t *update_timer = NULL;

static lv_style_t style_bg_arc;
static lv_style_t style_needle_line;
static lv_style_t style_scale_label;
static lv_style_t style_zone_label;

static double rpm_to_angle(double rpm)
{
    if (rpm < GAUGE_MIN) rpm = GAUGE_MIN;
    if (rpm > GAUGE_MAX) rpm = GAUGE_MAX;
    /* Bottom semi-circle: 0 RPM at bottom-right (45 deg), max at bottom-left (135 deg) */
    return 45.0 + (rpm - GAUGE_MIN) / (double)(GAUGE_MAX - GAUGE_MIN) * 90.0;
}

static void update_needle(double rpm)
{
    double angle_deg = rpm_to_angle(rpm);
    double angle_rad = angle_deg * M_PI / 180.0;
    int32_t end_x = (int32_t)(GAUGE_CENTER_X + GAUGE_RADIUS * cos(angle_rad));
    int32_t end_y = (int32_t)(GAUGE_CENTER_Y + GAUGE_RADIUS * sin(angle_rad));

    static lv_point_precise_t points[2];
    points[0].x = GAUGE_CENTER_X;
    points[0].y = GAUGE_CENTER_Y;
    points[1].x = end_x;
    points[1].y = end_y;
    lv_line_set_points(line_needle, points, 2);
}

static void update_zone_label(double rpm)
{
    if (!label_zone) return;
    if (rpm >= RED_ZONE_START)
        lv_label_set_text(label_zone, "RED ZONE");
    else
        lv_label_set_text(label_zone, "");
}

static void gauge_update_cb(lv_timer_t *timer)
{
    (void)timer;
    double rpm = main_screen_get_current_rpm();
    if (lvgl_lock(-1))
    {
        update_needle(rpm);
        if (label_rpm)
            lv_label_set_text_fmt(label_rpm, "%.0f", rpm > 0 ? rpm : 0);
        update_zone_label(rpm);
        lvgl_unlock();
    }
}

static void gauge_back_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        main_screen_show();
        lvgl_unlock();
    }
}

static void create_scale_labels(void)
{
    const char *texts[6] = {"0", "10k", "20k", "30k", "40k", "50k"};
    int32_t cx = GAUGE_CENTER_X + 20;  /* screen x center of gauge objects (120) */
    int32_t cy = 160 + GAUGE_Y_OFFSET; /* screen y center of gauge objects (130) */
    for (int i = 0; i < 6; i++)
    {
        double angle_deg = 45.0 + i * 18.0;  /* 45 to 135 deg */
        double angle_rad = angle_deg * M_PI / 180.0;
        int32_t lx = (int32_t)(cx + LABEL_RADIUS * cos(angle_rad));
        int32_t ly = (int32_t)(cy + LABEL_RADIUS * sin(angle_rad));

        scale_labels[i] = lv_label_create(gauge_screen);
        lv_label_set_text(scale_labels[i], texts[i]);
        lv_obj_add_style(scale_labels[i], &style_scale_label, 0);
        lv_obj_align(scale_labels[i], LV_ALIGN_TOP_LEFT, lx - 12, ly - 10);
    }
}

void gauge_screen_init(void)
{
    lv_style_init(&style_bg_arc);
    lv_style_set_arc_color(&style_bg_arc, lv_color_make(40, 40, 40));
    lv_style_set_arc_width(&style_bg_arc, 6);

    lv_style_init(&style_needle_line);
    lv_style_set_line_color(&style_needle_line, lv_palette_main(LV_PALETTE_AMBER));
    lv_style_set_line_width(&style_needle_line, 3);
    lv_style_set_line_rounded(&style_needle_line, true);

    lv_style_init(&style_scale_label);
    lv_style_set_text_color(&style_scale_label, lv_color_make(180, 180, 180));
    lv_style_set_text_font(&style_scale_label, &lv_font_montserrat_14);

    lv_style_init(&style_zone_label);
    lv_style_set_text_color(&style_zone_label, lv_palette_main(LV_PALETTE_RED));
    lv_style_set_text_font(&style_zone_label, &lv_font_montserrat_14);
}

void gauge_screen_show(void)
{
    if (lvgl_lock(-1))
    {
        if (gauge_screen == NULL)
        {
            gauge_screen = lv_obj_create(NULL);
            lv_obj_set_style_bg_color(gauge_screen, lv_color_black(), 0);
            lv_obj_set_style_bg_opa(gauge_screen, LV_OPA_COVER, 0);

            lv_obj_t *title = lv_label_create(gauge_screen);
            lv_label_set_text(title, "RPM");
            lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
            lv_obj_set_style_text_color(title, lv_color_white(), 0);
            lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 4);

            /* Background track arc (bottom semi circle) */
            arc_bg = lv_arc_create(gauge_screen);
            lv_obj_remove_style_all(arc_bg);
            lv_obj_add_style(arc_bg, &style_bg_arc, 0);
            lv_obj_set_size(arc_bg, 200, 200);
            lv_obj_align(arc_bg, LV_ALIGN_CENTER, 0, GAUGE_Y_OFFSET);
            lv_arc_set_range(arc_bg, GAUGE_MIN, GAUGE_MAX);
            lv_arc_set_value(arc_bg, GAUGE_MAX);
            lv_arc_set_rotation(arc_bg, 45);
            lv_arc_set_bg_angles(arc_bg, 0, 90);

            /* Needle line from center */
            line_needle = lv_line_create(gauge_screen);
            lv_obj_remove_style_all(line_needle);
            lv_obj_add_style(line_needle, &style_needle_line, 0);
            lv_obj_set_size(line_needle, 200, 200);
            lv_obj_align(line_needle, LV_ALIGN_CENTER, 0, GAUGE_Y_OFFSET);
            static lv_point_precise_t start_points[2] = {{GAUGE_CENTER_X, GAUGE_CENTER_Y},
                                                         {GAUGE_CENTER_X, GAUGE_CENTER_Y}};
            lv_line_set_points(line_needle, start_points, 2);

            /* Scale labels around the arc */
            create_scale_labels();

            /* Center value label */
            label_rpm = lv_label_create(gauge_screen);
            lv_label_set_text(label_rpm, "0");
            lv_obj_set_style_text_font(label_rpm, &lv_font_montserrat_16, 0);
            lv_obj_set_style_text_color(label_rpm, lv_color_white(), 0);
            lv_obj_align(label_rpm, LV_ALIGN_CENTER, 0, GAUGE_Y_OFFSET);

            /* Unit label */
            lv_obj_t *label_unit = lv_label_create(gauge_screen);
            lv_label_set_text(label_unit, "RPM");
            lv_obj_set_style_text_font(label_unit, &lv_font_montserrat_14, 0);
            lv_obj_set_style_text_color(label_unit, lv_color_make(150, 150, 150), 0);
            lv_obj_align_to(label_unit, label_rpm, LV_ALIGN_OUT_BOTTOM_MID, 0, 4);

            /* Zone indicator label */
            label_zone = lv_label_create(gauge_screen);
            lv_label_set_text(label_zone, "");
            lv_obj_add_style(label_zone, &style_zone_label, 0);
            lv_obj_align_to(label_zone, label_unit, LV_ALIGN_OUT_BOTTOM_MID, 0, 2);

            /* Back button */
            lv_obj_t *btn_back = lv_btn_create(gauge_screen);
            lv_obj_set_size(btn_back, 90, 30);
            lv_obj_align(btn_back, LV_ALIGN_BOTTOM_LEFT, 10, -10);
            lv_obj_t *back_lbl = lv_label_create(btn_back);
            lv_label_set_text(back_lbl, "Back");
            lv_obj_center(back_lbl);
            lv_obj_add_event_cb(btn_back, gauge_back_cb, LV_EVENT_CLICKED, NULL);

            if (update_timer == NULL)
            {
                update_timer = lv_timer_create(gauge_update_cb, 100, NULL);
            }

            update_needle(0);
            update_zone_label(0);
        }
        lv_scr_load(gauge_screen);
        lvgl_unlock();
    }
}
