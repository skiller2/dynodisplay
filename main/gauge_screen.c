#include "lvgl.h"

#include "main.h"
#include "main_screen.h"
#include "gauge_screen.h"

#define GAUGE_MAX 10000

static lv_obj_t *gauge_screen = NULL;
static lv_obj_t *arc = NULL;
static lv_obj_t *label_rpm = NULL;
static lv_timer_t *update_timer = NULL;

static void gauge_update_cb(lv_timer_t *timer)
{
    (void)timer;
    double rpm = main_screen_get_current_rpm();
    int32_t value = (int32_t)(rpm > GAUGE_MAX ? GAUGE_MAX : (rpm < 0 ? 0 : rpm));
    if (lvgl_lock(-1))
    {
        if (arc)
            lv_arc_set_value(arc, value);
        if (label_rpm)
            lv_label_set_text_fmt(label_rpm, "RPM: %.0f", rpm > 0 ? rpm : 0);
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

void gauge_screen_init(void)
{
    (void)0;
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
            lv_label_set_text(title, "RPM Gauge");
            lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 4);

            arc = lv_arc_create(gauge_screen);
            lv_obj_set_size(arc, 180, 180);
            lv_obj_center(arc);
            lv_arc_set_range(arc, 0, GAUGE_MAX);
            lv_arc_set_value(arc, 0);

            label_rpm = lv_label_create(gauge_screen);
            lv_label_set_text(label_rpm, "RPM: 0");
            lv_obj_set_style_text_font(label_rpm, &lv_font_montserrat_16, 0);
            lv_obj_align(label_rpm, LV_ALIGN_CENTER, 0, 10);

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
        }
        lv_scr_load(gauge_screen);
        lvgl_unlock();
    }
}
