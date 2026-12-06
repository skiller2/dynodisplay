#include <stddef.h>
#include <stdint.h>

#include "lvgl.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "main.h"
#include "main_screen.h"
#include "conf_screen.h"

#define NVS_NAMESPACE "cfg"
#define NVS_KEY_IDLE_TIMEOUT "idle_timeout"
#define NVS_KEY_PINION "pinion"
#define NVS_KEY_RING "ring"
#define NVS_KEY_MOI "moi"
#define DEFAULT_IDLE_TIMEOUT_SEC 30

static lv_obj_t *config_screen = NULL;
static lv_obj_t *idle_roller = NULL;

int32_t idle_timeout_sec = DEFAULT_IDLE_TIMEOUT_SEC;

int32_t cfg_pinion_t = 12;
int32_t cfg_spur_gear_t = 48;
double cfg_moi = 0.0627148;

static lv_obj_t *val_pinion = NULL;
static lv_obj_t *val_ring = NULL;
static lv_obj_t *val_moi = NULL;

static const int32_t idle_values[] = {0, 5, 10, 15, 30, 60, 120, 300, 600, 1800, 3600};
#define IDLE_OPTION_COUNT ((int32_t)(sizeof(idle_values) / sizeof(idle_values[0])))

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
        int32_t p = cfg_pinion_t;
        if (nvs_get_i32(h, NVS_KEY_PINION, &p) == ESP_OK && p > 0)
        {
            cfg_pinion_t = p;
        }
        int32_t c = cfg_spur_gear_t;
        if (nvs_get_i32(h, NVS_KEY_RING, &c) == ESP_OK && c > 0)
        {
            cfg_spur_gear_t = c;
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
        nvs_set_i32(h, NVS_KEY_PINION, cfg_pinion_t);
        nvs_set_i32(h, NVS_KEY_RING, cfg_spur_gear_t);
        nvs_set_i32(h, NVS_KEY_MOI, (int32_t)(cfg_moi * 1000000.0));
        nvs_commit(h);
        nvs_close(h);
    }
}

static void config_back_cb(lv_event_t *e)
{
    (void)e;
    if (lvgl_lock(-1))
    {
        config_load();
        main_screen_show();
        lvgl_unlock();
    }
}

static void config_update_value_labels(void)
{
    if (val_pinion)
    {
        lv_label_set_text_fmt(val_pinion, "%ld", (long)cfg_pinion_t);
    }
    if (val_ring)
    {
        lv_label_set_text_fmt(val_ring, "%ld", (long)cfg_spur_gear_t);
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
            cfg_pinion_t += dir ? 1 : -1;
            if (cfg_pinion_t < 1) cfg_pinion_t = 1;
            if (cfg_pinion_t > 100) cfg_pinion_t = 100;
        }
        else if (param == 1)
        {
            cfg_spur_gear_t += dir ? 1 : -1;
            if (cfg_spur_gear_t < 1) cfg_spur_gear_t = 1;
            if (cfg_spur_gear_t > 100) cfg_spur_gear_t = 100;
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
        main_screen_show();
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

void conf_screen_init(void)
{
    config_load();
}

void conf_screen_show(void)
{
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