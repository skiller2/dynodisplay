#include <stddef.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <time.h>

#include "lvgl.h"
#include "nvs_flash.h"
#include "nvs.h"

#include "main.h"
#include "main_screen.h"
#include "conf_screen.h"

/* -------------------------------------------------------
 * Configuration
 * ------------------------------------------------------- */

#define SCREEN_W 320
#define SCREEN_H 240

#define NVS_NAMESPACE "cfg"
#define NVS_KEY_IDLE_TIMEOUT "idle_timeout"
#define NVS_KEY_PINION "pinion"
#define NVS_KEY_RING "ring"
#define NVS_KEY_MOI "moi"

#define DEFAULT_IDLE_TIMEOUT_SEC 30

#define MOI_MAX 9.999999
#define MOI_DECIMALS 6
#define MOI_INPUT_SIZE 16

/* -------------------------------------------------------
 * Colors
 * ------------------------------------------------------- */

#define COLOR_BG       lv_color_hex(0x080D16)
#define COLOR_CARD     lv_color_hex(0x141E2C)
#define COLOR_BUTTON   lv_color_hex(0x263344)
#define COLOR_BORDER   lv_color_hex(0x344458)

#define COLOR_CYAN     lv_color_hex(0x00D9FF)
#define COLOR_GREEN    lv_color_hex(0x00FFAA)
#define COLOR_RED      lv_color_hex(0xFF354A)

#define COLOR_TEXT     lv_color_hex(0xFFFFFF)
#define COLOR_MUTED    lv_color_hex(0x78889A)

/* -------------------------------------------------------
 * Landscape layout
 * ------------------------------------------------------- */

#define CARD_X 8
#define CARD_W 148

#define IDLE_CARD_Y 35
#define IDLE_CARD_H 75

#define GEAR_CARD_X 164
#define GEAR_CARD_Y 35
#define GEAR_CARD_W 148
#define GEAR_CARD_H 160

#define FOOTER_Y 202

/* -------------------------------------------------------
 * Globals
 * ------------------------------------------------------- */

static lv_obj_t *config_screen = NULL;

static lv_obj_t *idle_value_label = NULL;
static lv_obj_t *timeout_modal = NULL;

static lv_obj_t *moi_modal = NULL;
static lv_obj_t *moi_input_label = NULL;
static lv_obj_t *moi_error_label = NULL;

static lv_obj_t *status_label = NULL;

static lv_obj_t *val_pinion = NULL;
static lv_obj_t *val_ring = NULL;
static lv_obj_t *val_moi = NULL;

static char moi_input[MOI_INPUT_SIZE];

int32_t idle_timeout_sec = DEFAULT_IDLE_TIMEOUT_SEC;

int32_t cfg_pinion_t = 12;
int32_t cfg_spur_gear_t = 48;

double cfg_moi = 0.0627148;

static int32_t selected_idle_timeout =
    DEFAULT_IDLE_TIMEOUT_SEC;

static int32_t saved_idle_timeout;
static int32_t saved_pinion;
static int32_t saved_ring;
static double saved_moi;

/* -------------------------------------------------------
 * Idle options
 * ------------------------------------------------------- */

static const int32_t idle_values[] = {
    0, 5, 10, 15, 30, 60,
    120, 300, 600, 1800, 3600
};

static const char *idle_texts[] = {
    "Never",
    "5 s",
    "10 s",
    "15 s",
    "30 s",
    "60 s",
    "2 min",
    "5 min",
    "10 min",
    "30 min",
    "60 min"
};

#define IDLE_OPTION_COUNT \
    ((int32_t)(sizeof(idle_values) / sizeof(idle_values[0])))

/* -------------------------------------------------------
 * NVS load
 * ------------------------------------------------------- */

static void config_load(void)
{
    nvs_handle_t h;

    if (nvs_open(
            NVS_NAMESPACE,
            NVS_READONLY,
            &h) != ESP_OK)
    {
        return;
    }

    int32_t v = DEFAULT_IDLE_TIMEOUT_SEC;

    if (nvs_get_i32(
            h,
            NVS_KEY_IDLE_TIMEOUT,
            &v) == ESP_OK)
    {
        idle_timeout_sec = v < 0 ? 0 : v;
    }

    int32_t p = cfg_pinion_t;

    if (nvs_get_i32(
            h,
            NVS_KEY_PINION,
            &p) == ESP_OK && p > 0)
    {
        cfg_pinion_t = p;
    }

    int32_t r = cfg_spur_gear_t;

    if (nvs_get_i32(
            h,
            NVS_KEY_RING,
            &r) == ESP_OK && r > 0)
    {
        cfg_spur_gear_t = r;
    }

    int32_t m = (int32_t)(cfg_moi * 1000000.0);

    if (nvs_get_i32(
            h,
            NVS_KEY_MOI,
            &m) == ESP_OK && m >= 0)
    {
        cfg_moi = (double)m / 1000000.0;
    }

    nvs_close(h);
}

/* -------------------------------------------------------
 * NVS save
 * ------------------------------------------------------- */

static bool config_save_all(void)
{
    nvs_handle_t h;

    if (nvs_open(
            NVS_NAMESPACE,
            NVS_READWRITE,
            &h) != ESP_OK)
    {
        return false;
    }

    esp_err_t err = nvs_set_i32(
        h,
        NVS_KEY_IDLE_TIMEOUT,
        idle_timeout_sec
    );

    if (err == ESP_OK)
    {
        err = nvs_set_i32(
            h,
            NVS_KEY_PINION,
            cfg_pinion_t
        );
    }

    if (err == ESP_OK)
    {
        err = nvs_set_i32(
            h,
            NVS_KEY_RING,
            cfg_spur_gear_t
        );
    }

    if (err == ESP_OK)
    {
        err = nvs_set_i32(
            h,
            NVS_KEY_MOI,
            (int32_t)llround(cfg_moi * 1000000.0)
        );
    }

    if (err == ESP_OK)
    {
        err = nvs_commit(h);
    }

    nvs_close(h);

    return err == ESP_OK;
}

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

    lv_obj_set_style_text_font(label, font, 0);
    lv_obj_set_style_text_color(label, color, 0);

    return label;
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

    if (text && text[0])
    {
        lv_obj_t *label = create_label(
            btn,
            text,
            &lv_font_montserrat_12,
            fg
        );

        lv_obj_center(label);
    }

    return btn;
}

/* -------------------------------------------------------
 * Value labels
 * ------------------------------------------------------- */

static void config_update_value_labels(void)
{
    if (val_pinion)
    {
        lv_label_set_text_fmt(
            val_pinion,
            "%ld",
            (long)cfg_pinion_t
        );
    }

    if (val_ring)
    {
        lv_label_set_text_fmt(
            val_ring,
            "%ld",
            (long)cfg_spur_gear_t
        );
    }

    if (val_moi)
    {
        lv_label_set_text_fmt(
            val_moi,
            "%.6f",
            cfg_moi
        );
    }
}

static void update_idle_label(void)
{
    if (!idle_value_label)
        return;

    if (selected_idle_timeout == 0)
    {
        lv_label_set_text(idle_value_label, "Never");
    }
    else if (selected_idle_timeout < 120)
    {
        lv_label_set_text_fmt(
            idle_value_label,
            "%ld s",
            (long)selected_idle_timeout
        );
    }
    else
    {
        lv_label_set_text_fmt(
            idle_value_label,
            "%ld min",
            (long)(selected_idle_timeout / 60)
        );
    }
}

/* -------------------------------------------------------
 * Stepper callback
 * ------------------------------------------------------- */

static void stepper_cb(lv_event_t *e)
{
    intptr_t code =
        (intptr_t)lv_event_get_user_data(e);

    int param = (int)(code / 2);
    int dir = (int)(code % 2);

    if (param == 0)
    {
        cfg_pinion_t += dir ? 1 : -1;

        if (cfg_pinion_t < 1)
            cfg_pinion_t = 1;

        if (cfg_pinion_t > 100)
            cfg_pinion_t = 100;
    }
    else if (param == 1)
    {
        cfg_spur_gear_t += dir ? 1 : -1;

        if (cfg_spur_gear_t < 1)
            cfg_spur_gear_t = 1;

        if (cfg_spur_gear_t > 100)
            cfg_spur_gear_t = 100;
    }

    config_update_value_labels();
}

/* -------------------------------------------------------
 * Compact stepper row
 * ------------------------------------------------------- */

static void create_stepper_row(
    lv_obj_t *parent,
    int y,
    const char *name,
    int param,
    lv_obj_t **out_val)
{
    lv_obj_t *label = create_label(
        parent,
        name,
        &lv_font_montserrat_12,
        COLOR_TEXT
    );

    lv_obj_set_pos(label, 8, y);

    lv_obj_t *minus = create_button(
        parent,
        "-",
        8, y + 15, 28, 24,
        COLOR_BUTTON,
        COLOR_CYAN
    );

    lv_obj_add_event_cb(
        minus,
        stepper_cb,
        LV_EVENT_CLICKED,
        (void *)(intptr_t)(param * 2)
    );

    lv_obj_t *val = create_label(
        parent,
        "0",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_width(val, 65);

    lv_obj_set_style_text_align(
        val,
        LV_TEXT_ALIGN_CENTER,
        0
    );

    lv_obj_set_pos(val, 40, y + 19);

    lv_obj_t *plus = create_button(
        parent,
        "+",
        112, y + 15, 28, 24,
        COLOR_BUTTON,
        COLOR_GREEN
    );

    lv_obj_add_event_cb(
        plus,
        stepper_cb,
        LV_EVENT_CLICKED,
        (void *)(intptr_t)(param * 2 + 1)
    );

    if (out_val)
        *out_val = val;
}

/* -------------------------------------------------------
 * Modal helper
 * ------------------------------------------------------- */

static lv_obj_t *create_modal(const char *title)
{
    lv_obj_t *modal = lv_obj_create(config_screen);

    lv_obj_set_size(
        modal,
        SCREEN_W,
        SCREEN_H
    );

    lv_obj_set_pos(modal, 0, 0);

    lv_obj_set_style_bg_color(
        modal,
        COLOR_BG,
        0
    );

    lv_obj_set_style_bg_opa(
        modal,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_border_width(modal, 0, 0);
    lv_obj_set_style_radius(modal, 0, 0);
    lv_obj_set_style_pad_all(modal, 0, 0);

    lv_obj_set_scrollable(modal, false);

    lv_obj_t *heading = create_label(
        modal,
        title,
        &lv_font_montserrat_14,
        COLOR_CYAN
    );

    lv_obj_align(
        heading,
        LV_ALIGN_TOP_MID,
        0,
        8
    );

    lv_obj_move_foreground(modal);

    return modal;
}

/* -------------------------------------------------------
 * Timeout modal
 * ------------------------------------------------------- */

static void timeout_modal_close(void)
{
    if (timeout_modal)
    {
        lv_obj_t *modal = timeout_modal;

        timeout_modal = NULL;

        lv_obj_delete_async(modal);
    }
}

static void timeout_option_cb(lv_event_t *e)
{
    intptr_t index =
        (intptr_t)lv_event_get_user_data(e);

    if (index >= 0 && index < IDLE_OPTION_COUNT)
    {
        selected_idle_timeout = idle_values[index];
        update_idle_label();
    }

    timeout_modal_close();
}

static void timeout_cancel_cb(lv_event_t *e)
{
    (void)e;
    timeout_modal_close();
}

static void timeout_open_cb(lv_event_t *e)
{
    (void)e;

    if (timeout_modal)
        return;

    timeout_modal = create_modal("DISPLAY TIMEOUT");

    lv_obj_t *list = create_card(
        timeout_modal,
        8,
        32,
        304,
        160
    );

    lv_obj_set_style_pad_all(list, 6, 0);
    lv_obj_set_style_pad_row(list, 4, 0);

    lv_obj_set_flex_flow(
        list,
        LV_FLEX_FLOW_COLUMN
    );

    lv_obj_set_scrollable(list, true);

    lv_obj_set_scroll_dir(
        list,
        LV_DIR_VER
    );

    lv_obj_t *selected_btn = NULL;

    for (int i = 0; i < IDLE_OPTION_COUNT; i++)
    {
        bool selected =
            selected_idle_timeout == idle_values[i];

        lv_obj_t *btn = lv_button_create(list);

        lv_obj_set_size(
            btn,
            lv_pct(100),
            30
        );

        lv_obj_set_style_min_height(btn, 30, 0);

        lv_obj_set_style_bg_color(
            btn,
            selected ? COLOR_CYAN : COLOR_BUTTON,
            0
        );

        lv_obj_set_style_radius(btn, 5, 0);
        lv_obj_set_style_border_width(btn, 0, 0);
        lv_obj_set_style_shadow_width(btn, 0, 0);
        lv_obj_set_style_pad_all(btn, 0, 0);

        lv_obj_set_scrollable(btn, false);

        lv_obj_t *label = create_label(
            btn,
            idle_texts[i],
            &lv_font_montserrat_12,
            selected ? COLOR_BG : COLOR_TEXT
        );

        lv_obj_center(label);

        lv_obj_add_event_cb(
            btn,
            timeout_option_cb,
            LV_EVENT_CLICKED,
            (void *)(intptr_t)i
        );

        if (selected)
            selected_btn = btn;
    }

    if (selected_btn)
    {
        lv_obj_update_layout(list);

        lv_obj_scroll_to_view(
            selected_btn,
            LV_ANIM_OFF
        );
    }

    lv_obj_t *cancel = create_button(
        timeout_modal,
        "Cancel",
        106, 201, 108, 30,
        COLOR_BUTTON,
        COLOR_TEXT
    );

    lv_obj_add_event_cb(
        cancel,
        timeout_cancel_cb,
        LV_EVENT_CLICKED,
        NULL
    );
}

/* -------------------------------------------------------
 * MoI modal helpers
 * ------------------------------------------------------- */

static void moi_modal_close(void)
{
    if (moi_modal)
    {
        lv_obj_t *modal = moi_modal;

        moi_modal = NULL;
        moi_input_label = NULL;
        moi_error_label = NULL;

        lv_obj_delete_async(modal);
    }
}

static void moi_update_input(void)
{
    if (moi_input_label)
    {
        lv_label_set_text(
            moi_input_label,
            moi_input
        );
    }

    if (moi_error_label)
    {
        lv_label_set_text(
            moi_error_label,
            ""
        );
    }
}

/* -------------------------------------------------------
 * MoI keypad callback
 * ------------------------------------------------------- */

static void moi_key_cb(lv_event_t *e)
{
    intptr_t key =
        (intptr_t)lv_event_get_user_data(e);

    size_t len = strlen(moi_input);

    if (key >= 0 && key <= 9)
    {
        if (len >= MOI_INPUT_SIZE - 1)
            return;

        char *dot = strchr(moi_input, '.');

        if (!dot && len >= 1)
        {
            if (len == 1 && moi_input[0] == '0')
            {
                moi_input[0] = '0' + key;
                moi_update_input();
            }

            return;
        }

        if (dot && strlen(dot + 1) >= MOI_DECIMALS)
            return;

        moi_input[len] = '0' + key;
        moi_input[len + 1] = '\0';
    }
    else if (key == 10)
    {
        if (!strchr(moi_input, '.'))
        {
            if (len == 0)
            {
                strcpy(moi_input, "0.");
            }
            else if (len < MOI_INPUT_SIZE - 1)
            {
                moi_input[len] = '.';
                moi_input[len + 1] = '\0';
            }
        }
    }
    else if (key == 11)
    {
        if (len > 0)
            moi_input[len - 1] = '\0';

        if (moi_input[0] == '\0')
            strcpy(moi_input, "0");
    }
    else if (key == 12)
    {
        strcpy(moi_input, "0");
    }

    moi_update_input();
}

/* -------------------------------------------------------
 * MoI cancel
 * ------------------------------------------------------- */

static void moi_cancel_cb(lv_event_t *e)
{
    (void)e;
    moi_modal_close();
}

/* -------------------------------------------------------
 * MoI confirm
 * ------------------------------------------------------- */

static void moi_confirm_cb(lv_event_t *e)
{
    (void)e;

    char *end = NULL;

    double value = strtod(moi_input, &end);

    if (end == moi_input ||
        *end != '\0' ||
        !isfinite(value) ||
        value < 0.0 ||
        value > MOI_MAX)
    {
        if (moi_error_label)
        {
            lv_label_set_text(
                moi_error_label,
                "Invalid value"
            );
        }

        return;
    }

    cfg_moi =
        round(value * 1000000.0) / 1000000.0;

    config_update_value_labels();

    moi_modal_close();
}

/* -------------------------------------------------------
 * Keypad button
 * ------------------------------------------------------- */

static void create_moi_key(
    lv_obj_t *parent,
    const char *text,
    int code,
    int x,
    int y,
    int w,
    int h,
    lv_color_t bg,
    lv_color_t fg)
{
    lv_obj_t *btn = create_button(
        parent,
        text,
        x, y, w, h,
        bg, fg
    );

    lv_obj_add_event_cb(
        btn,
        moi_key_cb,
        LV_EVENT_CLICKED,
        (void *)(intptr_t)code
    );
}

/* -------------------------------------------------------
 * MoI numeric modal
 * ------------------------------------------------------- */

static void moi_open_cb(lv_event_t *e)
{
    (void)e;

    if (moi_modal)
        return;

    snprintf(
        moi_input,
        sizeof(moi_input),
        "%.6f",
        cfg_moi
    );

    moi_modal = create_modal("MOMENT OF INERTIA");

    /* Input display */

    lv_obj_t *display = create_card(
        moi_modal,
        10, 35, 124, 48
    );

    moi_input_label = create_label(
        display,
        moi_input,
        &lv_font_montserrat_16,
        COLOR_CYAN
    );

    lv_obj_center(moi_input_label);

    /* Error label */

    moi_error_label = create_label(
        moi_modal,
        "",
        &lv_font_montserrat_12,
        COLOR_RED
    );

    lv_obj_set_pos(
        moi_error_label,
        10,
        88
    );

    /* Numeric keypad */

    static const char *keys[12] = {
        "7", "8", "9",
        "4", "5", "6",
        "1", "2", "3",
        ".", "0", LV_SYMBOL_BACKSPACE
    };

    static const int codes[12] = {
        7, 8, 9,
        4, 5, 6,
        1, 2, 3,
        10, 0, 11
    };

    const int key_w = 52;
    const int key_h = 42;

    const int start_x = 146;
    const int start_y = 35;

    const int gap_x = 5;
    const int gap_y = 5;

    for (int i = 0; i < 12; i++)
    {
        int row = i / 3;
        int col = i % 3;

        int x = start_x + col * (key_w + gap_x);
        int y = start_y + row * (key_h + gap_y);

        lv_color_t fg = COLOR_TEXT;

        if (codes[i] == 10)
            fg = COLOR_CYAN;

        if (codes[i] == 11)
            fg = COLOR_RED;

        create_moi_key(
            moi_modal,
            keys[i],
            codes[i],
            x, y,
            key_w, key_h,
            COLOR_BUTTON,
            fg
        );
    }

    /* Action buttons */

    lv_obj_t *clear = create_button(
        moi_modal,
        "Clear",
        10, 115, 124, 30,
        COLOR_BUTTON,
        COLOR_RED
    );

    lv_obj_add_event_cb(
        clear,
        moi_key_cb,
        LV_EVENT_CLICKED,
        (void *)(intptr_t)12
    );

    lv_obj_t *cancel = create_button(
        moi_modal,
        "Cancel",
        10, 153, 124, 30,
        COLOR_BUTTON,
        COLOR_TEXT
    );

    lv_obj_add_event_cb(
        cancel,
        moi_cancel_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *ok = create_button(
        moi_modal,
        "OK",
        10, 191, 124, 35,
        COLOR_GREEN,
        COLOR_BG
    );

    lv_obj_add_event_cb(
        ok,
        moi_confirm_cb,
        LV_EVENT_CLICKED,
        NULL
    );
}

/* -------------------------------------------------------
 * MoI row
 * ------------------------------------------------------- */

static void create_moi_row(
    lv_obj_t *parent,
    int y)
{
    lv_obj_t *label = create_label(
        parent,
        "MoI",
        &lv_font_montserrat_12,
        COLOR_TEXT
    );

    lv_obj_set_pos(label, 8, y);

    lv_obj_t *btn = create_button(
        parent,
        "",
        8, y + 15, 132, 24,
        COLOR_BUTTON,
        COLOR_CYAN
    );

    val_moi = create_label(
        btn,
        "",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_align(
        val_moi,
        LV_ALIGN_CENTER,
        -7, 0
    );

    lv_obj_add_event_cb(
        btn,
        moi_open_cb,
        LV_EVENT_CLICKED,
        NULL
    );
}

/* -------------------------------------------------------
 * Back
 * ------------------------------------------------------- */

static void config_back_cb(lv_event_t *e)
{
    (void)e;

    idle_timeout_sec = saved_idle_timeout;
    selected_idle_timeout = saved_idle_timeout;

    cfg_pinion_t = saved_pinion;
    cfg_spur_gear_t = saved_ring;
    cfg_moi = saved_moi;

    main_screen_show();
}

/* -------------------------------------------------------
 * Save
 * ------------------------------------------------------- */

static void config_save_cb(lv_event_t *e)
{
    (void)e;

    int32_t previous_idle_timeout = idle_timeout_sec;

    idle_timeout_sec = selected_idle_timeout;

    if (!config_save_all())
    {
        idle_timeout_sec = previous_idle_timeout;

        if (status_label)
        {
            lv_label_set_text(
                status_label,
                "Error saving configuration"
            );
        }

        return;
    }

    saved_idle_timeout = idle_timeout_sec;
    saved_pinion = cfg_pinion_t;
    saved_ring = cfg_spur_gear_t;
    saved_moi = cfg_moi;

    reset_measurements();

    last_touch_time = time(NULL);

    main_screen_show();
}

/* -------------------------------------------------------
 * Header
 * ------------------------------------------------------- */

static void create_header(lv_obj_t *parent)
{
    lv_obj_t *title = create_label(
        parent,
        "CONFIGURATION",
        &lv_font_montserrat_14,
        COLOR_CYAN
    );

    lv_obj_align(
        title,
        LV_ALIGN_TOP_MID,
        0,
        8
    );

    lv_obj_t *line = lv_obj_create(parent);

    lv_obj_set_size(line, 64, 2);

    lv_obj_align(
        line,
        LV_ALIGN_TOP_MID,
        0,
        28
    );

    lv_obj_set_style_bg_color(
        line,
        COLOR_CYAN,
        0
    );

    lv_obj_set_style_bg_opa(
        line,
        LV_OPA_COVER,
        0
    );

    lv_obj_set_style_border_width(line, 0, 0);
    lv_obj_set_style_radius(line, 1, 0);
    lv_obj_set_style_pad_all(line, 0, 0);

    lv_obj_set_scrollable(line, false);
}

/* -------------------------------------------------------
 * Display timeout card
 * ------------------------------------------------------- */

static void create_idle_card(lv_obj_t *parent)
{
    lv_obj_t *card = create_card(
        parent,
        CARD_X,
        IDLE_CARD_Y,
        CARD_W,
        IDLE_CARD_H
    );

    lv_obj_t *title = create_label(
        card,
        "DISPLAY TIMEOUT",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_pos(title, 8, 8);

    lv_obj_t *btn = create_button(
        card,
        "",
        8, 32, 132, 32,
        COLOR_BUTTON,
        COLOR_TEXT
    );

    idle_value_label = create_label(
        btn,
        "",
        &lv_font_montserrat_14,
        COLOR_TEXT
    );

    lv_obj_align(
        idle_value_label,
        LV_ALIGN_LEFT_MID,
        8, 0
    );

    lv_obj_t *arrow = create_label(
        btn,
        LV_SYMBOL_RIGHT,
        &lv_font_montserrat_14,
        COLOR_CYAN
    );

    lv_obj_align(
        arrow,
        LV_ALIGN_RIGHT_MID,
        -8, 0
    );

    lv_obj_add_event_cb(
        btn,
        timeout_open_cb,
        LV_EVENT_CLICKED,
        NULL
    );
}

/* -------------------------------------------------------
 * Mechanical settings card
 * ------------------------------------------------------- */

static void create_gear_card(lv_obj_t *parent)
{
    lv_obj_t *card = create_card(
        parent,
        GEAR_CARD_X,
        GEAR_CARD_Y,
        GEAR_CARD_W,
        GEAR_CARD_H
    );

    lv_obj_t *title = create_label(
        card,
        "MECHANICAL",
        &lv_font_montserrat_12,
        COLOR_CYAN
    );

    lv_obj_set_pos(title, 8, 8);

    /*
     * Compact spacing for landscape.
     */

    create_stepper_row(
        card,
        28,
        "Pinion",
        0,
        &val_pinion
    );

    create_stepper_row(
        card,
        72,
        "Ring",
        1,
        &val_ring
    );

    create_moi_row(
        card,
        116
    );
}

/* -------------------------------------------------------
 * Footer
 * ------------------------------------------------------- */

static void create_footer(lv_obj_t *parent)
{
    status_label = create_label(
        parent,
        "",
        &lv_font_montserrat_12,
        COLOR_RED
    );

    lv_obj_align(
        status_label,
        LV_ALIGN_TOP_LEFT,
        8,
        178
    );

    lv_obj_t *back = create_button(
        parent,
        "Back",
        8, FOOTER_Y, 148, 30,
        COLOR_BUTTON,
        COLOR_TEXT
    );

    lv_obj_add_event_cb(
        back,
        config_back_cb,
        LV_EVENT_CLICKED,
        NULL
    );

    lv_obj_t *save = create_button(
        parent,
        "Save",
        164, FOOTER_Y, 148, 30,
        COLOR_GREEN,
        COLOR_BG
    );

    lv_obj_add_event_cb(
        save,
        config_save_cb,
        LV_EVENT_CLICKED,
        NULL
    );
}

/* -------------------------------------------------------
 * Init
 * ------------------------------------------------------- */

void conf_screen_init(void)
{
    config_load();
}

/* -------------------------------------------------------
 * Show
 * ------------------------------------------------------- */

void conf_screen_show(void)
{
    if (!lvgl_lock(-1))
        return;

    config_load();

    saved_idle_timeout = idle_timeout_sec;
    saved_pinion = cfg_pinion_t;
    saved_ring = cfg_spur_gear_t;
    saved_moi = cfg_moi;

    selected_idle_timeout = idle_timeout_sec;

    if (config_screen == NULL)
    {
        config_screen = lv_obj_create(NULL);

        lv_obj_set_style_bg_color(
            config_screen,
            COLOR_BG,
            0
        );

        lv_obj_set_style_bg_opa(
            config_screen,
            LV_OPA_COVER,
            0
        );

        lv_obj_set_style_border_width(
            config_screen,
            0,
            0
        );

        lv_obj_set_style_pad_all(
            config_screen,
            0,
            0
        );

        lv_obj_set_scrollable(
            config_screen,
            false
        );

        create_header(config_screen);
        create_idle_card(config_screen);
        create_gear_card(config_screen);
        create_footer(config_screen);
    }

    timeout_modal_close();
    moi_modal_close();

    update_idle_label();
    config_update_value_labels();

    if (status_label)
    {
        lv_label_set_text(status_label, "");
    }

    lv_screen_load(config_screen);

    lvgl_unlock();
}