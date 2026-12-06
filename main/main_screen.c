#include <time.h>

#include "lvgl.h"

#include "main.h"
#include "main_screen.h"
#include "conf_screen.h"
#include "gauge_screen.h"

#define RANURAS_DECODER 60.0 // is the number of pulses per revolution.
#define DIAMETRO_M 0.043     // Roller diameter in meters. 0.043 m = 43 mm. This is the diameter of the roller used to measure the speed of the vehicle.

static const lv_coord_t rpm_chart_max = 60000;
static const lv_coord_t torque_chart_max = 100;
static const lv_coord_t pot_chart_max = 200;

static lv_obj_t *main_screen = NULL;

lv_obj_t *label_brightness;
lv_obj_t *cont_scroll;
lv_obj_t *label_time;

static lv_obj_t *chart_rpm;
static lv_obj_t *chart_torque;
static lv_obj_t *chart_pot;
static lv_chart_series_t *ser_rpm;
static lv_chart_series_t *ser_torque;
static lv_chart_series_t *ser_pot;
static lv_obj_t *label_max_col1;
static lv_obj_t *label_max_col2;

static double max_rpm = 0, max_torque = 0, max_pot = 0, max_kph = 0;
static double current_rpm = 0;
static double previous_velang = 0.0;
static int64_t previous_stamp = 0;
static bool have_previous = false;



static void time_update_timer_cb(lv_timer_t *timer)
{
    (void)timer;
    time_t now = time(NULL);
    struct tm timeinfo;
    localtime_r(&now, &timeinfo);
    if (label_time == NULL)
    {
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
        if (label_max_col1 != NULL)
        {
            lv_label_set_text(label_max_col1, "--");
        }
        if (label_max_col2 != NULL)
        {
            lv_label_set_text(label_max_col2, "--");
        }
        lvgl_unlock();
    }
}

void slider_event_cb(lv_event_t *e)
{
    lv_event_code_t code = lv_event_get_code(e);
    if (code == LV_EVENT_VALUE_CHANGED)
    {
        lv_obj_t *slider = lv_event_get_target(e);
        int value = lv_slider_get_value(slider);

        lv_label_set_text_fmt(label_brightness, "%d %%", value);
        last_brightness = value;
        if (!display_off)
        {
            bsp_brightness_set_level(value);
        }
        lv_event_stop_bubbling(e);
    }
}

void lvgl_brightness_ui_init(lv_obj_t *parent)
{
    lv_obj_t *obj = lv_obj_create(parent);
    lv_obj_set_size(obj, lv_pct(90), lv_pct(50));
    lv_obj_align(obj, LV_ALIGN_CENTER, 0, 0);

    lv_obj_t *slider = lv_slider_create(obj);

    lv_slider_set_range(slider, 1, 100);
    lv_slider_set_value(slider, 80, LV_ANIM_OFF);

    lv_obj_set_size(slider, lv_pct(90), 20);
    lv_obj_align(slider, LV_ALIGN_CENTER, 0, 0);

    lv_obj_set_style_pad_top(obj, 20, 0);
    lv_obj_set_style_pad_bottom(obj, 20, 0);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_GESTURE_BUBBLE);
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
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_14, 0);
    lv_obj_align(lbl, LV_ALIGN_TOP_LEFT, 2, y);

    lv_obj_t *chart = lv_chart_create(parent);
    lv_obj_set_size(chart, 236, 48);
    lv_obj_align(chart, LV_ALIGN_TOP_LEFT, 2, y + 16);
    lv_chart_set_type(chart, LV_CHART_TYPE_LINE);
    lv_chart_set_point_count(chart, 40);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_Y, 0, maxv);
    lv_chart_set_range(chart, LV_CHART_AXIS_PRIMARY_X, 0, 40);
    *out_series = lv_chart_add_series(chart, color, LV_CHART_AXIS_PRIMARY_Y);
    return chart;
}

static void desc_btn_cb(lv_event_t *e)
{
    (void)e;
    conf_screen_show();
}

static void gauge_btn_cb(lv_event_t *e)
{
    (void)e;
    gauge_screen_show();
}

void main_screen_init(lv_obj_t *screen)
{
    main_screen = screen;

    label_time = lv_label_create(screen);
    lv_obj_set_style_text_font(label_time, &lv_font_montserrat_16, 0);
    lv_obj_align(label_time, LV_ALIGN_TOP_RIGHT, -4, 2);
    lv_label_set_text(label_time, "--:--:--");

    lv_obj_t *btn_clear = lv_btn_create(screen);
    lv_obj_set_size(btn_clear, 70, 25);
    lv_obj_align(btn_clear, LV_ALIGN_TOP_LEFT, 2, 2);
    lv_obj_t *btn_label = lv_label_create(btn_clear);
    lv_obj_set_style_text_font(btn_label, &lv_font_montserrat_14, 0);
    lv_label_set_text(btn_label, "Clear");
    lv_obj_center(btn_label);
    lv_obj_add_event_cb(btn_clear, clear_display_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_desc = lv_btn_create(screen);
    lv_obj_set_size(btn_desc, 70, 25);
    lv_obj_align(btn_desc, LV_ALIGN_TOP_LEFT, 74, 2);
    lv_obj_set_style_bg_color(btn_desc, lv_color_make(255, 0, 0), 0);
    lv_obj_t *btn_desc_label = lv_label_create(btn_desc);
    lv_obj_set_style_text_font(btn_desc_label, &lv_font_montserrat_14, 0);
    lv_label_set_text(btn_desc_label, "Config");
    lv_obj_center(btn_desc_label);
    lv_obj_add_event_cb(btn_desc, desc_btn_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_gauge = lv_btn_create(screen);
    lv_obj_set_size(btn_gauge, 70, 25);
    lv_obj_align(btn_gauge, LV_ALIGN_TOP_LEFT, 146, 2);
    lv_obj_set_style_bg_color(btn_gauge, lv_color_make(0, 120, 255), 0);
    lv_obj_t *btn_gauge_label = lv_label_create(btn_gauge);
    lv_obj_set_style_text_font(btn_gauge_label, &lv_font_montserrat_14, 0);
    lv_label_set_text(btn_gauge_label, "Gauge");
    lv_obj_center(btn_gauge_label);
    lv_obj_add_event_cb(btn_gauge, gauge_btn_cb, LV_EVENT_CLICKED, NULL);

    chart_rpm = create_graph(screen, 28, "RPM", lv_palette_main(LV_PALETTE_ORANGE), rpm_chart_max, &ser_rpm);
    chart_torque = create_graph(screen, 98, "TORQUE", lv_palette_main(LV_PALETTE_TEAL), torque_chart_max, &ser_torque);
    chart_pot = create_graph(screen, 168, "POWER", lv_palette_main(LV_PALETTE_RED), pot_chart_max, &ser_pot);

    label_max_col1 = lv_label_create(screen);
    lv_obj_set_width(label_max_col1, 112);
    lv_obj_set_height(label_max_col1, LV_SIZE_CONTENT);
    lv_obj_align(label_max_col1, LV_ALIGN_TOP_LEFT, 2, 238);
    lv_obj_set_style_text_font(label_max_col1, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(label_max_col1, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(label_max_col1, LV_LABEL_LONG_WRAP);
    lv_label_set_text(label_max_col1, "--");

    label_max_col2 = lv_label_create(screen);
    lv_obj_set_width(label_max_col2, 112);
    lv_obj_set_height(label_max_col2, LV_SIZE_CONTENT);
    lv_obj_align(label_max_col2, LV_ALIGN_TOP_LEFT, 122, 238);
    lv_obj_set_style_text_font(label_max_col2, &lv_font_montserrat_12, 0);
    lv_obj_set_style_text_align(label_max_col2, LV_TEXT_ALIGN_LEFT, 0);
    lv_label_set_long_mode(label_max_col2, LV_LABEL_LONG_WRAP);
    lv_label_set_text(label_max_col2, "--");

    lv_timer_create(time_update_timer_cb, 1000, NULL);
    lv_timer_create((lv_timer_cb_t)idle_timer_cb, 1000, NULL);
}

lv_obj_t *main_screen_get(void)
{
    return main_screen;
}

double main_screen_get_current_rpm(void)
{
    return current_rpm;
}

void main_screen_show(void)
{
    if (main_screen != NULL)
    {
        lv_scr_load(main_screen);
    }
}

void reset_measurements(void)
{
    max_rpm = 0;
    max_torque = 0;
    max_pot = 0;
    max_kph = 0;
    current_rpm = 0;

    previous_velang = 0.0;
    previous_stamp = 0;
    have_previous = false;    
}

void freq_display_task(void *arg)
{
    (void)arg;

    const double PI = 3.14159265358979323846;
    const double HP_WATTS = 745.699872;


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

        // Validar duración de ventana
        if (sd.window_us == 0)
            continue;

        // Duración real programada por RMT
        double window_s =
            (double)sd.window_us / 1000000.0;

        // RPM del rodillo
        double rpm =
            (double)sd.counter * 60.0 /
            (window_s * RANURAS_DECODER);

        current_rpm = rpm;

        // Velocidad angular (rad/s)
        double velang =
            2.0 * PI * rpm / 60.0;

        // Aceleración angular (rad/s²)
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

        // Momento de inercia (kg*m²)
        double moi = cfg_moi / 1000.0;

        // Torque (Nm)
        double torque = moi * acceleration;

        if (torque < 0.0)
            torque = 0.0;

        // Potencia (HP mecánicos)
        double power =
            torque * velang / HP_WATTS;

        // Velocidad superficial del rodillo (km/h)
        double kph =
            DIAMETRO_M * PI * rpm * 0.06;

        // Guardar medición anterior
        previous_velang = velang;
        previous_stamp = sd.stamp;
        have_previous = true;

        // Actualizar máximos
        if (rpm > max_rpm)
            max_rpm = rpm;

        if (torque > max_torque)
            max_torque = torque;

        if (power > max_pot)
            max_pot = power;

        if (kph > max_kph)
            max_kph = kph;

        // Actualizar interfaz
        if (lvgl_lock(-1))
        {
            if (chart_rpm && ser_rpm)
            {
                lv_chart_set_next_value(
                    chart_rpm,
                    ser_rpm,
                    (lv_coord_t)(
                        rpm > rpm_chart_max
                            ? rpm_chart_max
                            : rpm));
            }

            if (chart_torque && ser_torque)
            {
                lv_chart_set_next_value(
                    chart_torque,
                    ser_torque,
                    (lv_coord_t)(
                        torque > torque_chart_max
                            ? torque_chart_max
                            : torque));
            }

            if (chart_pot && ser_pot)
            {
                lv_chart_set_next_value(
                    chart_pot,
                    ser_pot,
                    (lv_coord_t)(
                        power > pot_chart_max
                            ? pot_chart_max
                            : power));
            }

            if (label_max_col1 && label_max_col2)
            {
                int32_t max_motor_rpm =
                    cfg_pinion_t > 0
                        ? (int32_t)(
                            max_rpm *
                            (double)cfg_spur_gear_t /
                            cfg_pinion_t)
                        : 0;

                lv_label_set_text_fmt(
                    label_max_col1,
                    "Max RPM Rolls: %.1f\n"
                    "Max RPM Motor: %ld\n"
                    "Max Km/h: %.1f",
                    max_rpm,
                    (long)max_motor_rpm,
                    max_kph);

                lv_label_set_text_fmt(
                    label_max_col2,
                    "Max Torque Nm: %.2f\n"
                    "Max Power HP: %.2f",
                    max_torque,
                    max_pot);
            }

            lvgl_unlock();
        }
    }
}