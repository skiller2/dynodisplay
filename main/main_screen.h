#ifndef MAIN_SCREEN_H
#define MAIN_SCREEN_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Build the main screen UI on the given (active) screen object. */
void main_screen_init(lv_obj_t *screen);

/* The main screen object (NULL until main_screen_init has run). */
lv_obj_t *main_screen_get(void);

/* Latest computed RPM (updated by freq_display_task). */
double main_screen_get_current_rpm(void);

/* Scroll container that receives UART status bands (NULL until init). */
extern lv_obj_t *cont_scroll;

/* Load the main screen (caller must hold the LVGL lock). */
void main_screen_show(void);

/* Clear the measurement accumulators and reset the max-values label. */
void reset_measurements(void);

/* Task that turns queued frequency samples into chart/label updates. */
void freq_display_task(void *arg);

#ifdef __cplusplus
}
#endif

#endif /* MAIN_SCREEN_H */