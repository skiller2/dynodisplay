#ifndef GAUGE_SCREEN_H
#define GAUGE_SCREEN_H

#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Initialize the gauge screen module (call once at startup). */
void gauge_screen_init(void);

/* Create (if needed) and load the real-time RPM gauge screen. */
void gauge_screen_show(void);

#ifdef __cplusplus
}
#endif

#endif /* GAUGE_SCREEN_H */
