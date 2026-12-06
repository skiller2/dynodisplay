#ifndef CONF_SCREEN_H
#define CONF_SCREEN_H

#include <stdint.h>
#include "lvgl.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Load persisted configuration from NVS (call once at startup). */
void conf_screen_init(void);

/* Create the configuration screen if needed and load it. */
void conf_screen_show(void);

/* Persisted drivetrain / idle configuration (owned by this module). */
extern int32_t idle_timeout_sec;
extern int32_t cfg_pinion_t;
extern int32_t cfg_spur_gear_t;
extern double cfg_moi;

#ifdef __cplusplus
}
#endif

#endif /* CONF_SCREEN_H */