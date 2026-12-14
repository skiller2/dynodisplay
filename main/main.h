#ifndef MAIN_H_
#define MAIN_H_
#include <stdbool.h>
#include <time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#define DIAMETRO_M 0.043     // Roller diameter in meters. 0.043 m = 43 mm. This is the diameter of the roller used to measure the speed of the vehicle.


extern QueueHandle_t xQueueRPM;

/* LVGL / display helpers shared across modules. */
bool lvgl_lock(int timeout_ms);
void lvgl_unlock(void);
void bsp_brightness_set_level(int level);
void display_set_off(bool off);
void idle_timer_cb(void *timer);

extern bool display_off;
extern int last_brightness;
extern time_t last_touch_time;

typedef struct
{
  int64_t stamp;
  uint32_t counter;
  uint32_t window_us;

} sensor_data_t;



#define GPIO_SIGNAL_INPUT (GPIO_NUM_9)  //GPIO number (IOxx) from which to read frequency signal.
#define GPIO_RMT_GATE     (GPIO_NUM_17) //GPIO number (IOxx) which is used internally to provide the pulse counter with a sampling window

// internal signals for GPIO constant levels
#define GPIO_CONSTANT_LOW   0x30
#define GPIO_CONSTANT_HIGH  0x38

#define PCNT_UNIT         (0)
#define RMT_MAX_BLOCKS    (2)   // allow up to 2 * 48 * (2 * 32767) RMT periods in window
#define RMT_CLK_DIV       160   // results in 2us steps (80MHz / 160 = 0.5 MHz
//#define RMT_CLK_DIV       20    // results in 0.25us steps (80MHz / 20 = 4 MHz
//#define RMT_CLK_DIV       1     // results in 25ns steps (80MHz / 2 / 1 = 40 MHz)


// The counter is signed 16-bit, so maximum positive value is 32767
// The filter is unsigned 10-bit, maximum value is 1023. Use full period of maximum frequency.
// For higher expected frequencies, the sample period and filter must be reduced.


#define MAX_FREQ_DISPLAY_HZ 40000  // maximum frequency shown on chart/label (uint32_t)


// suitable up to 16,383.5 Hz
//#define WINDOW_DURATION 10.0  // seconds
//#define FILTER_LENGTH 1023  // APB @ 80MHz, limits to < 39,100 Hz

// suitable up to 163,835 Hz
//#define WINDOW_LENGTH 0.1  // seconds
//#define FILTER_LENGTH 122  // APB @ 80MHz, limits to < 655,738 Hz

// suitable up to 1,638,350 Hz
//#define WINDOW_LENGTH 0.01  // seconds
//#define FILTER_LENGTH 12  // APB @ 80MHz, limits to < 3,333,333 Hz

// suitable up to 16,383,500 Hz - no filter
//#define WINDOW_LENGTH 0.001  // seconds
//#define FILTER_LENGTH 0  // APB @ 80MHz, limits to < 40 MHz
// RMT symbols per memory block (ESP32-S3 has 48 words per RMT memory block)
#define RMT_SYMBOLS_PER_BLOCK 48




#define SAMPLE_PERIOD_MS      10   // sample period in milliseconds, probar 50
#define ENCODER_SLOTS         60
#define FILTER_LENGTH         1023   //#define FILTER_LENGTH 1023  // APB @ 80MHz, limits to < 39,100 Hz

//#define ACCEL_SAMPLES         5
//#define DISPLAY_UPDATE_MS     100
//#define STOP_TIMEOUT_MS       300


#define SAMPLE_PERIOD          ((float)SAMPLE_PERIOD_MS / 1000.0)   //Convert to seconds



#endif /* MAIN_H_ */