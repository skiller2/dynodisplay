#ifndef FREQUENCY_COUNT_H
#define FREQUENCY_COUNT_H

#include <stdint.h>
#include "driver/pulse_cnt.h"
#include "driver/rmt_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
    gpio_num_t pcnt_gpio;                   ///< count events on this GPIO
    pcnt_unit_handle_t pcnt_unit;           ///< PCNT unit handle for counting
    pcnt_channel_handle_t pcnt_channel;     ///< PCNT channel handle for counting
    gpio_num_t rmt_gpio;                    ///< used by RMT to define a sampling window
    rmt_channel_handle_t rmt_channel;       ///< The RMT channel handle to use
    uint8_t rmt_clk_div;                    ///< RMT clock divider
    uint8_t rmt_max_blocks;                 ///< Maximum number of RMT RAM blocks
    float sampling_period_seconds;          ///< time (in seconds) between start of adjacent samples
    float sampling_window_seconds;          ///< sample window length (in seconds)
    uint16_t filter_length;                 ///< counter filter length
    void (*window_start_callback)(void);    ///< called just prior to starting a sampling window
    void (*frequency_update_callback)(double hz);  ///< called each time a frequency is determined
} frequency_count_configuration_t;

/**
 * @brief Task function - pass this to xTaskCreate with a pointer to an instance of frequency_count_configuration_t as the parameter.
 */
void frequency_count_task_function(void * pvParameter);

void init_counter(void);

#ifdef __cplusplus
}
#endif

#endif // FREQUENCY_COUNT