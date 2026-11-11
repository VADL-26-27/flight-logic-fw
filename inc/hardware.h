#ifndef HARDWARE_H_
#define HARDWARE_H_

#include "stm32f4xx.h"
#include "stm32f413xx.h"
#include <stdint.h>
#include <stdbool.h>

void hardwareInit(void);

/* Toggle the status LED (PA0) every 200 ms while enable is nonzero.
 * Call once per main loop pass. */
void led_blink_poll(uint8_t enable);
#endif // HARDWARE_H_