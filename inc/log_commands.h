#ifndef LOG_COMMANDS_H_
#define LOG_COMMANDS_H_

/* Ground-station log commands over USART2 (newline terminated):
 *   LOG STATUS  -> logger status reply
 *   LOG CLEAR   -> erase the log (on the ground only)
 *   LOG DUMP    -> stream the raw log (on the ground only)
 * During a dump the IMU UART (USART1) receive interrupt is off; it is
 * re-enabled when the dump finishes.
 */

#include <stdbool.h>
#include "flight_state_logic.h"

/* Read and answer commands. Call once per main loop pass. */
void log_commands_poll(State flight_state);

/* True while a LOG DUMP is streaming. */
bool log_commands_dump_active(void);

/* Keep a running dump going. Returns true once it has finished and the IMU
 * UART is back on; the caller must then reset its IMU packet sync. */
bool log_commands_dump_poll(void);

#endif // LOG_COMMANDS_H_
