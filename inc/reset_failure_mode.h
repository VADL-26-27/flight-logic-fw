#ifndef RESET_FAILURE_MODE_H_
#define RESET_FAILURE_MODE_H_

/* Reset failure mode handling: if the MCU resets in flight, resume the flight
 * state, ground reference and log instead of rebooting into STANDBY.
 *
 * Usage in main():
 *   hardwareInit();
 *   rfm_init(&current_flight_state, &maxAltitude, &state, &kalman_filter);
 *   ...
 *   logger_init(&flash);
 *   rfm_wait_for_log_scan();
 *   while (1) {
 *     on each valid IMU packet:
 *       rfm_on_imu_packet(packet);      before updateState()
 *       ... FlightState_Update() ...
 *       rfm_track(previous);            after the state update
 *     rfm_poll();                       once per loop, after logger_poll()
 *   }
 *   On an accepted LOG CLEAR: rfm_clear_in_flight();
 */

#include <stdbool.h>
#include <stdint.h>

#include "flight_state_logic.h"
#include "imu.h"
#include "vn_kalman.h"

extern uint32_t reset_flags; /* RCC->CSR at boot. Inspect in debugger. */
extern bool resumed_flight;  /* Inspect in debugger. */

/* Call right after hardwareInit(). Unlocks the RTC backup registers, records
 * the reset cause, and stores pointers to main's flight data. */
void rfm_init(State *flight_state, float *max_altitude_ft, IMUState *imu_state,
              vn_kf_t *kf);

/* Call right after logger_init(). Runs the flash log scan (blocking, 1 s
 * timeout) and arms the resume decision. */
void rfm_wait_for_log_scan(void);

/* Call for every valid IMU packet, before updateState(). The first packet
 * makes the resume decision using its live pressure. */
void rfm_on_imu_packet(const uint8_t *packet);

/* Call after FlightState_Update(). Keeps the backup registers current and
 * sets/clears the in-flight flag at LAUNCH/LANDED. */
void rfm_track(State previous);

/* Call once per main loop pass. Decides without the IMU after a timeout. */
void rfm_poll(void);

/* True from rfm_wait_for_log_scan() until the resume decision is made. IMU #2
 * samples taken in this window are dropped by main. */
bool rfm_resume_pending(void);

/* Clear the in-flight flag (e.g. after LOG CLEAR). */
void rfm_clear_in_flight(void);

#endif // RESET_FAILURE_MODE_H_