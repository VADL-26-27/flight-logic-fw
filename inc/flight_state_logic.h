#ifndef FLIGHT_STATE_LOGIC_H_
#define FLIGHT_STATE_LOGIC_H_
#include <stdint.h>
#include "latch.h"
typedef enum { STANDBY, LAUNCH, DESCENT, DEPLOYMENT, LANDED } State;

#define DEPLOYMENT_ALTITUDE_THRESH 100.0f /* ft above ground */

void FlightState_Update(State *current_flight_state, float altitude,
                        float velocity, float accel, float maxAltitude);

/* Fire the deployment charges and enter DEPLOYMENT. */
void FlightState_Deploy(State *current_flight_state);

/* Drop the latches LATCH_HOLD_TIME after firing. Call every main loop pass. */
void FlightState_LatchPoll(void);

extern uint8_t deployed;
extern uint32_t deployed_time;
extern uint8_t oscillate;

#endif // FLIGHT_STATE_LOGIC_H_