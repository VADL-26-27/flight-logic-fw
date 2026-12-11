#ifndef FLIGHT_STATE_LOGIC_H_
#define FLIGHT_STATE_LOGIC_H_
#include <stdint.h>
#include "latch.h"

#define LAUNCH_ACCEL_THRESH 1.5f          /* G */
#define LAUNCH_TIME_THRESH 50u            /* ms */
#define DESCENT_ALTITUDE_THRESH 200.0f    /* ft */
#define DESCENT_TIME_THRESH 100u          /* ms */
#define DEPLOYMENT_ALTITUDE_THRESH 250.0f /* ft above ground */
#define DEPLOYMENT_TIME_THRESH 100u       /* ms */
#define LANDED_VELOCITY_THRESH 2.0f       /* ft/s */
#define LANDED_TIME_THRESH 100U           /* ms */
#define LAUNCH_ALTITUDE_THRESH 200.0f     /* ft */

typedef enum { STANDBY, LAUNCH, DESCENT, DEPLOYMENT, LANDED } State;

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