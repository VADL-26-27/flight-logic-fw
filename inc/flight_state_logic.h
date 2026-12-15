#ifndef FLIGHT_STATE_LOGIC_H_
#define FLIGHT_STATE_LOGIC_H_
#include <stdint.h>
#include "latch.h"
typedef enum { STANDBY, LAUNCH, DESCENT, DEPLOYMENT, LANDED } State;

#define LAUNCH_ACCEL_THRESH 2.0f          /* G */
#define LAUNCH_TIME_THRESH 100u           /* ms */
#define DESCENT_ALTITUDE_THRESH 50.0f    /* ft */
#define DESCENT_TIME_THRESH 100u          /* ms */
#define DEPLOYMENT_ALTITUDE_THRESH 250.0f /* ft above ground */
#define DEPLOYMENT_TIME_THRESH 100u       /* ms */
#define LANDED_VELOCITY_THRESH 2.0f       /* ft/s */
#define LANDED_TIME_THRESH 100U           /* ms */
#define LAUNCH_ALTITUDE_THRESH 100.0f       /* ft */

#define LED_DELAY 200U /* ms */

void FlightState_Update(State *current_flight_state, float altitude,
                        float velocity, float accel, float maxAltitude);

/* Fire the deployment charges and enter DEPLOYMENT. */
void FlightState_Deploy(State *current_flight_state);

extern uint8_t deployed;
extern uint32_t deployed_time;
extern uint8_t oscillate;

#endif // FLIGHT_STATE_LOGIC_H_