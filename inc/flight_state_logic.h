#ifndef FLIGHT_STATE_LOGIC_H_
#define FLIGHT_STATE_LOGIC_H_
#include <stdint.h>
#include "latch.h"

#define LAUNCH_ACCEL_THRESH 2.0f          /* G */
#define LAUNCH_TIME_THRESH 50u            /* ms */
#define DESCENT_ALTITUDE_THRESH 50.0f    /* ft */
#define DESCENT_TIME_THRESH 100u          /* ms */
#define DEPLOYMENT_ALTITUDE_THRESH 250.0f /* ft above ground */
#define DEPLOYMENT_TIME_THRESH 100u       /* ms */
#define LANDED_VELOCITY_THRESH 2.0f       /* ft/s */
#define LANDED_TIME_THRESH 100U           /* ms */
#define LAUNCH_ALTITUDE_THRESH 100.0f     /* ft */

#define DEPLOYMENT_BACKUP1_ALTITUDE_THRESH 150.0f /* ft above ground */
#define DEPLOYMENT_BACKUP2_ALTITUDE_THRESH 75.0f  /* ft above ground */

typedef enum { STANDBY, LAUNCH, DESCENT, DEPLOYMENT, LANDED } State;

void FlightState_Update(State *current_flight_state, float altitude,
                        float velocity, float accel, float maxAltitude);

/* Enter DEPLOYMENT and request the primary latch pulse. */
void FlightState_Deploy(State *current_flight_state);

/* Drop the latches LATCH_HOLD_TIME after firing. Call every main loop pass. */
void FlightState_LatchPoll(void);

extern uint8_t oscillate;

uint8_t FlightState_GetDeploymentHistory(void);

void FlightState_SetDeploymentHistory(uint8_t history);

#endif // FLIGHT_STATE_LOGIC_H_
