#include <math.h>
#include <stdint.h>
#include "flight_state_logic.h"
#include "hardware.h"
#include "timer.h"

#define LAUNCH_ACCEL_THRESH 1.5f          /* G */
#define LAUNCH_TIME_THRESH 50u            /* ms */
#define DESCENT_ALTITUDE_THRESH 200.0f    /* ft */
#define DESCENT_TIME_THRESH 100u          /* ms */
#define DEPLOYMENT_ALTITUDE_THRESH 250.0f /* ft above ground */
#define DEPLOYMENT_TIME_THRESH 100u       /* ms */
#define LANDED_VELOCITY_THRESH 2.0f       /* ft/s */
#define LANDED_TIME_THRESH 100U           /* ms */
#define LAUNCH_ALTITUDE_THRESH 200.0f     /* ft */

// variables for state transisition
uint32_t launch_start_time = 0;
uint32_t launch_time = 0;
uint32_t descent_start_time = 0;
uint32_t descent_time = 0;
uint32_t max_altitude = 0;
uint32_t deployment_start_time = 0;
uint32_t deployment_time = 0;
uint32_t landed_start_time = 0;
uint32_t landed_time = 0;

uint8_t deployed = 0;
uint32_t deployed_time;
uint8_t oscillate = 0;

void FlightState_Deploy(State *current_flight_state) {
  *current_flight_state = DEPLOYMENT;
  set_latch_high(GPIOB, SW_2);
  set_latch_high(GPIOA, SW_3);
  deployed_time = now_ms();
  deployed = 1;
}

void FlightState_LatchPoll(void) {
  if (deployed && (uint32_t)(now_ms() - deployed_time) >= LATCH_HOLD_TIME) {
    set_latch_low(GPIOB, SW_2);
    set_latch_low(GPIOA, SW_3);
    deployed = 0;
  }
}

void FlightState_Update(State *current_flight_state, float altitude,
                        float velocity, float accel, float maxAltitude) {

  static uint8_t timer = 0;
  switch (*current_flight_state) {
  case STANDBY: // STANDBY
    // while accelaration is less than threshhold and
    // launch time less than threshold
    if (accel >= LAUNCH_ACCEL_THRESH || altitude >= LAUNCH_ALTITUDE_THRESH) {

      if (timer == 0) {
        launch_start_time = now_ms();
        timer = 1;
      }

      if (now_ms() - launch_start_time >= LAUNCH_TIME_THRESH) {
        launch_time = now_ms() - launch_start_time;
        *current_flight_state = LAUNCH;
        oscillate = 1;
        // GPIOA->BSRR = (1U << 16); // PA0 low = LED on (active-low)
        timer = 0;
      }

    } else {
      timer = 0;
    }
    break;

  case LAUNCH: // LAUNCH
    // while altitude is greater than max altitude - 500
    if (altitude < maxAltitude - DESCENT_ALTITUDE_THRESH) {

      if (timer == 0) {
        descent_start_time = now_ms();
        timer = 1;
      }

      if (now_ms() - descent_start_time >= DESCENT_TIME_THRESH) {
        descent_time = now_ms() - descent_start_time;
        *current_flight_state = DESCENT;
        //GPIOA->BSRR = (1U << 16); // PA0 low = LED on (active-low)
        //oscillate = 0;
        timer = 0;
      }

    } else {
      timer = 0;
    }
    break;
  case DESCENT: // DESCENT
    // while altitude is greater than deployment altitude threshold

    if (altitude < DEPLOYMENT_ALTITUDE_THRESH) {

      if (timer == 0) {
        deployment_start_time = now_ms();
        timer = 1;
      }

      if (now_ms() - deployment_start_time >= DEPLOYMENT_TIME_THRESH) {
        deployment_time = now_ms() - deployment_start_time;
        FlightState_Deploy(current_flight_state);
        timer = 0;
      }

    } else {
      timer = 0;
    }
    break;
  case DEPLOYMENT: // DEPLOYMENT
    if (fabsf(velocity) < LANDED_VELOCITY_THRESH) {

      if (timer == 0) {
        landed_start_time = now_ms();
        timer = 1;
      }

      if (now_ms() - landed_start_time >= LANDED_TIME_THRESH) {
        landed_time = now_ms() - landed_start_time;
        *current_flight_state = LANDED;
        oscillate = 0;
        timer = 0;
      }

    } else {
      timer = 0;
    }
    break;
  case LANDED:                // LANDED
    GPIOA->BSRR = (1U << 16); // PA0 low = LED on (active-low)
    break;
  }
}
