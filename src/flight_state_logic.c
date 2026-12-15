  #include <math.h>
  #include <stdint.h>
  #include "flight_state_logic.h"
  #include "hardware.h"
  #include "timer.h"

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

  uint32_t last_time = 0;
  uint8_t blink = 0;

  #define DEPLOY_PRIMARY (1U << 0)
  #define DEPLOY_BACKUP1 (1U << 1)
  #define DEPLOY_BACKUP2 (1U << 2)

  static uint8_t deployment_history;
  static bool latch_active;
  static uint32_t latch_started_ms;

  static void pulse_latch(uint8_t attempt) {
    if (latch_active || (deployment_history & attempt))
      return;

    deployment_history |= attempt;
    set_latch_high(GPIOB, SW_2);
    set_latch_high(GPIOA, SW_3);
    latch_started_ms = now_ms();
    latch_active = true;
  }

  void FlightState_Deploy(State *current_flight_state) {
    *current_flight_state = DEPLOYMENT;
    pulse_latch(DEPLOY_PRIMARY);
  }

  void FlightState_LatchPoll(void) {
    if (latch_active && (uint32_t)(now_ms() - latch_started_ms) >= LATCH_HOLD_TIME) {
      set_latch_low(GPIOB, SW_2);
      set_latch_low(GPIOA, SW_3);
      latch_active = false;
    }
  }

  uint8_t FlightState_GetDeploymentHistory(void) {
    return deployment_history;
  }

  void FlightState_SetDeploymentHistory(uint8_t history) {
    deployment_history = history;
  }

  static void turn_on(GPIO_TypeDef* gpio, uint8_t pin) {
    gpio->BSRR = (1U << pin); // External LEDs assume active HIGH
  }

  static void turn_off(GPIO_TypeDef* gpio, uint8_t pin) {
    gpio->BSRR = (1U << (pin + 16));
  }

  static void blink_led(uint8_t* blink, GPIO_TypeDef* gpio, uint8_t pin) {
    if (*blink) {
      turn_on(gpio, pin);
    }
    else {
      turn_off(gpio, pin);
    }
    *blink = !*blink;
  }

  static void alternate_leds(uint8_t* blink, GPIO_TypeDef* gpio1, GPIO_TypeDef* gpio2, uint8_t pin1, uint8_t pin2) {
    if (*blink) {
      turn_on(gpio1, pin1);
      turn_off(gpio2, pin2);
    }
    else {
      turn_off(gpio1, pin1);
      turn_on(gpio2, pin2);
    }
    *blink = !*blink;
  }

  static void oscillate_led(uint8_t osc) {
    uint32_t now = now_ms();

    if (osc && (uint32_t)(now - last_time) >= LED_DELAY) {
      last_time = now;
      
      if (osc & (1U << 0)) {
        blink_led(&blink, GPIOA, 12);
      }
      else if (osc & (1U << 1)) {
        alternate_leds(&blink, GPIOA, GPIOB, 12, 2);
      }
      else if (osc & (1U << 2)) {
        turn_off(GPIOA, 12);
        blink_led(&blink, GPIOB, 2);
      }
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
          deployment_history = 0;
          *current_flight_state = LAUNCH;
          oscillate = (1U << 0);
          timer = 0;
        }

      } else {
        timer = 0;
      }
      break;

    case LAUNCH: 
      // LAUNCH
      // while altitude is greater than max altitude - 500
      //GPIOA->BSRR = (1U << (1 + 16));
      if (altitude < maxAltitude - DESCENT_ALTITUDE_THRESH) {

        if (timer == 0) {
          descent_start_time = now_ms();
          timer = 1;
        }

        if (now_ms() - descent_start_time >= DESCENT_TIME_THRESH) {
          descent_time = now_ms() - descent_start_time;
          *current_flight_state = DESCENT;
          oscillate = (1U << 1);
          timer = 0;
        }

      } else {
        timer = 0;
      }
      oscillate_led(oscillate);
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
          oscillate = (1U << 2);
          timer = 0;
        }

      } else {
        timer = 0;
      }
      oscillate_led(oscillate);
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
          break;
        }

      } else {
        timer = 0;
      }

      // Flash-only recovery lacks RTC history. Require a recorded primary.
      if (!(deployment_history & DEPLOY_PRIMARY))
        break;

      // If both thresholds were crossed, service the first unused backup first.
      if (altitude < DEPLOYMENT_BACKUP1_ALTITUDE_THRESH &&
          !(deployment_history & DEPLOY_BACKUP1)) {
        pulse_latch(DEPLOY_BACKUP1);
      } else if (altitude < DEPLOYMENT_BACKUP2_ALTITUDE_THRESH) {
        pulse_latch(DEPLOY_BACKUP2);
      }
      
      oscillate_led(oscillate);
      break;
    case LANDED:                // LANDED
      turn_off(GPIOA, 12); // RED EXTERNAL LED
      turn_on(GPIOB, 2); // GREEN EXTERNAL LED
      turn_off(GPIOA, 1); // TURNING OFF LED0 LEADS TO GREEN
      break;
    }
  }
