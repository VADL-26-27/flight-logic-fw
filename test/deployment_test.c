// Host test: cc -Iinc -Icmsis test/deployment_test.c -o /tmp/deployment_test && /tmp/deployment_test
#include <assert.h>
#include <stdint.h>

// Substitute host GPIO registers for the STM32 device headers.
#define __STM32F413xx_H
#define __STM32F4xx_H
typedef struct { uint32_t BSRR; } GPIO_TypeDef;
static GPIO_TypeDef gpio_a, gpio_b;
#define GPIOA (&gpio_a)
#define GPIOB (&gpio_b)
#include "../src/flight_state_logic.c"

static uint32_t clock_ms;
static unsigned high_count, low_count;
static State state = DEPLOYMENT;

uint32_t now_ms(void) { return clock_ms; }

void set_latch_high(GPIO_TypeDef *gpio, uint8_t pin) {
  assert(high_count == low_count || high_count == low_count + 1);
  assert((gpio == GPIOB && pin == SW_2) || (gpio == GPIOA && pin == SW_3));
  high_count++;
}

void set_latch_low(GPIO_TypeDef *gpio, uint8_t pin) {
  assert(low_count < high_count);
  assert((gpio == GPIOB && pin == SW_2) || (gpio == GPIOA && pin == SW_3));
  low_count++;
}

static void sample(uint32_t ms, float altitude, float velocity) {
  clock_ms = ms;
  FlightState_LatchPoll();
  FlightState_Update(&state, altitude, velocity, 0, 600);
}

int main(void) {
  // Boot directly into DEPLOYMENT with unknown history.
  sample(0, 40, -20);
  assert(high_count == 0);

  // Restoring a primary attempt leaves both backups available.
  FlightState_SetDeploymentHistory(DEPLOY_PRIMARY);
  sample(1, 175, -20);
  assert(high_count == 0);
  sample(2, 95, -20);
  assert(FlightState_GetDeploymentHistory() == (DEPLOY_PRIMARY | DEPLOY_BACKUP1));
  sample(1002, 45, -20);
  sample(2002, 35, -20);
  assert(high_count == 4 && low_count == 4);
  assert(FlightState_GetDeploymentHistory() == (DEPLOY_PRIMARY | DEPLOY_BACKUP1 | DEPLOY_BACKUP2));

  // Start a separate descent with a fresh clock and empty history.
  FlightState_SetDeploymentHistory(0);
  high_count = low_count = 0;
  state = DESCENT;
  sample(10, 240, -20);
  sample(110, 230, -20);
  assert(state == DEPLOYMENT && deployment_history == DEPLOY_PRIMARY);
  sample(1110, 100, -20);
  assert(high_count == 2 && low_count == 2);
  sample(1120, 99, -20);
  sample(1500, 90, -20);
  sample(2119, 60, -20);
  assert(high_count == 4 && low_count == 2);
  sample(2120, 50, -20);
  assert(high_count == 4 && low_count == 4);
  sample(2130, 49, -20);
  sample(3130, 20, -20);
  sample(4130, 10, -20);
  assert(high_count == 6 && low_count == 6);

  // New flight, both thresholds crossed while the primary is still active.
  state = STANDBY;
  sample(5000, 210, 30);
  sample(5050, 220, 30);
  assert(state == LAUNCH && deployment_history == 0);
  FlightState_Deploy(&state);
  sample(5100, 45, -80);
  assert(deployment_history == DEPLOY_PRIMARY);
  sample(6050, 40, -80);
  assert(deployment_history == (DEPLOY_PRIMARY | DEPLOY_BACKUP1));
  sample(7050, 30, -80);
  assert(deployment_history == (DEPLOY_PRIMARY | DEPLOY_BACKUP1 | DEPLOY_BACKUP2));
  sample(8050, 20, -10);
  assert(high_count == 12 && low_count == 12);

  // Landing confirmation coincides with an otherwise eligible backup.
  state = STANDBY;
  sample(9000, 210, 30);
  sample(9050, 220, 30);
  FlightState_Deploy(&state);
  sample(9950, 20, 0);
  sample(10050, 20, 0);
  assert(state == LANDED && high_count == 14 && low_count == 14);
}
