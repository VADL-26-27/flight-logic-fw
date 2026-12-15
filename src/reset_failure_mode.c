#include "reset_failure_mode.h"

#include "stm32f413xx.h"
#include "log.h"
#include "spi_board.h"
#include "timer.h"

#include <math.h>
#include <string.h>

/* RTC backup registers survive a system reset (watchdog, brownout, NRST) but
 * not a power loss without VBAT. While in flight they hold the live state, so
 * a reset resumes from current data (including a deployment that the flash
 * log has not caught up with). After a power loss only the flash log is left;
 * it may be stale or from an old flight, so resuming then also requires the
 * live baro altitude to be above ground.
 *
 * ASK IF WE SHOULD DO WATCHDOG
 
 */
#define IN_FLIGHT_MAGIC 0x464C5954U /* "FLYT" */
#define BKP_FLAG RTC->BKP0R
#define BKP_STATE RTC->BKP1R
#define BKP_GROUND_KPA RTC->BKP2R
#define BKP_MAX_ALT_FT RTC->BKP3R
#define BKP_VELOCITY_FT RTC->BKP4R
#define BKP_DEPLOYMENT_HISTORY RTC->BKP5R

#define RESUME_MIN_AGL_FT 10.0f
#define RESUME_LANDED_AGL_FT 30.0f /* DEPLOYMENT below this -> LANDED. */
#define RESUME_BOOST_ACCEL_G 3.0f   /* Live accel proving we are in boost. */
#define RESUME_IMU_TIMEOUT_MS 3000U
#define LOGGER_BOOT_TIMEOUT_MS 1000U
#define FT_PER_M 3.28084f

uint32_t reset_flags;
bool resumed_flight;

/* main's flight data, set by rfm_init(). */
static State *flight_state;
static float *max_altitude;
static IMUState *imu_state;
static vn_kf_t *kalman_filter;

static bool resume_pending;
static uint32_t boot_ms;

static uint32_t float_bits(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}

static float bits_float(uint32_t bits) {
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static bool in_flight_state(State s) { return s >= LAUNCH && s <= DEPLOYMENT; }

static void backup_save_flight(void) {
  BKP_STATE = (uint32_t)*flight_state;
  BKP_MAX_ALT_FT = float_bits(*max_altitude);
  BKP_VELOCITY_FT = float_bits(imu_state->velocity);
  BKP_DEPLOYMENT_HISTORY = FlightState_GetDeploymentHistory();
}

static void set_in_flight(bool in_flight) {
  if (!in_flight) {
    BKP_FLAG = 0U;
    return;
  }
  BKP_GROUND_KPA = float_bits(kalman_filter->p0_kpa);
  backup_save_flight();
  BKP_FLAG = IN_FLIGHT_MAGIC; /* Last, so a partial update never validates. */
}

// Disabled with the boost-resume case in decide_resume().
// /* Magnitude of the measured specific force, in g. About 1 g at rest. */
// static float accel_g(const IMUPacket *p) {
//   return sqrtf(p->ax * p->ax + p->ay * p->ay + p->az * p->az) / 9.80665f;
// }

/* live: the first IMU packet, or NULL if none arrived. */
static void decide_resume(const IMUPacket *live) {
  const float *live_kpa = live != NULL ? &live->pressure : NULL;
  ResumeInfo info;
  bool have_log = logger_get_resume_info(&info);
  State resume_state = STANDBY;
  float ground_kpa = 0.0f;
  float max_alt_ft = 0.0f;
  float velocity_ft = 0.0f;

  if (BKP_FLAG == IN_FLIGHT_MAGIC) {
    /* System reset in flight: the backup registers are current. */
    resume_state = (State)BKP_STATE;
    ground_kpa = bits_float(BKP_GROUND_KPA);
    max_alt_ft = bits_float(BKP_MAX_ALT_FT);
    velocity_ft = bits_float(BKP_VELOCITY_FT);
    FlightState_SetDeploymentHistory((uint8_t)BKP_DEPLOYMENT_HISTORY);
  } else if (have_log && info.ground_valid && live_kpa != NULL &&
             info.flight_state != LANDED) {
    /* Power loss: trust the log only if we are really above ground. */
    float agl_ft = vn_kf_pressure_altitude(*live_kpa, info.ground_pressure) * FT_PER_M;
    if (agl_ft > RESUME_MIN_AGL_FT) {
      /* Data blocks only exist after launch; a GROUND record means LAUNCH. */
      resume_state =
          info.flight_state == STANDBY ? LAUNCH : (State)info.flight_state;
      ground_kpa = info.ground_pressure;
      max_alt_ft = info.altitude > agl_ft ? info.altitude : agl_ft;
      velocity_ft = info.velocity;
    } else if (info.flight_state == DEPLOYMENT) {
      /* Power lost under canopy and now near the ground: resume as
       * DEPLOYMENT so the check below moves straight to LANDED and the log
       * gets its FOOTER.
       * NOTE: this assumes the flash log is wiped (LOG DUMP -> LOG CLEAR)
       * between flights. An uncleared log from a previous flight also ends
       * in DEPLOYMENT, so powering up on the pad would boot into LANDED and
       * never arm for the next launch. */
      resume_state = DEPLOYMENT;
      ground_kpa = info.ground_pressure;
      max_alt_ft = info.altitude;
      velocity_ft = info.velocity;
    } else if (info.flight_state == DESCENT) {
      /* Power lost in DESCENT and now below the deployment altitude: resume
       * as DESCENT so the check below fires the charges immediately.
       * WARNING: this fires latch based on the flash log. It relies on the
       * log being wiped (LOG DUMP -> LOG CLEAR) between flights. An uncleared
       * log that ends in DESCENT (old flight, interrupted bench test) will
       * deploy latch on the pad at power-up. Confirm LOG STATUS reads
       * "LOG READY" before connecting charges. */
      resume_state = DESCENT;
      ground_kpa = info.ground_pressure;
      max_alt_ft = info.altitude;
      velocity_ft = info.velocity;
    }
    // Boost-resume case, disabled for now: after a power loss the first IMU
    // packet almost always arrives above 100 ft, where the branch above
    // already resumes LAUNCH. Re-enable together with accel_g() above.
    // } else if ((info.flight_state == LAUNCH || info.flight_state == STANDBY) &&
    //           accel_g(live) >= RESUME_BOOST_ACCEL_G) {
    //  /* Power lost early in the boost (rail exit, ignition shock) and back
    //   * before 100 ft: resume LAUNCH with the original ground reference so
    //   * apogee and the 100 ft deployment are measured from the pad.
    //   * Gated on live acceleration: on the pad the IMU reads ~1 g, so an
    //   * uncleared old log that ends in LAUNCH can never trigger this.
    //   * max altitude comes from the live reading, not the log. */
    //  resume_state = LAUNCH;
    //  ground_kpa = info.ground_pressure;
    //  max_alt_ft = agl_ft;
    //  velocity_ft = info.velocity;
    // }
  }

  bool resume = in_flight_state(resume_state) && ground_kpa > 10.0f &&
                ground_kpa < 120.0f && !isnan(max_alt_ft) &&
                !isnan(velocity_ft);
  logger_set_resume(resume); /* No-op unless the log was cut off. */
  if (!resume) {
    set_in_flight(false);
    return;
  }

  float h_m = 0.0f;
  if (live_kpa != NULL)
    h_m = vn_kf_pressure_altitude(*live_kpa, ground_kpa);
  else if (have_log)
    h_m = info.altitude / FT_PER_M;

  /* Keep the original ground reference; never re-zero at altitude. */
  vn_kf_resume(kalman_filter, ground_kpa, h_m, velocity_ft / FT_PER_M);

  /* Reset under canopy near the ground (backup flag or power loss): treat as
   * landed. Needs a live IMU reading; without one stay in DEPLOYMENT until IMU updates resume. 
   * The power-loss case relies on the log being
   * cleared between flights; see the note in the power-loss branch above. */
  if (resume_state == DEPLOYMENT && live_kpa != NULL &&
      h_m * FT_PER_M < RESUME_LANDED_AGL_FT) {
    *flight_state = LANDED;
    oscillate = 0;
    resumed_flight = true;
    logger_finish(); /* Flush buffers and write the FOOTER. */
    set_in_flight(false);
    return;
  }

  /* Reset in DESCENT and already below the deployment altitude: the normal
   * 100 ms debounce would only delay a deployment that is already late, so
   * fire now. Needs a live IMU reading. Reached from the backup flag or from
   * a power loss (see the WARNING in the power-loss branch above). */
  bool deploy_now = resume_state == DESCENT && live_kpa != NULL &&
                    h_m * FT_PER_M < DEPLOYMENT_ALTITUDE_THRESH;

  *flight_state = deploy_now ? DEPLOYMENT : resume_state;
  *max_altitude = max_alt_ft;
  
  switch (*flight_state) {
  case LAUNCH:
    oscillate = (1U << 0);
    break;
  case DESCENT:
    oscillate = (1U << 1);
    break;
  case DEPLOYMENT:
    oscillate = (1U << 2);
    break;
  default:
    oscillate = 0;
    break;
  }
  resumed_flight = true;
  /* Save DEPLOYMENT before firing, so a brownout from the charges resumes
   * in DEPLOYMENT without repeating the primary attempt*/
  set_in_flight(true);
  if (deploy_now)
    FlightState_Deploy(flight_state);
}

/* Unlocks the RTC backup registers and records why the MCU last reset. */
void rfm_init(State *state, float *max_altitude_ft, IMUState *imu,
              vn_kf_t *kf) {
  flight_state = state;
  max_altitude = max_altitude_ft;
  imu_state = imu;
  kalman_filter = kf;

  /* PWR clock: needed to set DBP. RTC APB clock: the backup registers sit in
   * the RTC block; without this clock they read 0 and ignore writes, which
   * would silently disable the in-flight flag. Harmless if already on. */
  RCC->APB1ENR |= RCC_APB1ENR_PWREN | RCC_APB1ENR_RTCAPBEN;
  (void)RCC->APB1ENR;
  PWR->CR |= PWR_CR_DBP; /* Allow writes to the backup domain. */
  reset_flags = RCC->CSR;
  RCC->CSR |= RCC_CSR_RMVF;
}

void rfm_wait_for_log_scan(void) {
  boot_ms = now_ms();
  while (logger_booting() &&
         (uint32_t)(now_ms() - boot_ms) < LOGGER_BOOT_TIMEOUT_MS) {
    spi_poll(&spi1);
    flash_poll(&flash);
    imu2_poll(&imu2); /* Keep the shared bus serviced; samples dropped. */
    logger_poll(); /* Runs the log scan once the probe finishes. */
  }
  boot_ms = now_ms();
  resume_pending = true;
}

void rfm_on_imu_packet(const uint8_t *packet) {
  if (!resume_pending)
    return;
  IMUPacket live;
  parsePacket(packet, &live);
  decide_resume(&live);
  resume_pending = false;
}

void rfm_track(State previous) {
  State current = *flight_state;
  if (previous == STANDBY && current == LAUNCH)
    set_in_flight(true);
  else if (previous != LANDED && current == LANDED)
    set_in_flight(false);
  else if (in_flight_state(current))
    backup_save_flight();
}

void rfm_poll(void) {
  if (resume_pending) {
    if ((uint32_t)(now_ms() - boot_ms) >= RESUME_IMU_TIMEOUT_MS) {
      decide_resume(NULL); /* No IMU: backup registers only. */
      resume_pending = false;
    }
    return;
  }
  /* Log scan finished after the decision (slow flash): don't resume it. */
  ResumeInfo late;
  if (logger_get_resume_info(&late))
    logger_set_resume(false);
}

bool rfm_resume_pending(void) { return resume_pending; }

void rfm_clear_in_flight(void) { set_in_flight(false); }