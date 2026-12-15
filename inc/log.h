#ifndef LOG_H_
#define LOG_H_

#include "flash_mem.h"

#define PRELAUNCH_RECORDS 3000U
#define FLIGHT_BUFFER_RECORDS 160U

#include <stdint.h>
#include "flight_state_logic.h"
#include "imu.h"
#include "imu2.h"

/* IMU #2 (H3LIS331DL, 400 Hz): raw samples, logged in their own blocks. */
#define IMU2_PRELAUNCH_RECORDS 800U /* Last 2 s before launch detection. */
#define IMU2_BUFFER_RECORDS 400U    /* One flash block per flight buffer. */

typedef struct {
  uint32_t timestamp_ms;
  IMUPacket rawPacket;
  IMUState postKf;
  State flightState;
} IMURecord;
typedef enum {
  LOG_BUF_FREE,
  LOG_BUF_FILLING,
  LOG_BUF_READY,
  LOG_BUF_WRITING
} BufferState;
typedef struct {
  IMURecord records[PRELAUNCH_RECORDS];
  uint32_t next_write;
  uint32_t count;
} PreLaunchBuf;

typedef struct {
  IMURecord records[FLIGHT_BUFFER_RECORDS];
  uint32_t count;
  BufferState state;
} FlightBuf;

typedef struct {
  uint32_t timestamp_ms;
  uint32_t flight_state; /* State of the newest stored record. */
  float altitude;        /* ft, post-KF. Up to one flight buffer stale. */
  float velocity;        /* ft/s, post-KF. Up to one flight buffer stale. */
  bool ground_valid;
  float ground_pressure; /* kPa, first stored pre-launch record. */
} ResumeInfo;

typedef struct {
  Imu2Sample records[IMU2_PRELAUNCH_RECORDS];
  uint32_t next_write;
  uint32_t count;
} Imu2PreLaunchBuf;

typedef struct {
  Imu2Sample records[IMU2_BUFFER_RECORDS];
  uint32_t count;
  BufferState state;
} Imu2FlightBuf;

void logger_init(flash_t *device);
bool logger_booting(void);
/* True if the log was cut off mid-flight. The logger then waits for
 * logger_set_resume() before it does anything else. */
bool logger_get_resume_info(ResumeInfo *out);
/* true: keep appending to the interrupted log. false: normal startup (an
 * interrupted log reads OCCUPIED and must be dumped and cleared). */
void logger_set_resume(bool resume);
void logger_poll(void);

/* Reset recovery (see reset_failure_mode.h). logger_booting() is true until
 * the boot scan has run. If the log was cut off mid-flight,
 * logger_get_resume_info() returns true until logger_set_resume() is called:
 * true continues the log in place, false treats it as an occupied log. */
bool logger_booting(void);
bool logger_get_resume_info(ResumeInfo *out);
void logger_set_resume(bool resume);

bool logger_request_clear(void);
const char *logger_status_reply(void);
bool logger_request_dump(void);
/* Returns true after the last byte has been queued. */
bool logger_dump_poll(bool (*send)(const uint8_t *, uint32_t));
void logger_start(void);
void logger_finish(void);
void logger_push_ground(const IMURecord *record);
void logger_push_flight(const IMURecord *record);
/* IMU #2 raw samples: ground before launch, flight from launch to landing. */
void logger_push_imu2_ground(const Imu2Sample *sample);
void logger_push_imu2_flight(const Imu2Sample *sample);

#endif // LOG_H_
