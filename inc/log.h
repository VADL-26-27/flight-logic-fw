#ifndef LOG_H_
#define LOG_H_

#include "flash_mem.h"

#define PRELAUNCH_RECORDS 3000U
#define FLIGHT_BUFFER_RECORDS 128U

#include <stdint.h>
#include "flight_state_logic.h"
#include "imu.h"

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

/* Last known flight data from a log that was cut off mid-flight. */
typedef struct {
  uint32_t timestamp_ms;
  uint32_t flight_state; /* State of the newest stored record. */
  float altitude;        /* ft, post-KF. Up to one flight buffer stale. */
  float velocity;        /* ft/s, post-KF. Up to one flight buffer stale. */
  bool ground_valid;
  float ground_pressure; /* kPa, first stored pre-launch record. */
} ResumeInfo;

/* Starts the flash probe. Call logger_poll() until logger_booting() is false;
 * the log scan then runs once (blocking, a few ms per sector in use). */
void logger_init(flash_t *device);
bool logger_booting(void);
/* True if the log was cut off mid-flight. The logger then waits for
 * logger_set_resume() before it does anything else. */
bool logger_get_resume_info(ResumeInfo *out);
/* true: keep appending to the interrupted log. false: normal startup (an
 * interrupted log reads OCCUPIED and must be dumped and cleared). */
void logger_set_resume(bool resume);
void logger_poll(void);

bool logger_request_clear(void);
const char *logger_status_reply(void);
bool logger_request_dump(void);
/* Returns true after the last byte has been queued. */
bool logger_dump_poll(bool (*send)(const uint8_t *, uint32_t));
void logger_start(void);
void logger_finish(void);
void logger_push_ground(const IMURecord *record);
void logger_push_flight(const IMURecord *record);

#endif // LOG_H_
