#ifndef IMU2_H_
#define IMU2_H_

/* IMU #2: ST H3LIS331DL high-g 3-axis accelerometer on the SPI1 bus (mode 3),
 * shared with the flash; it has its own chip select (PB12). Both drivers only
 * drive their chip select low when spi_idle() says the bus is free.
 * Configured for normal mode, 400 Hz, X/Y/Z enabled, +/-100 g, block data
 * update. Samples are kept raw (the 6 output bytes exactly as the sensor
 * sends them) with a timestamp, for logging without any processing.
 *
 * Raw format: OUT_X_L, OUT_X_H, OUT_Y_L, OUT_Y_H, OUT_Z_L, OUT_Z_H.
 * Each axis is a little-endian int16 holding a 12-bit left-justified value:
 *   accel_g = (int16_t)(H << 8 | L) / 16 * 0.049   (at +/-100 g)
 */

#include <stdbool.h>
#include <stdint.h>
#include "spi.h"

#define IMU2_RAW_BYTES 6U
#define IMU2_QUEUE_LEN 64U /* Samples buffered until the logger takes them. */

typedef struct {
  uint32_t timestamp_ms;
  uint8_t raw[IMU2_RAW_BYTES];
} Imu2Sample;

typedef enum { IMU2_IDLE, IMU2_READING } Imu2Stage;

typedef struct {
  /* Board wiring, set in spi_board.c. */
  spi_t *spi;
  void (*cs_high)(void);
  void (*cs_low)(void);

  /* Driver state. Inspect in debugger. */
  bool ready;        /* WHO_AM_I and configuration verified. */
  uint8_t who_am_i;  /* Last WHO_AM_I read (expect 0x32). */
  Imu2Stage stage;
  uint32_t last_read_ms;
  uint8_t tx[1U + 1U + IMU2_RAW_BYTES]; /* DMA buffers: cmd + status + data */
  uint8_t rx[1U + 1U + IMU2_RAW_BYTES];

  uint32_t samples;     /* New samples read. */
  uint32_t overruns;    /* Sensor overwrote a sample before we read it. */
  uint32_t read_errors; /* Failed SPI transfers. */
  uint32_t dropped;     /* Samples lost because the queue was full. */

  Imu2Sample queue[IMU2_QUEUE_LEN];
  uint32_t queue_head; /* Next write. */
  uint32_t queue_tail; /* Next read. */
} imu2_t;

/* Blocking: check WHO_AM_I and configure the sensor. Call once at boot after
 * board_spi_init() and before the flash is used (the bus must be idle).
 * Returns false (and leaves the driver idle) on failure. */
bool imu2_init(imu2_t *dev);

/* Non-blocking: reads the sensor about every 1 ms and queues new samples.
 * Call every main loop pass, after spi_poll(&spi1). */
void imu2_poll(imu2_t *dev);

/* Take the oldest queued sample. Returns false if the queue is empty. */
bool imu2_take_sample(imu2_t *dev, Imu2Sample *out);

#endif // IMU2_H_
