#include "imu2.h"

#include <string.h>
#include "timer.h"

/* H3LIS331DL registers. */
#define REG_WHO_AM_I 0x0FU
#define REG_CTRL_REG1 0x20U
#define REG_CTRL_REG3 0x22U
#define REG_CTRL_REG4 0x23U
#define REG_STATUS 0x27U /* Followed by OUT_X_L..OUT_Z_H (0x28-0x2D). */

#define WHO_AM_I_VALUE 0x32U

/* SPI command byte: bit 7 = read, bit 6 = auto-increment (multi-byte). */
#define SPI_READ 0x80U
#define SPI_AUTO_INC 0x40U

/* CTRL_REG1: PM = 001 (normal), DR = 10 (400 Hz), Zen | Yen | Xen. */
#define CTRL_REG1_VALUE 0x37U
/* CTRL_REG3: I1_CFG = 10 -> data ready on INT1 (active high, push-pull). */
#define CTRL_REG3_VALUE 0x02U
/* CTRL_REG4: BDU = 1 (high/low bytes from the same sample), FS = 00
 * (+/-100 g), little-endian. */
#define CTRL_REG4_VALUE 0x80U

#define STATUS_ZYXDA 0x08U /* New X, Y and Z data available. */
#define STATUS_ZYXOR 0x80U /* X, Y or Z data overwritten before read. */

#define READ_PERIOD_MS 1U
#define INIT_TRANSFER_TIMEOUT_MS 50U

/* TODO(INT1): the sensor already signals data-ready on INT1 (CTRL_REG3), but
 * the MCU pin INT1 is wired to is not known yet. Until it is, imu2_poll()
 * reads STATUS_REG every 1 ms and keeps only samples flagged ZYXDA. Once the
 * pin is known: configure it as an EXTI rising-edge input, start the read
 * from the interrupt (or set a flag polled here), and drop the 1 ms timer.
 * That also tightens timestamps from 1 ms resolution to the data-ready edge.
 */

/* Boot-only blocking transfer (the port is otherwise idle at init). */
static bool transfer_blocking(imu2_t *dev, uint32_t len) {
  if (!spi_idle(dev->spi))
    return false;
  dev->cs_low();
  if (!spi_transfer_dma(dev->spi, dev->tx, dev->rx, len)) {
    dev->cs_high();
    return false;
  }
  uint32_t start = now_ms();
  for (;;) {
    spi_poll(dev->spi);
    spi_result_t result = spi_take_result(dev->spi);
    if (result == SPI_RESULT_OK)
      break;
    if (result == SPI_RESULT_FAILED ||
        (uint32_t)(now_ms() - start) >= INIT_TRANSFER_TIMEOUT_MS) {
      dev->cs_high();
      return false;
    }
  }
  dev->cs_high();
  return true;
}

static bool read_reg(imu2_t *dev, uint8_t reg, uint8_t *value) {
  dev->tx[0] = SPI_READ | reg;
  dev->tx[1] = 0x00U;
  if (!transfer_blocking(dev, 2U))
    return false;
  *value = dev->rx[1];
  return true;
}

static bool write_reg(imu2_t *dev, uint8_t reg, uint8_t value) {
  dev->tx[0] = reg & 0x3FU; /* Write, no auto-increment. */
  dev->tx[1] = value;
  return transfer_blocking(dev, 2U);
}

/* Write a register and read it back. */
static bool write_verify(imu2_t *dev, uint8_t reg, uint8_t value) {
  uint8_t readback;
  return write_reg(dev, reg, value) && read_reg(dev, reg, &readback) &&
         readback == value;
}

bool imu2_init(imu2_t *dev) {
  dev->ready = false;
  dev->stage = IMU2_IDLE;
  dev->cs_high();

  if (!read_reg(dev, REG_WHO_AM_I, &dev->who_am_i) ||
      dev->who_am_i != WHO_AM_I_VALUE)
    return false;

  /* Range and interrupt routing first; CTRL_REG1 last starts measuring. */
  if (!write_verify(dev, REG_CTRL_REG4, CTRL_REG4_VALUE) ||
      !write_verify(dev, REG_CTRL_REG3, CTRL_REG3_VALUE) ||
      !write_verify(dev, REG_CTRL_REG1, CTRL_REG1_VALUE))
    return false;

  dev->last_read_ms = now_ms();
  dev->ready = true;
  return true;
}

static void queue_push(imu2_t *dev, const Imu2Sample *sample) {
  uint32_t next = (dev->queue_head + 1U) % IMU2_QUEUE_LEN;
  if (next == dev->queue_tail) {
    ++dev->dropped; /* Full: keep the older samples. */
    return;
  }
  dev->queue[dev->queue_head] = *sample;
  dev->queue_head = next;
}

bool imu2_take_sample(imu2_t *dev, Imu2Sample *out) {
  if (dev->queue_tail == dev->queue_head)
    return false;
  *out = dev->queue[dev->queue_tail];
  dev->queue_tail = (dev->queue_tail + 1U) % IMU2_QUEUE_LEN;
  return true;
}

void imu2_poll(imu2_t *dev) {
  if (!dev->ready)
    return;

  uint32_t now = now_ms();

  if (dev->stage == IMU2_IDLE) {
    if ((uint32_t)(now - dev->last_read_ms) < READ_PERIOD_MS)
      return;
    if (!spi_idle(dev->spi))
      return; /* Shared bus in use by the flash: retry next pass. */
    /* One burst: STATUS_REG then OUT_X_L..OUT_Z_H. */
    memset(dev->tx, 0, sizeof(dev->tx));
    dev->tx[0] = SPI_READ | SPI_AUTO_INC | REG_STATUS;
    dev->cs_low();
    if (!spi_transfer_dma(dev->spi, dev->tx, dev->rx, sizeof(dev->tx))) {
      dev->cs_high(); /* Refused: retry next pass. */
      return;
    }
    dev->last_read_ms = now;
    dev->stage = IMU2_READING;
    return;
  }

  /* IMU2_READING */
  spi_result_t result = spi_take_result(dev->spi);
  if (result == SPI_RESULT_NONE || result == SPI_RESULT_PENDING)
    return;
  dev->cs_high();
  dev->stage = IMU2_IDLE;

  if (result != SPI_RESULT_OK) {
    ++dev->read_errors;
    return;
  }

  uint8_t status = dev->rx[1];
  if (status & STATUS_ZYXOR)
    ++dev->overruns;
  if (!(status & STATUS_ZYXDA))
    return; /* No new sample since the last read. */

  Imu2Sample sample;
  sample.timestamp_ms = now;
  memcpy(sample.raw, &dev->rx[2], IMU2_RAW_BYTES);
  ++dev->samples;
  queue_push(dev, &sample);
}
