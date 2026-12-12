#include "stm32f413xx.h"

#include "hardware.h"
#include "flight_state_logic.h"
#include "imu.h"
#include "vn_kalman.h"
#include "timer.h"
#include "usart_board.h"
#include "latch.h"
#include "spi_board.h"
#include "log.h"
#include "reset_failure_mode.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

const char imu_command[] = "$VNWRG,75,2,8,05,0108,0020*XX\r\n";

uint8_t imu_packet[PACKET_SIZE];
IMUState state;
vn_kf_t kalman_filter;

static float maxAltitude;

State current_flight_state = STANDBY;
uint8_t synced;

uint32_t delay = 2000U;
bool on = false;
uint32_t switch_on;
uint8_t packet_count = 0;

uint8_t green = 0;
uint32_t led_delay = 200U;
uint32_t last_time = 0;

static bool imu_started = false;
static uint32_t last_imu_command_ms;
static bool dump_active;
static bool dump_queued;

static void oscillate_led(uint8_t osc) {
  uint32_t now = now_ms();

  if (osc && (uint32_t)(now - last_time) >= led_delay) {
    green = !green;

    if (green) {
      GPIOA->BSRR = (1U << (12 + 16)); // PA12 low = LED on
    } else {
      GPIOA->BSRR = (1U << 12); // PA12 high = LED off
    }

    last_time = now;
  }
}

static bool dump_send(const uint8_t *data, uint32_t length) {
  return usart_write(&uart2, data, length);
}

static void poll_dump(void) {
  /* Discard commands sent during the binary stream. */
  uint8_t byte;
  for (uint32_t i = 0; i < BUFFER_SIZE && usart_read(&uart2, &byte, 1U); ++i) {
  }
  if (!dump_queued)
    dump_queued = logger_dump_poll(dump_send);
  if (!dump_queued || atomic_load(&uart2.tx->count) != 0U ||
      !(uart2.regs->SR & USART_SR_TC))
    return;

  /* USART1 RX IRQ is disabled. Drop queued bytes and clear hardware errors. */
  init_buf(uart1.rx);
  (void)uart1.regs->SR;
  (void)uart1.regs->DR;
  synced = 0;
  NVIC_ClearPendingIRQ(uart1.irqn);
  NVIC_EnableIRQ(uart1.irqn);
  dump_active = false;
}

/* LOG STATUS reply with IMU #2 appended, e.g. "LOG READY IMU2 OK 12345\r\n"
 * (samples read so far), "LOG READY IMU2 FAIL ID=0x00\r\n" (wrong or no
 * WHO_AM_I answer; expect 0x32) or "... IMU2 FAIL CONFIG" (ID right, but the
 * configuration registers did not read back). */
static const char *status_reply(void) {
  static char text[64];
  static const char hex[] = "0123456789ABCDEF";
  const char *base = logger_status_reply();
  uint32_t n = 0;

  /* Copy the logger's reply without its trailing "\r\n". */
  while (base[n] != '\0' && base[n] != '\r' && n < 20U) {
    text[n] = base[n];
    ++n;
  }

  const char *suffix;
  if (imu2.ready)
    suffix = " IMU2 OK ";
  else if (imu2.who_am_i == 0x32U)
    suffix = " IMU2 FAIL CONFIG";
  else
    suffix = " IMU2 FAIL ID=0x";
  for (const char *s = suffix; *s != '\0'; ++s)
    text[n++] = *s;

  if (imu2.ready) {
    char digits[10];
    uint32_t count = 0, value = imu2.samples;
    do {
      digits[count++] = (char)('0' + value % 10U);
      value /= 10U;
    } while (value != 0U);
    while (count != 0U)
      text[n++] = digits[--count];
  } else if (imu2.who_am_i != 0x32U) {
    text[n++] = hex[imu2.who_am_i >> 4];
    text[n++] = hex[imu2.who_am_i & 0x0FU];
  }

  text[n++] = '\r';
  text[n++] = '\n';
  text[n] = '\0';
  return text;
}

static void poll_log_commands(void) {
  static char command[16];
  static uint32_t length;
  static bool overflow;
  static const char *reply;

  if (reply != NULL) {
    if (!usart_write(&uart2, (const uint8_t *)reply, strlen(reply)))
      return;
    reply = NULL;
  }

  uint8_t byte;
  for (uint32_t i = 0; i < sizeof(command) && usart_read(&uart2, &byte, 1U);
       ++i) {
    if (byte != '\n') {
      if (length < sizeof(command))
        command[length++] = (char)byte;
      else
        overflow = true;
      continue;
    }

    if (length != 0U && command[length - 1U] == '\r')
      --length;

    bool on_ground =
        current_flight_state == STANDBY || current_flight_state == LANDED;
    if (!overflow && length == 10U && memcmp(command, "LOG STATUS", 10U) == 0) {
      reply = status_reply();
    } else if (!overflow && length == 9U &&
               memcmp(command, "LOG CLEAR", 9U) == 0) {
      if (on_ground && logger_request_clear()) {
        rfm_clear_in_flight(); /* A cleared log must not be resumed. */
        reply = "LOG CLEARING\r\n";
      } else {
        reply = "LOG CLEAR REFUSED\r\n";
      }
    } else if (!overflow && length == 8U &&
               memcmp(command, "LOG DUMP", 8U) == 0) {
      if (on_ground && logger_request_dump()) {
        NVIC_DisableIRQ(uart1.irqn);
        dump_active = true;
        dump_queued = false;
      } else {
        reply = "\r\nLOG DUMP REFUSED\r\n";
      }
    }
    else if (!overflow && length == 7U && memcmp(command, "VERSION", 7U) == 0) {
      reply = "Version: fc-firmware-drop-v2-1";
    }
    length = 0;
    overflow = false;
    if (reply != NULL || dump_active)
      return;
  }
}

/* IMU #2 raw samples: ground ring before launch, flight log after. Samples
 * taken while the reset-resume decision is pending are dropped. */
static void drain_imu2(void) {
  Imu2Sample imu2_sample;
  while (imu2_take_sample(&imu2, &imu2_sample)) {
    if (rfm_resume_pending())
      continue;
    if (current_flight_state == STANDBY)
      logger_push_imu2_ground(&imu2_sample);
    else if (current_flight_state != LANDED)
      logger_push_imu2_flight(&imu2_sample);
  }
}

int main(void) {
  vn_kf_init(&kalman_filter, 0.5f, 0.01f, 0.5f);

  hardwareInit();
  rfm_init(&current_flight_state, &maxAltitude, &state, &kalman_filter);
  board_usart_init();
  board_spi_init();

  usart_write(&uart1, (const uint8_t *)imu_command, sizeof(imu_command) - 1U);
  delay_ms(500U);
  last_imu_command_ms = now_ms();

  /* H3LIS331DL on the shared SPI1 bus; imu2.ready shows the result. Runs
   * before logger_init() so the bus is still idle. */
  (void)imu2_init(&imu2);
  logger_init(&flash);
  rfm_wait_for_log_scan(); /* Finds an interrupted log; blocks up to 1 s. */

  while (1) {
    if ((deployed) && (now_ms() - deployed_time >= LATCH_HOLD_TIME)) {
      set_latch_low(GPIOB, SW_2);
      set_latch_low(GPIOA, SW_3);
      deployed = 0;
    }

    oscillate_led(oscillate);
    spi_poll(&spi1);
    flash_poll(&flash);
    imu2_poll(&imu2); /* Same bus as the flash; queues raw samples. */

    if (dump_active) {
      poll_dump();
      continue;
    }

    /* Flush stale samples before the first packet can end the resume wait. */
    drain_imu2();

    while (1) {
      // Search for the packet header.
      if (!synced) {
        if (!usart_read(&uart1, &imu_packet[0], 1U)) {
          break; // No more bytes available.
        }

        if (imu_packet[0] != 0xFA) {
          continue;
        }

        synced = 1;
      }

      // Read the remaining packet once all its bytes are available.
      if (!usart_read(&uart1, &imu_packet[1], PACKET_SIZE - 1U)) {
        break; // Preserve synced until more bytes arrive.
      }

      synced = 0;

      if (validate_packet(imu_packet)) {
        imu_started = true;
        rfm_on_imu_packet(imu_packet); /* First packet: resume decision. */
        updateState(imu_packet, &state, &kalman_filter);

        if (state.altitude > maxAltitude)
          maxAltitude = state.altitude;

        State previous = current_flight_state;
        FlightState_Update(&current_flight_state, state.altitude,
                           state.velocity, state.acceleration, maxAltitude);

        IMURecord record = {
            .timestamp_ms = now_ms(),
            .postKf = state,
            .flightState = current_flight_state,
        };
        parsePacket(imu_packet, &record.rawPacket);

        if (previous == STANDBY && current_flight_state == LAUNCH)
          logger_start();
        rfm_track(previous); /* Backup registers: in-flight flag + state. */

        if (current_flight_state == STANDBY) {
          logger_push_ground(&record);
        } else if (previous != LANDED) {
          logger_push_flight(&record);
          if (current_flight_state == LANDED)
            logger_finish();
        }
      }
    }

    drain_imu2();

    poll_log_commands();
    if (dump_active)
      continue;
    logger_poll();
    rfm_poll(); /* Resume decision timeout if the IMU is silent. */
    uint32_t now = now_ms();

    if (!imu_started && (uint32_t)(now - last_imu_command_ms) >= 1000U) {
      if (usart_write(&uart1, (const uint8_t *)imu_command,
                      sizeof(imu_command) - 1U)) {
        last_imu_command_ms = now;
      }
    }
  }
}
