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
#include "log_commands.h"

#include <stdbool.h>
#include <stdint.h>

const char imu_command[] = "$VNWRG,75,2,8,05,0108,0020*XX\r\n";

uint8_t imu_packet[PACKET_SIZE];
IMUState state;
vn_kf_t kalman_filter;

static float maxAltitude;

State current_flight_state = STANDBY;
uint8_t synced;

static bool imu_started = false;
static uint32_t last_imu_command_ms;

int main(void) {
  vn_kf_init(&kalman_filter, 0.5f, 0.01f, 0.5f);

  hardwareInit();
  rfm_init(&current_flight_state, &maxAltitude, &state, &kalman_filter);
  board_usart_init();
  board_spi_init();

  usart_write(&uart1, (const uint8_t *)imu_command, sizeof(imu_command) - 1U);
  delay_ms(500U);
  last_imu_command_ms = now_ms();

  logger_init(&flash);
  rfm_wait_for_log_scan(); /* Finds an interrupted log; see reset_failure_mode.h */

  while (1) {
    FlightState_LatchPoll(); /* Drop the latches after the hold time. */
    led_blink_poll(oscillate);
    spi_poll(&spi1);
    flash_poll(&flash);

    if (log_commands_dump_active()) {
      if (log_commands_dump_poll())
        synced = 0; /* IMU UART restarted: resync on the next header. */
      continue;
    }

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
        // usart_write(&uart2, (const uint8_t*) imu_packet, sizeof(imu_packet));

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

    log_commands_poll(current_flight_state); /* LOG STATUS/CLEAR/DUMP */
    if (log_commands_dump_active())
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
