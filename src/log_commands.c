#include "log_commands.h"

#include "log.h"
#include "reset_failure_mode.h"
#include "usart_board.h"

#include <stdint.h>
#include <string.h>

static bool dump_active;
static bool dump_queued;

static bool dump_send(const uint8_t *data, uint32_t length) {
  return usart_write(&uart2, data, length);
}

bool log_commands_dump_active(void) { return dump_active; }

bool log_commands_dump_poll(void) {
  /* Discard commands sent during the binary stream. */
  uint8_t byte;
  for (uint32_t i = 0; i < BUFFER_SIZE && usart_read(&uart2, &byte, 1U); ++i) {
  }
  if (!dump_queued)
    dump_queued = logger_dump_poll(dump_send);
  if (!dump_queued || atomic_load(&uart2.tx->count) != 0U ||
      !(uart2.regs->SR & USART_SR_TC))
    return false;

  /* USART1 RX IRQ is disabled. Drop queued bytes and clear hardware errors. */
  init_buf(uart1.rx);
  (void)uart1.regs->SR;
  (void)uart1.regs->DR;
  NVIC_ClearPendingIRQ(uart1.irqn);
  NVIC_EnableIRQ(uart1.irqn);
  dump_active = false;
  return true;
}

void log_commands_poll(State flight_state) {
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

    bool on_ground = flight_state == STANDBY || flight_state == LANDED;
    if (!overflow && length == 10U && memcmp(command, "LOG STATUS", 10U) == 0) {
      reply = logger_status_reply();
    } else if (!overflow && length == 9U &&
               memcmp(command, "LOG CLEAR", 9U) == 0) {
      bool cleared = on_ground && logger_request_clear();
      if (cleared)
        rfm_clear_in_flight();
      reply = cleared ? "LOG CLEARING\r\n" : "LOG CLEAR REFUSED\r\n";
    } else if (!overflow && length == 8U &&
               memcmp(command, "LOG DUMP", 8U) == 0) {
      if (on_ground && logger_request_dump()) {
        NVIC_DisableIRQ(uart1.irqn);
        dump_active = true;
        dump_queued = false;
      } else {
        reply = "\r\nLOG DUMP REFUSED\r\n";
      }
    } else if (!overflow && length == 7U && memcmp(command, "VERSION", 7U) == 0) {
      reply = "Subscale v1.1 ELEVATOR TEST, Added Reset Recovery\r\n";
    }
    length = 0;
    overflow = false;
    if (reply != NULL || dump_active)
      return;
  }
}
