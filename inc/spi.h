#ifndef SPI_H_
#define SPI_H_

#define SPI_TRANSFER_TIMEOUT_MS 300U
#include "stm32f413xx.h"
#include <stdbool.h>
#include <stddef.h>
#include "timer.h"

typedef enum {
  SPI_RESULT_NONE,
  SPI_RESULT_PENDING,
  SPI_RESULT_OK,
  SPI_RESULT_FAILED
} spi_result_t;

typedef struct spi spi_t;

/* One instance per SPI peripheral. Each port uses its own pair of DMA streams
 * (TX and RX); pick them and their request channels from the DMA request
 * mapping table in RM0430. The driver derives the stream numbers (for the
 * interrupt flag registers) from tx_dma/rx_dma and the DMA clock from dma.
 */
struct spi {
  SPI_TypeDef *regs;

  DMA_TypeDef *dma;              /* DMA1 or DMA2. */
  DMA_Stream_TypeDef *tx_dma;    /* Stream on that controller for TX. */
  DMA_Stream_TypeDef *rx_dma;    /* Stream on that controller for RX. */
  uint8_t tx_dma_channel;        /* Request channel (CHSEL 0-15) for TX. */
  uint8_t rx_dma_channel;        /* Request channel (CHSEL 0-15) for RX. */

  /* CR1 bits set per port: clock mode (SPI_CR1_CPOL, SPI_CR1_CPHA) and
   * baud rate divider (SPI_CR1_BR_x). MSTR, SSM, SSI and SPE are added by
   * the driver. 0 = mode 0, fPCLK/2. */
  uint32_t cr1;

  IRQn_Type tx_dma_irqn;
  IRQn_Type rx_dma_irqn;
  IRQn_Type irqn;

  uint32_t transfer_start_ms;

  uint8_t rx_dummy;
  uint8_t tx_dummy;

  volatile bool rx_dma_done;
  volatile bool tx_dma_done;
  volatile bool error;
  bool busy;
  volatile spi_result_t result;

  void (*enable_clock)(void);
  void (*init_gpio)(void);
  void (*reset_periphreal)(spi_t *port);
  /* Drive this bus's chip select high (deselect). Used by spi_recover(). */
  void (*cs_high)(void);
};

void spi_init(spi_t *port);

bool spi_transfer_dma(spi_t *port, const uint8_t *tx, uint8_t *rx,
                      uint32_t len);

/* True when no transfer is running and no result is waiting to be taken.
 * On a shared bus, a device must check this before driving its chip select
 * low, and leave the bus alone (retry later) when it is false. */
bool spi_idle(const spi_t *port);

void spi_handle_irq(spi_t *port);

void spi_handle_tx_dma_irq(spi_t *port);

void spi_handle_rx_dma_irq(spi_t *port);

void spi_poll(spi_t *port);

bool spi_recover(spi_t *port);

/* Reapply port->cr1 / master settings after an RCC reset of the peripheral.
 * For use inside a board's reset_periphreal(); leaves SPE clear. */
void spi_reconfigure(spi_t *port);

spi_result_t spi_take_result(spi_t *port);

#endif // SPI_H_