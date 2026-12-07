#include "spi.h"

/* ---- DMA stream helpers ---------------------------------------------------
 * Each DMA controller has 8 streams. Their interrupt flags live in LISR/LIFCR
 * (streams 0-3) or HISR/HIFCR (streams 4-7), 6 bits per stream at bit offsets
 * 0, 6, 16, 22. The helpers below return/clear one stream's flags normalized
 * to the stream-0 positions, so callers can test them with DMA_LISR_xxIF0.
 */
#define DMA_STREAM_FLAGS                                                       \
  (DMA_LISR_FEIF0 | DMA_LISR_DMEIF0 | DMA_LISR_TEIF0 | DMA_LISR_HTIF0 |        \
   DMA_LISR_TCIF0)

/* Stream number 0-7, from the stream's address inside its controller. */
static uint32_t dma_stream_number(const spi_t *port,
                                  const DMA_Stream_TypeDef *stream) {
  return ((uint32_t)stream - (uint32_t)port->dma - 0x10U) / 0x18U;
}

static uint32_t dma_flag_shift(uint32_t stream_number) {
  static const uint8_t shift[4] = {0U, 6U, 16U, 22U};
  return shift[stream_number & 3U];
}

static void clear_dma_flags(spi_t *port, const DMA_Stream_TypeDef *stream) {
  uint32_t n = dma_stream_number(port, stream);
  uint32_t mask = DMA_STREAM_FLAGS << dma_flag_shift(n);
  if (n < 4U)
    port->dma->LIFCR = mask;
  else
    port->dma->HIFCR = mask;
}

static uint32_t read_dma_flags(const spi_t *port,
                               const DMA_Stream_TypeDef *stream) {
  uint32_t n = dma_stream_number(port, stream);
  uint32_t status = n < 4U ? port->dma->LISR : port->dma->HISR;
  return (status >> dma_flag_shift(n)) & DMA_STREAM_FLAGS;
}

static void clear_all_dma_flags(spi_t *port) {
  clear_dma_flags(port, port->tx_dma);
  clear_dma_flags(port, port->rx_dma);
}

/* CR1 for master mode with software NSS, plus this port's mode/baud bits. */
static uint32_t spi_master_cr1(const spi_t *port) {
  return (port->cr1 & ~(SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_SPE)) |
         SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI;
}

static void spi_dma_init(spi_t *port) {
  // Enable the clock for this port's DMA controller.
  if (port->dma == DMA1) {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA1EN;
    RCC->AHB1LPENR |= RCC_AHB1LPENR_DMA1LPEN;
  } else {
    RCC->AHB1ENR |= RCC_AHB1ENR_DMA2EN;
    RCC->AHB1LPENR |= RCC_AHB1LPENR_DMA2LPEN;
  }

  (void)RCC->AHB1ENR;
  (void)RCC->AHB1LPENR;

  // Request Disable
  port->rx_dma->CR &= ~DMA_SxCR_EN;
  port->tx_dma->CR &= ~DMA_SxCR_EN;

  while (port->rx_dma->CR & DMA_SxCR_EN) {
  }
  while (port->tx_dma->CR & DMA_SxCR_EN) {
  }

  // This port's request channel; byte-size transfers; normal mode
  // Periphreal increment disabled
  // RX: implied DIR = 00 (periphreal to memory); TX: DIR = 01
  port->rx_dma->CR =
      (((uint32_t)port->rx_dma_channel << DMA_SxCR_CHSEL_Pos) &
       DMA_SxCR_CHSEL_Msk) |
      DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE;

  port->tx_dma->CR =
      (((uint32_t)port->tx_dma_channel << DMA_SxCR_CHSEL_Pos) &
       DMA_SxCR_CHSEL_Msk) |
      DMA_SxCR_MINC | DMA_SxCR_TCIE | DMA_SxCR_TEIE | DMA_SxCR_DMEIE |
      DMA_SxCR_DIR_0;

  // Direct mode: FIFO disabled.
  port->rx_dma->FCR = 0;
  port->tx_dma->FCR = 0;

  // Both directions use SPI's data register.
  port->rx_dma->PAR = (uint32_t)&port->regs->DR;
  port->tx_dma->PAR = (uint32_t)&port->regs->DR;

  // Clear pending DMA interrupt flags for this port's two streams.
  clear_all_dma_flags(port);

  NVIC_SetPriority(port->irqn, 6U);
  NVIC_SetPriority(port->rx_dma_irqn, 6U);
  NVIC_SetPriority(port->tx_dma_irqn, 6U);

  NVIC_ClearPendingIRQ(port->rx_dma_irqn);
  NVIC_ClearPendingIRQ(port->tx_dma_irqn);

  NVIC_EnableIRQ(port->rx_dma_irqn);
  NVIC_EnableIRQ(port->tx_dma_irqn);
}

void spi_init(spi_t *port) {
  port->enable_clock();
  port->init_gpio();

  // MSB-first bit order, 8-bit frames.
  port->regs->CR1 = 0;
  port->regs->CR2 = 0;
  port->regs->I2SCFGR = 0; // Selects SPI rather than I2S

  // Master, software NSS, plus this port's clock mode and baud rate (port->cr1).
  port->regs->CR1 = spi_master_cr1(port);

  spi_dma_init(port);

  NVIC_ClearPendingIRQ(port->irqn);
  NVIC_EnableIRQ(port->irqn);

  // No RXNEIE or TXEIE since we are using DMA
  port->regs->CR2 |= SPI_CR2_ERRIE;

  port->regs->CR1 |= SPI_CR1_SPE;
}

bool spi_transfer_dma(spi_t *port, const uint8_t *tx, uint8_t *rx,
                      uint32_t len) {

  if (port == NULL || len == 0U || len > 65535U) {
    return false;
  }

  if (port->busy || port->error || port->result != SPI_RESULT_NONE) {
    return false;
  }

  if ((port->tx_dma->CR & DMA_SxCR_EN) || (port->rx_dma->CR & DMA_SxCR_EN)) {
    return false;
  }

  uint32_t saved = __get_PRIMASK();

  __disable_irq();

  if (port->error || port->result != SPI_RESULT_NONE ||
      (port->regs->SR & (SPI_SR_BSY | SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) ||
      (port->tx_dma->CR & DMA_SxCR_EN) || (port->rx_dma->CR & DMA_SxCR_EN)) {
    __set_PRIMASK(saved);
    return false;
  }

  port->tx_dma->NDTR = len;
  if (tx != NULL) {
    // Trasmit len bytes
    port->tx_dma->M0AR = (uint32_t)tx;
    port->tx_dma->CR |= DMA_SxCR_MINC; // Advance through the buffer
  } else if (tx == NULL) {
    port->tx_dma->M0AR = (uint32_t)&port->tx_dummy;
    port->tx_dma->CR &= ~DMA_SxCR_MINC;
  }

  port->rx_dma->NDTR = len;
  if (rx != NULL) {
    port->rx_dma->M0AR = (uint32_t)rx;
    port->rx_dma->CR |= DMA_SxCR_MINC;
  } else if (rx == NULL) {
    // Discard Recieved bytes into persistent dummy
    port->rx_dma->M0AR = (uint32_t)&port->rx_dummy;
    port->rx_dma->CR &= ~DMA_SxCR_MINC;
  }

  // Clear old flags
  clear_all_dma_flags(port);

  port->busy = true;
  port->tx_dma_done = false;
  port->rx_dma_done = false;
  port->transfer_start_ms = now_ms();
  port->result = SPI_RESULT_PENDING;

  __DMB();
  port->rx_dma->CR |= DMA_SxCR_EN;
  port->regs->CR2 |= SPI_CR2_RXDMAEN;

  port->tx_dma->CR |= DMA_SxCR_EN;
  port->regs->CR2 |= SPI_CR2_TXDMAEN;
  __set_PRIMASK(saved);
  return true;
}

void spi_handle_irq(spi_t *port) {
  uint32_t status = port->regs->SR;
  if (status & (SPI_SR_FRE | SPI_SR_OVR | SPI_SR_MODF)) {
    // Disable error interrupts and disable further dma transfer
    port->regs->CR2 &= ~(SPI_CR2_ERRIE | SPI_CR2_RXDMAEN | SPI_CR2_TXDMAEN);
    port->error = true;
    port->result = SPI_RESULT_FAILED;
  }
}

/* Reapply this port's configuration after its RCC reset (leaves SPE clear).
 * Called by each board's reset_periphreal() after pulsing the RCC reset bit. */
void spi_reconfigure(spi_t *port) {
  port->regs->I2SCFGR = 0;
  port->regs->CR2 = 0;
  port->regs->CR1 = spi_master_cr1(port);
}

bool spi_recover(spi_t *port) {
  if (port == NULL) {
    return false;
  }

  port->error = true;
  port->busy = true;
  port->result = SPI_RESULT_FAILED;

  port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);

  // Stop both DMA streams before accessing DR ourselves.
  port->rx_dma->CR &= ~DMA_SxCR_EN;
  port->tx_dma->CR &= ~DMA_SxCR_EN;

  uint32_t start = now_ms();

  while ((port->rx_dma->CR & DMA_SxCR_EN) || (port->tx_dma->CR & DMA_SxCR_EN)) {
    if ((uint32_t)(now_ms() - start) >= 10U) {
      return false;
    }
  }

  // Let any in-progress SPI transmission finish.
  start = now_ms();
  bool spi_timed_out = false;

  while (port->regs->SR & SPI_SR_BSY) {
    if ((uint32_t)(now_ms() - start) >= 10U) {
      spi_timed_out = true;
      break;
    }
  }

  if (spi_timed_out) {
    // Fallback: reset/configure SPI, leaving SPE cleared.
    port->reset_periphreal(port);
    if (port->cs_high != NULL)
      port->cs_high();
  } else {
    if (port->cs_high != NULL)
      port->cs_high();

    /*
     * OVR: read DR, then SR.
     * FRE: reading SR clears it.
     * MODF: read SR, then write CR1.
     *
     * Perform the combined sequence even if a flag was
     * already observed/cleared by the ISR.
     */
    (void)port->regs->DR;
    (void)port->regs->SR;

    // Restore master settings; MODF may have cleared MSTR/SPE.
    // Preserve baud rate and other configured CR1 fields.
    port->regs->CR1 = (port->regs->CR1 & ~SPI_CR1_SPE) | SPI_CR1_MSTR |
                      SPI_CR1_SSM | SPI_CR1_SSI;
  }

  // This port's TX and RX streams.
  clear_all_dma_flags(port);

  NVIC_ClearPendingIRQ(port->rx_dma_irqn);
  NVIC_ClearPendingIRQ(port->tx_dma_irqn);

  NVIC_ClearPendingIRQ(port->irqn);

  port->tx_dma_done = false;
  port->rx_dma_done = false;

  port->regs->CR1 |= SPI_CR1_SPE;

  // Confirm the peripheral isn't still faulted.
  if (port->regs->SR & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE)) {
    return false;
  }

  port->error = false;
  port->busy = false;
  port->regs->CR2 |= SPI_CR2_ERRIE;

  return true;
}

void spi_handle_tx_dma_irq(spi_t *port) {
  uint32_t status = read_dma_flags(port, port->tx_dma);

  clear_dma_flags(port, port->tx_dma);

  if (status & (DMA_LISR_DMEIF0 | DMA_LISR_TEIF0)) {
    // Disable error interupts and TX/RX DMA
    port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);
    port->error = true;
    port->result = SPI_RESULT_FAILED;
  } else if (status & DMA_LISR_TCIF0) {
    // Disable TX DMA requests
    port->regs->CR2 &= ~SPI_CR2_TXDMAEN;
    port->tx_dma_done = true;
  }
}

void spi_handle_rx_dma_irq(spi_t *port) {
  uint32_t status = read_dma_flags(port, port->rx_dma);

  clear_dma_flags(port, port->rx_dma);

  if (status & (DMA_LISR_DMEIF0 | DMA_LISR_TEIF0)) {
    // Disable error interupts and TX/RX DMA
    port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);
    port->error = true;
    port->result = SPI_RESULT_FAILED;
  } else if (status & DMA_LISR_TCIF0) {
    // Disable RX DMA requests
    port->regs->CR2 &= ~SPI_CR2_RXDMAEN;
    port->rx_dma_done = true;
  }
}

void spi_poll(spi_t *port) {
  if (port == NULL)
    return;
  if (port->error) {
    (void)spi_recover(port);
    return;
  }
  if (!port->busy)
    return;

  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  uint32_t sr = port->regs->SR;

  /* ISR events and hardware status are rechecked before publishing success. */
  if (port->error || (sr & (SPI_SR_OVR | SPI_SR_MODF | SPI_SR_FRE))) {
    port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);
    port->error = true;
    port->result = SPI_RESULT_FAILED;
  } else if (port->tx_dma_done && port->rx_dma_done &&
             !(port->tx_dma->CR & DMA_SxCR_EN) &&
             !(port->rx_dma->CR & DMA_SxCR_EN) && (sr & SPI_SR_TXE) &&
             !(sr & SPI_SR_BSY)) {
    port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN);
    __DMB();
    port->result = SPI_RESULT_OK;
    port->busy = false;
  } else if ((uint32_t)(now_ms() - port->transfer_start_ms) >=
             SPI_TRANSFER_TIMEOUT_MS) {
    port->regs->CR2 &= ~(SPI_CR2_TXDMAEN | SPI_CR2_RXDMAEN | SPI_CR2_ERRIE);
    port->error = true;
    port->result = SPI_RESULT_FAILED;
  }
  __set_PRIMASK(saved);
}

bool spi_idle(const spi_t *port) {
  return port != NULL && !port->busy && !port->error &&
         port->result == SPI_RESULT_NONE;
}

spi_result_t spi_take_result(spi_t *port) {
  if (port == NULL)
    return SPI_RESULT_NONE;

  uint32_t saved = __get_PRIMASK();
  __disable_irq();
  spi_result_t result = SPI_RESULT_NONE;

  if (!port->busy && !port->error &&
      (port->result == SPI_RESULT_OK || port->result == SPI_RESULT_FAILED)) {
    result = port->result;
    port->result = SPI_RESULT_NONE;
  }
  __set_PRIMASK(saved);
  return result;
}