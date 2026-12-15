#include "spi_board.h"
#include "flash_mem.h"

static void hardwareSPI1Init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  (void)RCC->AHB1ENR;

  // Pre-load CS high before making output
  GPIOA->BSRR = (1U << 4);

  // Push-Pull on PA4/5/7, PA6 is irrelevant as it is MISO
  GPIOA->OTYPER &= ~((1U << 4) | (1U << 5) | (1U << 7));

  // CS (PA4) pull-up, SCLK (PA5) pull-up for mode 3 (idles high), none for
  // MISO/MOSI (PA6/7)
  GPIOA->PUPDR &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->PUPDR |= ((1U << 4 * 2) | (1U << 5 * 2));

  // Clear PA5/6/7 alternate function, then set to SPI1 (AF5) (PA4 keep as GPIO,
  // as CS needs to be GPIO)
  GPIOA->AFR[0] &=
      ~((0xFU << 4 * 4) | (0xFU << 5 * 4) | (0xFU << 6 * 4) | (0xFU << 7 * 4));
  GPIOA->AFR[0] |= ((5U << 5 * 4) | (5U << 6 * 4) | (5U << 7 * 4));

  // Medium Speed for PA4/5/7 (None for PA6 doesn't need it since it is MISO)
  GPIOA->OSPEEDR &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->OSPEEDR |= ((1U << 4 * 2) | (1U << 5 * 2) | (1U << 7 * 2));

  // Clear PA4/5/6/7 and then set them to alternate function, keep PA4 (CS) as
  // GPIO
  GPIOA->MODER &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->MODER |=
      ((1U << 4 * 2) | (2U << 5 * 2) | (2U << 6 * 2) | (2U << 7 * 2));
}

static void spi1_enable_clock(void) {
  RCC->APB2ENR |= RCC_APB2ENR_SPI1EN;
  RCC->APB2LPENR |= RCC_APB2LPENR_SPI1LPEN;
  (void)RCC->APB2ENR;
  (void)RCC->APB2LPENR;
}

static void spi1_reset_periphreal(spi_t *port) {
  RCC->APB2RSTR |= RCC_APB2RSTR_SPI1RST;
  (void)RCC->APB2RSTR;

  RCC->APB2RSTR &= ~RCC_APB2RSTR_SPI1RST;
  (void)RCC->APB2RSTR;
  spi_reconfigure(port);
}

/* IMU #2 (H3LIS331DL) shares SCK/MISO/MOSI (PA5/6/7) with the flash and has
 * its own chip select on PB12 (GPIO, active low). Driven high before any bus
 * traffic so the sensor ignores the flash's transfers. */
static void imu2_cs_init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
  (void)RCC->AHB1ENR;

  GPIOB->BSRR = (1U << 12);           // Pre-load high (deselected).
  GPIOB->OTYPER &= ~(1U << 12);       // Push-pull.
  GPIOB->PUPDR &= ~(3U << 12 * 2);
  GPIOB->PUPDR |= (1U << 12 * 2);     // Pull-up.
  GPIOB->OSPEEDR &= ~(3U << 12 * 2);
  GPIOB->OSPEEDR |= (1U << 12 * 2);   // Medium speed.
  GPIOB->MODER &= ~(3U << 12 * 2);
  GPIOB->MODER |= (1U << 12 * 2);     // Output.
}

static void imu2_cs_high(void) { GPIOB->BSRR = (1U << 12); }

static void imu2_cs_low(void) { GPIOB->BSRR = (1U << (12 + 16)); }

static void flash_cs_high(void) { GPIOA->BSRR = (1U << 4); }

static void flash_cs_low(void) { GPIOA->BSRR = (1U << 20); }

/* Deselect every device on the shared bus (used by spi_recover()). */
static void spi1_deselect_all(void) {
  flash_cs_high();
  imu2_cs_high();
}

spi_t spi1 = {
    .regs = SPI1,
    .dma = DMA2,
    .tx_dma = DMA2_Stream3,
    .rx_dma = DMA2_Stream0,
    .tx_dma_channel = 3U, /* SPI1_TX: DMA2 Stream 3, channel 3 */
    .rx_dma_channel = 3U, /* SPI1_RX: DMA2 Stream 0, channel 3 */
    /* Mode 3, fPCLK/8: APB2 = 50 MHz -> 6.25 MHz. The H3LIS331DL allows at
     * most 10 MHz and needs mode 3; the W25Q256JV supports modes 0 and 3. */
    .cr1 = SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_BR_1,
    .tx_dma_irqn = DMA2_Stream3_IRQn,
    .rx_dma_irqn = DMA2_Stream0_IRQn,
    .irqn = SPI1_IRQn,
    .enable_clock = spi1_enable_clock,
    .init_gpio = hardwareSPI1Init,
    .reset_periphreal = spi1_reset_periphreal,
    .cs_high = spi1_deselect_all,
    .busy = false,
    .rx_dma_done = false,
    .tx_dma_done = false,
    .error = false,
    .tx_dummy = 0xFFU,
    .rx_dummy = 0xFFU,
    .result = SPI_RESULT_NONE,
};

imu2_t imu2 = {
    .spi = &spi1, /* Shared with the flash. */
    .cs_high = imu2_cs_high,
    .cs_low = imu2_cs_low,
};

flash_t flash = {
    .spi = &spi1,
    .cs_high = flash_cs_high,
    .cs_low = flash_cs_low,
};

void board_spi_init(void) {
  imu2_cs_init(); /* Both chip selects high before the bus is enabled. */
  spi_init(&spi1);
  flash_init(&flash);
}