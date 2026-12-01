#include "spi_board.h"
#include "flash_mem.h"

static void hardwareSPI1Init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN;
  (void)RCC->AHB1ENR;

  // Pre-load CS high before making output
  GPIOA->BSRR = (1U << 4);

  // Push-Pull on PA4/5/7, PA6 is irrelevant as it is MISO
  GPIOA->OTYPER &= ~((1U << 4) | (1U << 5) | (1U << 7));

  // CS (PA4) Pull up, SCLK (PA5) pull down, none for MISO/MOSI (PA6/7)
  GPIOA->PUPDR &=
      ~((3U << 4 * 2) | (3U << 5 * 2) | (3U << 6 * 2) | (3U << 7 * 2));
  GPIOA->PUPDR |= ((1U << 4 * 2) | (2U << 5 * 2));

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

/* SPI2: H3LIS331DL accelerometer (IMU #2).
 * PB12 = CS (GPIO, active low), PB13 = SCK, PB14 = MISO, PB15 = MOSI (AF5).
 * Mode 3: SCK idles high, so SCK gets a pull-up (SPI1 uses mode 0 / pull-down).
 */
static void hardwareSPI2Init(void) {
  RCC->AHB1ENR |= RCC_AHB1ENR_GPIOBEN;
  (void)RCC->AHB1ENR;

  // Pre-load CS high (deselected) before making it an output.
  GPIOB->BSRR = (1U << 12);

  // Push-pull on PB12/13/15; PB14 is MISO (input).
  GPIOB->OTYPER &= ~((1U << 12) | (1U << 13) | (1U << 15));

  // CS (PB12) pull-up, SCK (PB13) pull-up for mode 3 idle-high,
  // none for MISO/MOSI (PB14/15).
  GPIOB->PUPDR &=
      ~((3U << 12 * 2) | (3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));
  GPIOB->PUPDR |= ((1U << 12 * 2) | (1U << 13 * 2));

  // PB13/14/15 to SPI2 (AF5); PB12 stays GPIO for software CS.
  GPIOB->AFR[1] &= ~((0xFU << (12 - 8) * 4) | (0xFU << (13 - 8) * 4) |
                     (0xFU << (14 - 8) * 4) | (0xFU << (15 - 8) * 4));
  GPIOB->AFR[1] |=
      ((5U << (13 - 8) * 4) | (5U << (14 - 8) * 4) | (5U << (15 - 8) * 4));

  // Medium speed for PB12/13/15 (MISO is an input).
  GPIOB->OSPEEDR &=
      ~((3U << 12 * 2) | (3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));
  GPIOB->OSPEEDR |= ((1U << 12 * 2) | (1U << 13 * 2) | (1U << 15 * 2));

  // PB12 output; PB13/14/15 alternate function.
  GPIOB->MODER &=
      ~((3U << 12 * 2) | (3U << 13 * 2) | (3U << 14 * 2) | (3U << 15 * 2));
  GPIOB->MODER |=
      ((1U << 12 * 2) | (2U << 13 * 2) | (2U << 14 * 2) | (2U << 15 * 2));
}

static void spi2_enable_clock(void) {
  RCC->APB1ENR |= RCC_APB1ENR_SPI2EN;
  RCC->APB1LPENR |= RCC_APB1LPENR_SPI2LPEN;
  (void)RCC->APB1ENR;
  (void)RCC->APB1LPENR;
}

static void spi2_reset_periphreal(spi_t *port) {
  RCC->APB1RSTR |= RCC_APB1RSTR_SPI2RST;
  (void)RCC->APB1RSTR;

  RCC->APB1RSTR &= ~RCC_APB1RSTR_SPI2RST;
  (void)RCC->APB1RSTR;
  spi_reconfigure(port);
}

static void imu2_cs_high(void) { GPIOB->BSRR = (1U << 12); }

static void imu2_cs_low(void) { GPIOB->BSRR = (1U << (12 + 16)); }

static void flash_cs_high(void) { GPIOA->BSRR = (1U << 4); }

static void flash_cs_low(void) { GPIOA->BSRR = (1U << 20); }

spi_t spi1 = {
    .regs = SPI1,
    .dma = DMA2,
    .tx_dma = DMA2_Stream3,
    .rx_dma = DMA2_Stream0,
    .tx_dma_channel = 3U, /* SPI1_TX: DMA2 Stream 3, channel 3 */
    .rx_dma_channel = 3U, /* SPI1_RX: DMA2 Stream 0, channel 3 */
    .cr1 = 0U,            /* Mode 0, fPCLK/2 (unchanged from before) */
    .tx_dma_irqn = DMA2_Stream3_IRQn,
    .rx_dma_irqn = DMA2_Stream0_IRQn,
    .irqn = SPI1_IRQn,
    .enable_clock = spi1_enable_clock,
    .init_gpio = hardwareSPI1Init,
    .reset_periphreal = spi1_reset_periphreal,
    .cs_high = flash_cs_high,
    .busy = false,
    .rx_dma_done = false,
    .tx_dma_done = false,
    .error = false,
    .tx_dummy = 0xFFU,
    .rx_dummy = 0xFFU,
    .result = SPI_RESULT_NONE,
};

/* SPI2 on APB1 (50 MHz). /8 = 6.25 MHz: the H3LIS331DL needs a clock period
 * of at least 100 ns (10 MHz max); /4 would be 12.5 MHz. */
spi_t spi2 = {
    .regs = SPI2,
    .dma = DMA1,
    .tx_dma = DMA1_Stream4,
    .rx_dma = DMA1_Stream3,
    .tx_dma_channel = 0U, /* SPI2_TX: DMA1 Stream 4, channel 0 */
    .rx_dma_channel = 0U, /* SPI2_RX: DMA1 Stream 3, channel 0 */
    .cr1 = SPI_CR1_CPOL | SPI_CR1_CPHA | SPI_CR1_BR_1, /* Mode 3, fPCLK/8 */
    .tx_dma_irqn = DMA1_Stream4_IRQn,
    .rx_dma_irqn = DMA1_Stream3_IRQn,
    .irqn = SPI2_IRQn,
    .enable_clock = spi2_enable_clock,
    .init_gpio = hardwareSPI2Init,
    .reset_periphreal = spi2_reset_periphreal,
    .cs_high = imu2_cs_high,
    .busy = false,
    .rx_dma_done = false,
    .tx_dma_done = false,
    .error = false,
    .tx_dummy = 0xFFU,
    .rx_dummy = 0xFFU,
    .result = SPI_RESULT_NONE,
};

imu2_t imu2 = {
    .spi = &spi2,
    .cs_high = imu2_cs_high,
    .cs_low = imu2_cs_low,
};

flash_t flash = {
    .spi = &spi1,
    .cs_high = flash_cs_high,
    .cs_low = flash_cs_low,
};

void board_spi_init(void) {
  spi_init(&spi1);
  flash_init(&flash);
  spi_init(&spi2);
}