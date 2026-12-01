#ifndef SPI_BOARD_H_
#define SPI_BOARD_H_

#include "spi.h"
#include "flash_mem.h"
#include "imu2.h"

extern spi_t spi1;
extern spi_t spi2;
extern flash_t flash;
extern imu2_t imu2;
void board_spi_init(void);
#endif // SPI_BOARD_H_