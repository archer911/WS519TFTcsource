#ifndef __FLASH_W25Q_H
#define __FLASH_W25Q_H

#include "stm32f1xx_hal.h"

/* W25Q128JV capacity: 16 MByte */
#define W25Q128_SIZE        0x1000000u
#define W25Q_PAGE_SIZE       256u
#define W25Q_SECTOR_SIZE     4096u

/* Expected JEDEC ID: EF 40 18 (manufacturer EF, type 40, capacity 18) */
#define W25Q128_JEDEC_ID     0xEF4018u

/*
 * Wiring (schematic U7 W25Q128JV):
 *   EE_CS  -> PA0  (MCU output, chip select)
 *   EE_DO  -> PA1  (MCU input,  flash DO / MISO)
 *   EE_DI  -> PA2  (MCU output, flash DI / MOSI)
 *   EE_CLK -> PA3  (MCU output, SPI clock)
 *   /WP and /RST tied to VDD on board, no software control.
 */

void     w25q_init(void);
uint32_t w25q_read_id(void);
uint8_t  w25q_read(uint32_t addr, uint8_t *buf, uint16_t len);
uint8_t  w25q_write_record(uint32_t addr, const uint8_t *rec, uint16_t len);
uint8_t  w25q_erase_sector(uint32_t addr);
uint8_t  w25q_is_empty(uint32_t addr, uint16_t len);
void     w25q_wakeup(void);
void     w25q_power_down(void);

#endif
