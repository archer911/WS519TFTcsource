/**
 ****************************************************************************************************
 * @file        flash_w25q.c
 * @brief       W25Q128JV external Flash, software SPI on PA0/PA1/PA2/PA3
 *              CS=PA0, DO(MISO)=PA1, DI(MOSI)=PA2, CLK=PA3
 ****************************************************************************************************
 */
#include "./BSP/FLASH/flash_w25q.h"
#include "./SYSTEM/delay/delay.h"

/* SPI command set (W25Q128JV) */
#define CMD_WREN        0x06u   /* Write Enable */
#define CMD_WRDI        0x04u   /* Write Disable */
#define CMD_RDSR1       0x05u   /* Read Status Register-1 */
#define CMD_PP          0x02u   /* Page Program */
#define CMD_SE          0x20u   /* Sector Erase 4KB */
#define CMD_READ        0x03u   /* Read Data */
#define CMD_RDID        0x9Fu  /* Read JEDEC ID */
#define CMD_RSTEN       0x66u  /* Reset Enable */
#define CMD_RST         0x99u  /* Reset Device */
#define CMD_DPD         0xB9u   /* Deep Power Down */
#define CMD_WUP         0xABu  /* Release from DPD */

#define SR1_BUSY        0x01u
#define SR1_WEL         0x02u

#define CS_PORT         GPIOA
#define CS_PIN          GPIO_PIN_0
#define DO_PIN          GPIO_PIN_1
#define DI_PIN          GPIO_PIN_2
#define CLK_PIN         GPIO_PIN_3

static void cs_low(void)  { HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_RESET); }
static void cs_high(void)  { HAL_GPIO_WritePin(CS_PORT, CS_PIN, GPIO_PIN_SET); }
static void di_set(void)  { HAL_GPIO_WritePin(CS_PORT, DI_PIN, GPIO_PIN_SET); }
static void di_clr(void)  { HAL_GPIO_WritePin(CS_PORT, DI_PIN, GPIO_PIN_RESET); }
static void clk_set(void)  { HAL_GPIO_WritePin(CS_PORT, CLK_PIN, GPIO_PIN_SET); }
static void clk_clr(void) { HAL_GPIO_WritePin(CS_PORT, CLK_PIN, GPIO_PIN_RESET); }
static uint8_t do_read(void) { return HAL_GPIO_ReadPin(CS_PORT, DO_PIN); }

/* Full-duplex SPI byte transfer, mode 0 (CPOL=0, CPHA=0), MSB first */
static uint8_t spi_xfer(uint8_t tx)
{
    uint8_t i;
    uint8_t rx = 0;

    for(i = 0; i < 8; i++)
    {
        if(tx & 0x80) { di_set(); } else { di_clr(); }
        tx <<= 1;

        clk_set();
        delay_us(1);
        rx <<= 1;
        if(do_read()) { rx |= 0x01u; }
        clk_clr();
        delay_us(1);
    }
    return rx;
}

static uint8_t read_sr1(void)
{
    uint8_t sr;
    cs_low();
    spi_xfer(CMD_RDSR1);
    sr = spi_xfer(0xFF);
    cs_high();
    return sr;
}

/* Wait until device leaves busy state, with timeout guard */
static uint8_t wait_busy(void)
{
    uint32_t t = 0;
    while(read_sr1() & SR1_BUSY)
    {
        delay_us(100);
        if(++t > 300000u) { return 1u; }   /* timeout */
    }
    return 0u;
}

static void write_enable(void)
{
    cs_low();
    spi_xfer(CMD_WREN);
    cs_high();
    delay_us(1);
}

void w25q_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* CS, DI, CLK: push-pull output; DO: input pull-up */
    gpio.Pin   = CS_PIN | DI_PIN | CLK_PIN;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(CS_PORT, &gpio);

    gpio.Pin  = DO_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(CS_PORT, &gpio);

    cs_high();
    clk_clr();
    di_clr();

    /* Reset device to a known state */
    cs_low();
    spi_xfer(CMD_RSTEN);
    cs_high();
    delay_us(1);
    cs_low();
    spi_xfer(CMD_RST);
    cs_high();
    delay_ms(5);
    wait_busy();
    w25q_power_down();             /* 初始化完先让它睡下 */
}

uint32_t w25q_read_id(void)
{
    uint32_t id;
    w25q_wakeup();                 /* 先退出深掉电 */
    cs_low();
    spi_xfer(CMD_RDID);
    id  = ((uint32_t)spi_xfer(0xFF)) << 16;
    id |= ((uint32_t)spi_xfer(0xFF)) << 8;
    id |=  (uint32_t)spi_xfer(0xFF);
    cs_high();
    w25q_power_down();             /* 读完立刻深掉电 */
    return id;
}

uint8_t w25q_read(uint32_t addr, uint8_t *buf, uint16_t len)
{
    uint16_t i;
    if(buf == 0 || len == 0) { return 1u; }
    if(addr + len > W25Q128_SIZE) { return 1u; }

    w25q_wakeup();
    cs_low();
    spi_xfer(CMD_READ);
    spi_xfer((uint8_t)(addr >> 16));
    spi_xfer((uint8_t)(addr >> 8));
    spi_xfer((uint8_t)(addr));
    for(i = 0; i < len; i++)
    {
        buf[i] = spi_xfer(0xFF);
    }
    cs_high();
    w25q_power_down();
    return 0u;
}

/*
 * Program one record. Assumes the target area is erased (0xFF).
 * Record length is 16 bytes and record base address is 16-byte aligned,
 * so it never crosses a 256-byte page boundary.
 */
uint8_t w25q_write_record(uint32_t addr, const uint8_t *rec, uint16_t len)
{
    uint16_t i;
    if(rec == 0 || len == 0) { return 1u; }
    if(addr + len > W25Q128_SIZE) { return 1u; }
    if((addr & (W25Q_PAGE_SIZE - 1u)) + len > W25Q_PAGE_SIZE) { return 1u; }

    w25q_wakeup();                 /* WREN 在深掉电期间会被忽略，必须先唤醒 */
    write_enable();

    cs_low();
    spi_xfer(CMD_PP);
    spi_xfer((uint8_t)(addr >> 16));
    spi_xfer((uint8_t)(addr >> 8));
    spi_xfer((uint8_t)(addr));
    for(i = 0; i < len; i++)
    {
        spi_xfer(rec[i]);
    }
    cs_high();

    {
        uint8_t r = wait_busy();
        w25q_power_down();
        return r;
    }
}

/* Erase one 4KB sector; addr is rounded down to a sector boundary. */
uint8_t w25q_erase_sector(uint32_t addr)
{
    addr &= ~(uint32_t)(W25Q_SECTOR_SIZE - 1u);
    if(addr >= W25Q128_SIZE) 
{ return 1u; 
}

    w25q_wakeup();
    write_enable();

    cs_low();
    spi_xfer(CMD_SE);
    spi_xfer((uint8_t)(addr >> 16));
    spi_xfer((uint8_t)(addr >> 8));
    spi_xfer((uint8_t)(addr));
    cs_high();

    {
        uint8_t r = wait_busy();
        w25q_power_down();
        return r;
    }
}

uint8_t w25q_is_empty(uint32_t addr, uint16_t len)
{
    uint8_t tmp[16];
    uint16_t i;
    uint16_t n;
    if(addr + len > W25Q128_SIZE) { return 0u; }

    while(len > 0)
    {
        n = (len > 16) ? 16 : len;
        if(w25q_read(addr, tmp, n) != 0) { return 0u; }
        for(i = 0; i < n; i++)
        {
            if(tmp[i] != 0xFF) { return 0u; }
        }
        addr += n;
        len  -= n;
    }
    return 1u;
}

void w25q_wakeup(void)
{
    cs_low();
    spi_xfer(CMD_WUP);
    cs_high();
    delay_us(300);   /* tRES1: 数据手册 <=20us，给足余量 */
}

void w25q_power_down(void)
{
    cs_low();
    spi_xfer(CMD_DPD);
    cs_high();
}
