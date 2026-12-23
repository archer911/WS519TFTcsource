/**
 ****************************************************************************************************
 * @file        cst836u.c
 * @brief       CST836U 电容触摸驱动 (软件模拟 I2C, PB0=SCL / PB1=SDA / PB8=INT)
 *
 * 板上 I2C 无外部上拉电阻: 释放电平靠 MCU 内部上拉。
 * 驱动方式与 SHT40 软件 I2C 一致:
 *   释放(高) -> 输入 + 内部上拉;  拉低(0) -> 推挽输出低电平。
 ****************************************************************************************************
 */
#include "cst836u.h"
#include "./SYSTEM/delay/delay.h"

/* ---- 引脚定义 ---- */
#define TP_SCL_PORT     GPIOB
#define TP_SCL_PIN      GPIO_PIN_0
#define TP_SDA_PORT     GPIOB
#define TP_SDA_PIN      GPIO_PIN_1
#define TP_INT_PORT     GPIOB
#define TP_INT_PIN      GPIO_PIN_8

/* ---- I2C 地址 (7 位 0x15) ---- */
#define CTS_I2C_W       0x2A
#define CTS_I2C_R       0x2B

/* ---- 寄存器 ---- */
#define REG_TP_NUM     0x02    /* 触摸点数 */
#define REG_TP_DATA    0x03    /* 触点数据, 每点 6 字节 */
#define REG_CHIP_TYPE  0xAA    /* 芯片类型 */

/* ---- 坐标方向标定 (上板点测后按需调整) ---- */
#define TP_SWAP_XY      1u      /* 1 = 交换 X/Y (传感器竖装, 面板横置) */
#define TP_MIRROR_X     0u      /* 1 = X 方向镜像 */
#define TP_MIRROR_Y     1u      /* 1 = Y 方向镜像 */
#define TP_MAX_X        320u
#define TP_MAX_Y        240u

tp_dbg_t g_tp_dbg = {0};

/* ===================== 引脚电平控制 (内部上拉, 无外部上拉) ===================== */

/* 释放: 输入 + 内部上拉, 由上拉电阻拉高 */
static void pin_release(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef g = {0};
    g.Pin   = pin;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &g);
}

/* 拉低: 推挽输出 0 */
static void pin_drive0(GPIO_TypeDef *port, uint16_t pin)
{
    GPIO_InitTypeDef g = {0};
    g.Pin   = pin;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(port, &g);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

static void scl_set(uint8_t level)
{
    if(level) { pin_release(TP_SCL_PORT, TP_SCL_PIN); }
    else      { pin_drive0(TP_SCL_PORT, TP_SCL_PIN);  }
}

static void sda_set(uint8_t level)
{
    if(level) { pin_release(TP_SDA_PORT, TP_SDA_PIN); }
    else      { pin_drive0(TP_SDA_PORT, TP_SDA_PIN);  }
}

static uint8_t sda_get(void)
{
    return HAL_GPIO_ReadPin(TP_SDA_PORT, TP_SDA_PIN);
}

static void i2c_dly(void)
{
    delay_us(5);
}

static void i2c_start(void)
{
    sda_set(1); scl_set(1); i2c_dly();
    sda_set(0); i2c_dly();
    scl_set(0); i2c_dly();
}

static void i2c_stop(void)
{
    sda_set(0); scl_set(1); i2c_dly();
    sda_set(1); i2c_dly();
}

/* 发送 1 字节, 返回从机 ACK (0=ACK, 1=NACK) */
static uint8_t i2c_write_byte(uint8_t dat)
{
    uint8_t i, ack;
    for(i = 0; i < 8; i++)
    {
        sda_set((dat & 0x80) ? 1 : 0);
        dat <<= 1;
        i2c_dly();
        scl_set(1); i2c_dly();
        scl_set(0); i2c_dly();
    }
    /* 第 9 拍读 ACK: 释放 SDA */
    sda_set(1); i2c_dly();
    scl_set(1); i2c_dly();
    ack = sda_get();
    scl_set(0); i2c_dly();
    return ack;
}

/* 读取 1 字节, ack=0 发 ACK, ack=1 发 NACK */
static uint8_t i2c_read_byte(uint8_t ack)
{
    uint8_t i, dat = 0;
    sda_set(1);                                  /* 释放 SDA 给从机驱动 */
    for(i = 0; i < 8; i++)
    {
        dat <<= 1;
        scl_set(1); i2c_dly();
        if(sda_get()) { dat |= 0x01; }
        scl_set(0); i2c_dly();
    }
    sda_set(ack ? 1 : 0);                        /* 主机应答 */
    i2c_dly();
    scl_set(1); i2c_dly();
    scl_set(0); i2c_dly();
    sda_set(1);
    return dat;
}

/* 连续读寄存器; 返回 1=成功, 0=总线无应答 */
static uint8_t i2c_read_regs(uint8_t reg, uint8_t *buf, uint8_t n)
{
    uint8_t i;
    i2c_start();
    if(i2c_write_byte(CTS_I2C_W) != 0) { i2c_stop(); return 0; }
    i2c_write_byte(reg);
    i2c_start();
    if(i2c_write_byte(CTS_I2C_R) != 0) { i2c_stop(); return 0; }
    for(i = 0; i < n; i++)
    {
        buf[i] = i2c_read_byte((i == (uint8_t)(n - 1)) ? 1 : 0);
    }
    i2c_stop();
    return 1;
}

/* 探活: 写地址看从机是否 ACK */
static uint8_t i2c_probe_ack(void)
{
    uint8_t ack;
    i2c_start();
    ack = i2c_write_byte(CTS_I2C_W);
    i2c_stop();
    return (ack == 0u) ? 1u : 0u;
}

/* ===================== 对外接口 ===================== */

void cst836u_init(void)
{
    GPIO_InitTypeDef g;
    uint8_t id = 0;

    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* SCL / SDA 先释放为输入上拉 */
    scl_set(1);
    sda_set(1);

    /* INT 输入上拉, 低有效 */
    g.Pin   = TP_INT_PIN;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &g);

    delay_ms(60);                               /* 等待 RC 复位 + 芯片上电稳定 */

    g_tp_dbg.ack = i2c_probe_ack();
    (void)i2c_read_regs(REG_CHIP_TYPE, &id, 1);
    g_tp_dbg.id  = id;
}

uint8_t cst836u_int_active(void)
{
    return (HAL_GPIO_ReadPin(TP_INT_PORT, TP_INT_PIN) == GPIO_PIN_RESET) ? 1u : 0u;
}

uint8_t cst836u_read_point(uint16_t *x, uint16_t *y)
{
    uint8_t buf[6];
    uint8_t num;
    uint16_t tx, ty;

    g_tp_dbg.int_pin = cst836u_int_active();

    if(i2c_read_regs(REG_TP_NUM, &num, 1) != 1)
    {
        g_tp_dbg.num = 0;
        return 0;
    }
    g_tp_dbg.num = num;

    if(num == 0u) { return 0; }

    if(i2c_read_regs(REG_TP_DATA, buf, 6) != 1) { return 0; }

    /* X = ((b0 & 0x0F) << 8) | b1 ; Y = ((b2 & 0x0F) << 8) | b3 */
    tx = (uint16_t)(((uint16_t)(buf[0] & 0x0F) << 8) | buf[1]);
    ty = (uint16_t)(((uint16_t)(buf[2] & 0x0F) << 8) | buf[3]);

#if TP_SWAP_XY
    { uint16_t t = tx; tx = ty; ty = t; }
#endif
#if TP_MIRROR_X
    tx = TP_MAX_X - 1u - tx;
#endif
#if TP_MIRROR_Y
    ty = TP_MAX_Y - 1u - ty;
#endif

    if(tx >= TP_MAX_X) { tx = TP_MAX_X - 1u; }
    if(ty >= TP_MAX_Y) { ty = TP_MAX_Y - 1u; }

    g_tp_dbg.x = tx;
    g_tp_dbg.y = ty;

    *x = tx;
    *y = ty;
    return 1;
}
