/**
 ****************************************************************************************************
 * @file        cst836u.h
 * @brief       CST836U 电容触摸驱动 (软件模拟 I2C)
 *
 * 接线:
 *   TP_SCL = PB0   软件 I2C 时钟 (内部上拉, 无外部上拉电阻)
 *   TP_SDA = PB1   软件 I2C 数据 (内部上拉, 无外部上拉电阻)
 *   TP_INT = PB8   触摸中断输出, 低电平有效 (输入上拉)
 *   TP_RST = 仅硬件 RC 复位电路, 不接 MCU IO
 *
 * I2C: 7 位地址 0x15 (写 0x2A / 读 0x2B)
 ****************************************************************************************************
 */
#ifndef __CST836U_H
#define __CST836U_H

#include "stm32f1xx_hal.h"

/* 调试/诊断状态, 供界面上板时直接显示定位 */
typedef struct
{
    uint8_t  ack;       /* 1 = I2C 地址写从机有 ACK; 0 = 总线无应答 */
    uint8_t  id;        /* 0xAA 寄存器芯片类型 */
    uint8_t  num;       /* 最近一次读到的触点数 */
    uint16_t x;         /* 最近一次触点 X (已做方向映射) */
    uint16_t y;         /* 最近一次触点 Y */
    uint8_t  int_pin;    /* INT 脚当前电平: 1=低(有效) 0=高 */
} tp_dbg_t;

extern tp_dbg_t g_tp_dbg;

void     cst836u_init(void);
uint8_t  cst836u_int_active(void);

/* 读取第一个触点坐标; 返回 1 = 读到有效触点, 0 = 无触点 */
uint8_t  cst836u_read_point(uint16_t *x, uint16_t *y);

#endif
