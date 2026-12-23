/**
 ****************************************************************************************************
 * @file        bt_power.h
 * @brief       蓝牙模块电源使能 (BLV = PA8, 高电平通电)
 ****************************************************************************************************
 */
#ifndef __BT_POWER_H
#define __BT_POWER_H

#include "stm32f1xx_hal.h"

/* BLV 蓝牙模块电源使能脚: PA8, 高电平 -> 模块通电, 低电平 -> 断电 */
#define BT_PWR_PORT     GPIOA
#define BT_PWR_PIN      GPIO_PIN_8

void     bt_power_init(void);    /* 初始化, 默认断电 */
void     bt_power_on(void);      /* PA8 置高, 给蓝牙模块通电 */
void     bt_power_off(void);     /* PA8 置低, 断开蓝牙模块电源 */
uint8_t  bt_power_is_on(void);

#endif
