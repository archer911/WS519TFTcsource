/**
 ****************************************************************************************************
 * @file        bt_power.c
 * @brief       蓝牙模块电源使能 (BLV = PA8, 高电平通电)
 ****************************************************************************************************
 */
#include "bt_power.h"

static uint8_t s_bt_on = 0;

void bt_power_init(void)
{
    GPIO_InitTypeDef g;

    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin   = BT_PWR_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(BT_PWR_PORT, &g);

    HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_RESET);   /* 默认断电 */
    s_bt_on = 0;
}

void bt_power_on(void)
{
    HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_SET);
    s_bt_on = 1;
}

void bt_power_off(void)
{
    HAL_GPIO_WritePin(BT_PWR_PORT, BT_PWR_PIN, GPIO_PIN_RESET);
    s_bt_on = 0;
}

uint8_t bt_power_is_on(void)
{
    return s_bt_on;
}
