/**
 ****************************************************************************************************
 * @file        freq.h
 * @brief       PA0(TIM2_ETR) 外部输入频率测量
 ****************************************************************************************************
 */
#ifndef __FREQ_H
#define __FREQ_H

#include <stdint.h>

extern volatile uint32_t g_freq_hz;   /* 最近1秒测得的频率, 单位 Hz */

void freq_etr_init(void);             /* 初始化: PA0 + TIM2_ETR */
void freq_1s_tick(void);             /* 每秒调用一次: 锁存结果并清零计数 */

#endif
