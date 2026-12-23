/**
 ****************************************************************************************************
 * @file        pwm.h
 * @version     V1.0
 * @date        2026-11-07
 * @brief       PWM 输出驱动（STM32F103C8T6 版）
 *              由 STC8H1K17(C51) 的 PWMA_CCR1 / PWMA_CCR3 移植
 *              原理图对应：PWM_T = PA6 = TIM3_CH1 ，PWM_H = PA7 = TIM3_CH2
 ****************************************************************************************************
 */

#ifndef _PWM_H
#define _PWM_H

#include "./SYSTEM/sys/sys.h"



/* ==================== 引脚定义 ==================== */
#define PWM_GPIO_PORT           GPIOA
#define PWM_GPIO_PIN            (GPIO_PIN_6 | GPIO_PIN_7)   /* PA6 PWM_T / PA7 PWM_H */
#define PWM_GPIO_CLK_ENABLE()   do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)
#define PWM_TIM_CLK_ENABLE()    do{ __HAL_RCC_TIM3_CLK_ENABLE();  }while(0)

/* ==================== 时基参数 ==================== */
/* TIM3 挂在 APB1，但定时器时钟为 72MHz：
 *   计数时钟 = 72MHz / (PWM_PSC + 1) = 72MHz / 8 = 9MHz
 *   PWM 频率 = 9MHz / (PWM_ARR + 1)  = 9MHz / 10000 = 900Hz
 * 占空比分辨率 = PWM_ARR + 1 = 10000 级（0 ~ 9999）
 *
 * 分辨率与频率的取舍：ARR 加大，分辨率升高、频率降低，两者乘积恒为计数时钟。
 * 若想让频率回到 1kHz 左右，PWM_PSC 取 6（72/7≈10.29MHz，ARR=9999 → ≈1.03kHz，
 * 但计数时钟不是整数分频，实际频率按 72MHz/(PSC+1)/(ARR+1) 自己推算）。 */
#define PWM_PSC                 7
#define PWM_ARR                 9999

/* ==================== 原 C51 标志位 ==================== */
/* MyPara_Bit[3] 里的 R10 标志（“输出范围按 ×10 写入”）。
 * 原程序是 C51 头文件里的宏，位号请与原工程核对，若不符只改这一处。 */
   #define	R10 0x1

/* ==================== 接口函数 ==================== */
void pwm_init(void);                    /* PA6/PA7 + TIM3 CH1/CH2 初始化，初始占空比 0 */
void PWM_T_Set(uint16_t ccr);           /* 温度路（PA6 / CCR1），自动限幅到 PWM_ARR */
void PWM_H_Set(uint16_t ccr);           /* 湿度路（PA7 / CCR2），自动限幅到 PWM_ARR */
void PWM_Output_Update(void);           /* 把温度/湿度换算成两路 CCR（原 main 里那段） */

#endif
