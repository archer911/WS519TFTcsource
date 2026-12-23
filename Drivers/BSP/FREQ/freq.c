/**
 ****************************************************************************************************
 * @file        freq.c
 * @brief       PA0 = TIM2_ETR, 外部脉冲测频
 ****************************************************************************************************
 */
#include "freq.h"
#include "stm32f1xx_hal.h"

#define FREQ_ETR_PORT        GPIOA
#define FREQ_ETR_PIN         GPIO_PIN_0

static volatile uint32_t s_ovf;      /* TIM2 溢出次数(高16位) */
volatile uint32_t g_freq_hz = 0;     /* 最近1秒频率, Hz */

/**
 * @brief  初始化 PA0 为 TIM2_ETR 输入, TIM2 作外部脉冲计数器
 */
void freq_etr_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();

    /* PA0 浮空输入 */
    gpio.Pin  = FREQ_ETR_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(FREQ_ETR_PORT, &gpio);

    /* TIM2 基础: 不分频, 16位计数到顶自动溢出 */
    TIM2->PSC  = 0;
    TIM2->ARR  = 0xFFFF;
    TIM2->CNT  = 0;

    /* 外部时钟模式2: ECE=1, 计数器时钟 = ETRF(PA0)
       ETP=0 不反相, ETF=0000 无数字滤波, ETPS=00 不分频 */
    TIM2->SMCR = TIM_SMCR_ECE;

    /* 开更新中断, 用来累加溢出次数 */
    TIM2->DIER |= TIM_IT_UPDATE;

    HAL_NVIC_SetPriority(TIM2_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);

    s_ovf = 0;
    TIM2->SR = 0;

    /* 启动计数 */
    TIM2->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief  每秒由 gtim 的 1 秒节拍调用一次, 锁存结果并清零
 * @note   关中断做原子读, 避免溢出中断与读 CNT 竞争
 */
void freq_1s_tick(void)
{
    uint32_t primask = __get_PRIMASK();
    uint16_t cnt;
    uint32_t ovf;

    __disable_irq();
    cnt = (uint16_t)TIM2->CNT;
    ovf = s_ovf;
    s_ovf = 0;
    TIM2->CNT = 0;
    TIM2->SR  = 0;
    if(!primask) __enable_irq();

    g_freq_hz = (ovf << 16) + cnt;
}

/**
 * @brief  TIM2 更新中断: 计数器溢出, 高位+1
 */
void TIM2_IRQHandler(void)
{
    if(TIM2->SR & TIM_SR_UIF)
    {
        s_ovf++;
        TIM2->SR = (uint16_t)~TIM_SR_UIF;
    }
}
