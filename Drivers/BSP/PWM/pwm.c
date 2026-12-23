/**
 ****************************************************************************************************
 * @file        pwm.c
 * @version     V1.0
 * @date        2026-11-07
 * @brief       PWM 输出驱动（STM32F103C8T6 版）
 *              由 STC8H1K17(C51) 移植，对照：
 *              1) P_SW2 = 0x80; PWMA_CCR1 = x; P_SW2 = 0;  ->  TIM3->CCR1 = x
 *              2) P_SW2 = 0x80; PWMA_CCR3 = x; P_SW2 = 0;  ->  TIM3->CCR2 = x
 *                 （STC8H 的 PWMA_CCR3 对应本板 PA7 这一路，即 TIM3_CH2）
 *              3) 引脚：PWM_T = PA6 = TIM3_CH1，PWM_H = PA7 = TIM3_CH2
 ****************************************************************************************************
 */

#include "./BSP/PWM/pwm.h"
#include "./BSP/modbus/modbus.h"        /* MyEMBcfg */


#define PWM_T_ADC               cntarray[1]
#define PWM_H_ADC               cntarray[0]

uint8_t pwmrefbit ;

TIM_HandleTypeDef g_pwm_tim_handle;     /* TIM3 句柄 */

/* ================================================================================== */
/*                                      初始化                                        */
/* ================================================================================== */

/**
 * @brief   PWM 初始化：PA6/PA7 复用推挽输出，TIM3 CH1/CH2 PWM1 模式，初始占空比 0
 */
void pwm_init(void)
{
    GPIO_InitTypeDef        gpio_init = {0};
    TIM_OC_InitTypeDef      oc_init   = {0};

    PWM_GPIO_CLK_ENABLE();
    PWM_TIM_CLK_ENABLE();

    gpio_init.Pin   = PWM_GPIO_PIN;
    gpio_init.Mode  = GPIO_MODE_AF_PP;              /* 复用推挽 */
    gpio_init.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(PWM_GPIO_PORT, &gpio_init);

    g_pwm_tim_handle.Instance               = TIM3;
    g_pwm_tim_handle.Init.Prescaler         = PWM_PSC;
    g_pwm_tim_handle.Init.CounterMode       = TIM_COUNTERMODE_UP;
    g_pwm_tim_handle.Init.Period            = PWM_ARR;
    g_pwm_tim_handle.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    g_pwm_tim_handle.Init.RepetitionCounter = 0;
    g_pwm_tim_handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&g_pwm_tim_handle);

    oc_init.OCMode     = TIM_OCMODE_PWM1;
    oc_init.Pulse      = 0;                         /* 初始占空比 0 */
    oc_init.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc_init.OCNPolarity = TIM_OCNPOLARITY_HIGH;
    oc_init.OCFastMode = TIM_OCFAST_DISABLE;
    oc_init.OCIdleState = TIM_OCIDLESTATE_RESET;
    oc_init.OCNIdleState = TIM_OCNIDLESTATE_RESET;

    HAL_TIM_PWM_ConfigChannel(&g_pwm_tim_handle, &oc_init, TIM_CHANNEL_1);
    HAL_TIM_PWM_ConfigChannel(&g_pwm_tim_handle, &oc_init, TIM_CHANNEL_2);

    HAL_TIM_PWM_Start(&g_pwm_tim_handle, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&g_pwm_tim_handle, TIM_CHANNEL_2);
}

/* ================================================================================== */
/*                                    占空比输出                                      */
/* ================================================================================== */

/**
 * @brief   温度路 PWM（原 PWMA_CCR1）
 * @param   ccr：比较值，> PWM_ARR 时按满占空处理
 */
void PWM_T_Set(uint16_t ccr)
{
    if(ccr > PWM_ARR)
    {
        ccr = PWM_ARR;
    }
    TIM3->CCR1 = ccr;
}

/**
 * @brief   湿度路 PWM（原 PWMA_CCR3）
 * @param   ccr：比较值，> PWM_ARR 时按满占空处理
 */
void PWM_H_Set(uint16_t ccr)
{
    if(ccr > PWM_ARR)
    {
        ccr = PWM_ARR;
    }
    TIM3->CCR2 = ccr;
}

/**
 * @brief   float -> CCR，同时限幅（负值取 0，超额取 PWM_ARR）
 * @note    C51 里是 (unsigned int)aa 直接强转，负数会变成巨大值；
 *         这里先限幅再转，避免 PWM 输出瞬间冲到满占空。
 */
static uint16_t pwm_ccr_clip(float v)
{
    if(v <= 0.0f)
    {
        return 0;
    }
    if(v >= (float)PWM_ARR)
    {
        return PWM_ARR;
    }
    return (uint16_t)v;
}

/**
 * @brief   按标定量把温度 / 湿度换算成两路 CCR（原 C51 main 里那段直接搬过来）
 * @note    与原程序完全对应，仅把 cntarray 的下标按本工程 main.c 的赋值调整过，
 *          并把 PWM 写寄存器换成 PWM_T_Set / PWM_H_Set（带限幅）。
 */
void PWM_Output_Update(void)
{
    float tt;
    float tt1;
    float aa;

	if   (pwmrefbit==0)  return;
	  pwmrefbit=0 ;
    /* ---------------- 温度路 ---------------- */
    if(MyEMBcfg.MyPara_Bit[3] & R10)
    {
        tt1 = (float)(PWM_T_ADC - (int)MyEMBcfg.T_Range[1] * 10) * (float)(MyEMBcfg.O_Range[0] - MyEMBcfg.O_Range[1])
              / (float)(MyEMBcfg.T_Range[0] - MyEMBcfg.T_Range[1]) / 10.0f
              + MyEMBcfg.O_Range[1];                                /* 0-100 -> 1-3 */
    }
    else
    {
        tt1 = (float)(PWM_T_ADC - (int)MyEMBcfg.T_Range[1] * 10) * (float)(MyEMBcfg.O_Range[0] - MyEMBcfg.O_Range[1]) / 10.0f
              / (float)(MyEMBcfg.T_Range[0] - MyEMBcfg.T_Range[1]) / 10.0f
              + (float)MyEMBcfg.O_Range[1] / 10.0f;                 /* 输出范围乘 10 写入 */
    }

    if(MyEMBcfg.TI_K == 0.0f)
    {
        aa = MyEMBcfg.TI_A;
    }
    else
    {
        aa = tt1 * MyEMBcfg.TI_K + MyEMBcfg.TI_A;
    }

    PWM_T_Set(pwm_ccr_clip(aa));                                    /* 原 PWMA_CCR1 = (unsigned int)aa */

    /* ---------------- 湿度路 ---------------- */
    if(MyEMBcfg.MyPara_Bit[3] & R10)
    {
        tt = (float)(PWM_H_ADC - 0) * (float)(MyEMBcfg.O_Range[0] - MyEMBcfg.O_Range[1])
             / 1000.0f + MyEMBcfg.O_Range[1];                       /* 0-100 -> 1-3 */
    }
    else
    {
        tt = (float)(PWM_H_ADC - 0) * (float)(MyEMBcfg.O_Range[0] - MyEMBcfg.O_Range[1]) / 10.0f
             / 1000.0f + (float)MyEMBcfg.O_Range[1] / 10.0f;        /* 0-100 -> 1-3 */
    }

    if(MyEMBcfg.RHI_K == 0.0f)
    {
        aa = MyEMBcfg.RHI_A;
    }
    else
    {
        aa = tt * MyEMBcfg.RHI_K + MyEMBcfg.RHI_A;
    }

    PWM_H_Set(pwm_ccr_clip(aa));                                    /* 原 PWMA_CCR3 = (unsigned int)aa */
}
