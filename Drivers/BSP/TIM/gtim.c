/**
 ****************************************************************************************************
 * @file        gtim.c
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        2023-08-01
 * @brief       通用定时器 驱动代码
 * @license     Copyright (c) 2020-2032, 广州市星翼电子科技有限公司
 ****************************************************************************************************
 * @attention
 *
 * 实验平台:正点原子 M48Z-M3最小系统板STM32F103版
 * 在线视频:www.yuanzige.com
 * 技术论坛:www.openedv.com
 * 公司网址:www.alientek.com
 * 购买地址:openedv.taobao.com
 *
 ****************************************************************************************************
 */

#include "./BSP/TIM/gtim.h"
#include "./BSP/LED/led.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/FREQ/freq.h"
#include "./BSP/KEY/key.h"

/* low-power scheduler counters (1 ms base, defined in main.c) */
extern uint32_t g_lp_quiet_ms;
extern uint16_t g_lp_hold_ms;


TIM_HandleTypeDef g_timx_handle;  /* 定时器x句柄 */

/**
 * @brief       通用定时器TIMX定时中断初始化函数
 * @note
 *              通用定时器的时钟来自APB1,当PPRE1 ≥ 2分频的时候
 *              通用定时器的时钟为APB1时钟的2倍, 而APB1为36M, 所以定时器时钟 = 72Mhz
 *              定时器溢出时间计算方法: Tout = ((arr + 1) * (psc + 1)) / Ft us.
 *              Ft=定时器工作频率,单位:Mhz
 *
 * @param       arr: 自动重装值。
 * @param       psc: 时钟预分频数
 * @retval      无
 */
void gtim_timx_init(uint16_t arr, uint16_t psc)
{
    GTIM_TIMX_INT_CLK_ENABLE();                                 /* 使能TIMx时钟 */

    g_timx_handle.Instance = GTIM_TIMX_INT;                     /* 通用定时器x */
    g_timx_handle.Init.Prescaler = psc;                         /* 预分频系数 */
    g_timx_handle.Init.CounterMode = TIM_COUNTERMODE_UP;        /* 递增计数模式 */
    g_timx_handle.Init.Period = arr;                            /* 自动装载值 */
    HAL_TIM_Base_Init(&g_timx_handle);

    HAL_NVIC_SetPriority(GTIM_TIMX_INT_IRQn, 1, 3);             /* 设置中断优先级，抢占优先级1，子优先级3 */
    HAL_NVIC_EnableIRQ(GTIM_TIMX_INT_IRQn);                     /* 开启ITMx中断 */

    HAL_TIM_Base_Start_IT(&g_timx_handle);                      /* 使能定时器x和定时器x更新中断 */
}

/**
 * @brief       定时器中断服务函数
 * @param       无
 * @retval      无
 */
void GTIM_TIMX_INT_IRQHandler(void)
{
    /* 以下代码没有使用定时器HAL库共用处理函数来处理，而是直接通过判断中断标志位的方式 */
    if(__HAL_TIM_GET_FLAG(&g_timx_handle, TIM_FLAG_UPDATE) != RESET)
    {
 
			
			  if(tstsecondcnt <= 1000)    
  {		 
    tstsecondcnt++;		
    if((tstsecondcnt%50)==0) 
   	LED0_TOGGLE(); 
 	 
  }
 
 
	  // MyADD=1;

    if(Parachgbit)
		{	Parachgdelay++;
		if(Parachgdelay>CFGCNT)
		  Parachgbit=0;
		}
		
			   	if (Powerupcnt<POWERCNT)
	{  Powerupcnt++;
     if(Powerupcnt>=POWERCNT)
		  powerbit=1;
	   
    }
	
		/* 低功耗调度：串口静默计时 / 按键唤醒保持计时（1ms 基准） */
		if(g_lp_quiet_ms < 200000u) g_lp_quiet_ms++;
		if(g_lp_hold_ms) g_lp_hold_ms--;

			keydelaycnt++;
		if(keydelaycnt>=5)
		{	keydelaycnt=0;
		key_scan();
		}
      
  	  timercnt++;
		if(timercnt==200)
		Tconvflag=1;
		else if (timercnt==400)
			Treadflag=1;

		      
if (timercnt==Blinkon)//show 0.5s 100
{Blinkonbit=1;
Keychgbit=1;//show for no key down
}
if (timercnt==BlinkInt)//turn off 1s  200
{BlinkIntbit=1;
//Keychgbit=1;//show for no key down
}
	
  if(timercnt >= 1000){		// timer 1S
		timercnt=0;
         	LED0_TOGGLE(); 
		 ADC_TEMP_BIT=1;
		 /* freq_1s_tick(); released: PA0 -> Flash CS */
		Dispshowbit = 1;
		BlinkIntbit=1;
		 
		
		 	if	(setKeySatus==0)
		  timesegupdate();
			
			
	}
		
			
 
        __HAL_TIM_CLEAR_IT(&g_timx_handle, TIM_IT_UPDATE);      /* 清除定时器溢出中断标志位 */
    }
}
