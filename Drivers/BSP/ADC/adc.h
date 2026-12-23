/**
 ****************************************************************************************************
 * @file        adc.h
 * @author      正点原子团队(ALIENTEK)
 * @version     V1.0
 * @date        20223-08-01
 * @brief       ADC 驱动代码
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

#ifndef __ADC_H
#define __ADC_H

#include "./SYSTEM/sys/sys.h"


/* ADC3温度传感器通道 定义 */
#define ADC_ADCX                            ADC1 
#define ADC_TEMPSENSOR_CHX                  ADC_CHANNEL_16
#define ADC_ADCX_CHY_CLK_ENABLE()           do{ __HAL_RCC_ADC1_CLK_ENABLE(); }while(0)          /* ADC1 时钟使能 */
/* Power monitor channels: BVT=PA6/IN6 battery divider, USBE=PA7/IN7 VBUS divider */
#define ADC_BVT_CHX                         ADC_CHANNEL_6
#define ADC_USBE_CHX                       ADC_CHANNEL_7

/* 函数声明 */
void adc_temperature_init(void);    /* 初始化ADC内部温度传感器 */
int16_t adc_get_temperature(void);  /* 获取内部温度传感器温度值 */

/* Power monitor globals (updated by adc_power_sample) */
extern uint16_t g_batt_mv;     /* battery voltage, mV */
extern uint16_t g_vbus_mv;    /* VBUS voltage, mV */
extern uint8_t  g_usb_plug;   /* 1 = USB VBUS present */
extern uint8_t  g_batt_low;    /* 1 = battery low alarm */
extern uint8_t  g_batt_pct;    /* battery level 0~100 % */
extern volatile uint16_t g_vref_raw;  /* VREFINT raw, debug only */
extern volatile uint16_t g_vdda_mv;   /* measured VDDA in mV */
uint16_t adc_get_vdda(void);  /* measured VDDA in mV */
void adc_power_sample(void);  /* sample BVT/USBE once, update globals */
void adc_power_off(void);     /* 关闭 ADC（进 STOP 前调用，省 1~2 mA） */
void adc_batt_init(void);     /* ADC 用到才开：初始化 + 校准（不开 TSVREFE） */

#endif 















