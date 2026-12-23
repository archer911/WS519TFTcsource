/**
 ****************************************************************************************************
 * @file        adc.c
 * @author      ����ԭ���Ŷ�(ALIENTEK)
 * @version     V1.0
 * @date        20223-08-01
 * @brief       ADC ��������
 * @license     Copyright (c) 2020-2032, �������������ӿƼ����޹�˾
 ****************************************************************************************************
 * @attention
 *
 * ʵ��ƽ̨:����ԭ�� M48Z-M3��Сϵͳ��STM32F103��
 * ������Ƶ:www.yuanzige.com
 * ������̳:www.openedv.com
 * ��˾��ַ:www.alientek.com
 * �����ַ:openedv.taobao.com
 *
 ****************************************************************************************************
 */

#include "./BSP/ADC/adc.h"
#include "./SYSTEM/delay/delay.h"


ADC_HandleTypeDef g_adc_handle;   /* ADC��� */

uint16_t g_batt_mv  = 0;   /* battery voltage, mV */
uint16_t g_vbus_mv  = 0;   /* VBUS voltage, mV */
uint8_t  g_usb_plug = 0;   /* 1 = USB VBUS present */
uint8_t  g_batt_low = 0;   /* 1 = battery low alarm */
uint8_t  g_batt_pct = 0;   /* battery level 0~100 % */
volatile uint16_t g_vref_raw = 0;      /* VREFINT channel raw, for debug */
volatile uint16_t g_vdda_mv  = 3300;   /* measured VDDA, mV; used by all conversions */
/* ==================== Power monitor (BVT / USBE) ==================== */
/*
 * Divider: BAT+ --1M-- BVT --1M-- GND ; VCD --1M-- USBE --1M-- GND  (ratio 1/2)
 * Vbat = 2 * Vadc ; Vbus = 2 * Vadc. Reference VDDA nominal 3.3V.
 * High-impedance source (~500k) relies on the 239.5-cycle sampling time already
 * set in adc_get_result(); add a 100nF cap at the divider node on hardware.
 */
#define ADC_VREF_MV         3300U   /* fallback VDDA, mV (LP2985/LP2981 3.3V rail) */
#define ADC_VREFINT_MV      1200U   /* internal reference voltage, 1.20V at 25C */
#define VREFINT_VALID_MIN   1250U   /* legal raw window (VDDA about 2.46~3.93V) */
#define VREFINT_VALID_MAX   2000U
#define VREFINT_SAMPLE_TIMES 8U
#define ADC_DIV_FACTOR      2U      /* 1M + 1M divider, factor = 2 */
#define USB_PLUG_MV         2000U  /* VBUS present threshold, mV (before divider)�������ѹԼ 1.1V���������� */
#define BATT_LOW_MV         3000U   /* battery low threshold, mV */
#define BATT_EMPTY_MV       3000U   /* 0%   level, mV */
#define BATT_FULL_MV        3900U   /* 100% level, mV */
#define POWER_SAMPLE_TIMES  3U      /* averages per channel */

/**
 * @brief       ADC��ʼ������
 *   @note      ������֧��ADC1/ADC2����ͨ��, ���ǲ�֧��ADC3
 *              ����ʹ��12λ����, ADC����ʱ��=12M, ת��ʱ��Ϊ: �������� + 12.5��ADC����
 *              ��������������: 239.5, ��ת��ʱ�� = 252 ��ADC���� = 21us
 * @param       ��
 * @retval      ��
 */
void adc_init(void)
{
    g_adc_handle.Instance = ADC_ADCX;                        /* ѡ���ĸ�ADC */
    g_adc_handle.Init.DataAlign = ADC_DATAALIGN_RIGHT;       /* ���ݶ��뷽ʽ���Ҷ��� */
    g_adc_handle.Init.ScanConvMode = ADC_SCAN_DISABLE;       /* ��ɨ��ģʽ�����õ�һ��ͨ�� */
    g_adc_handle.Init.ContinuousConvMode = DISABLE;          /* �ر�����ת��ģʽ */
    g_adc_handle.Init.NbrOfConversion = 1;                   /* ��ֵ��Χ��1~16����ʵ���õ�1������ͨ������ */
    g_adc_handle.Init.DiscontinuousConvMode = DISABLE;       /* ��ֹ����ͨ������ģʽ */
    g_adc_handle.Init.NbrOfDiscConversion = 0;               /* ���ü��ģʽ�Ĺ���ͨ����������ֹ����ͨ������ģʽ�󣬴˲������� */
    g_adc_handle.Init.ExternalTrigConv = ADC_SOFTWARE_START; /* ����ת����ʽ���������� */
    HAL_ADC_Init(&g_adc_handle);                             /* ��ʼ�� */

    HAL_ADCEx_Calibration_Start(&g_adc_handle);              /* У׼ADC */
}

/**
 * @brief       ADC�ײ��������������ã�ʱ��ʹ��
                �˺����ᱻHAL_ADC_Init()����
 * @param       hadc:ADC���
 * @retval      ��
 */
void HAL_ADC_MspInit(ADC_HandleTypeDef *hadc)
{
    GPIO_InitTypeDef gpio_init = {0};
    if(hadc->Instance == ADC_ADCX)
    {
        ADC_ADCX_CHY_CLK_ENABLE();                                /* ADC1 clock enable */
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio_init.Pin  = GPIO_PIN_6 | GPIO_PIN_7;                /* PA6=BVT, PA7=USBE��ADC �� USB ��λ�� */
        gpio_init.Mode = GPIO_MODE_ANALOG;
        HAL_GPIO_Init(GPIOA, &gpio_init);
    }
}

/**
 * @brief       ����ADCͨ������ʱ��
 * @param       adcx : adc���ָ��,ADC_HandleTypeDef
 * @param       ch   : ͨ����, ADC_CHANNEL_0~ADC_CHANNEL_17
 * @param       stime: ����ʱ��  0~7, ��Ӧ��ϵΪ:
 *   @arg       ADC_SAMPLETIME_1CYCLE_5, 1.5��ADCʱ������        ADC_SAMPLETIME_7CYCLES_5, 7.5��ADCʱ������
 *   @arg       ADC_SAMPLETIME_13CYCLES_5, 13.5��ADCʱ������     ADC_SAMPLETIME_28CYCLES_5, 28.5��ADCʱ������
 *   @arg       ADC_SAMPLETIME_41CYCLES_5, 41.5��ADCʱ������     ADC_SAMPLETIME_55CYCLES_5, 55.5��ADCʱ������
 *   @arg       ADC_SAMPLETIME_71CYCLES_5, 71.5��ADCʱ������     ADC_SAMPLETIME_239CYCLES_5, 239.5��ADCʱ������
 * @param       rank: ��ͨ���ɼ�ʱ��Ҫ���õĲɼ����,
                �����㶨��channle1��rank=1��channle2 ��rank=2��
                ��ô��Ӧ����DMA����ռ�ı�������AdcDMA[0] ��i��channle1��ת�������AdcDMA[1]����ͨ��2��ת������� 
                ��ͨ��DMA����Ϊ ADC_REGULAR_RANK_1
 *   @arg       ���1~16��ADC_REGULAR_RANK_1~ADC_REGULAR_RANK_16
 * @retval      ��
 */
void adc_channel_set(ADC_HandleTypeDef *adc_handle, uint32_t ch, uint32_t rank, uint32_t stime)
{
    ADC_ChannelConfTypeDef adc_ch_conf;
    
    adc_ch_conf.Channel = ch;                            /* ͨ�� */
    adc_ch_conf.Rank = rank;                             /* ���� */
    adc_ch_conf.SamplingTime = stime;                    /* ����ʱ�� */
    HAL_ADC_ConfigChannel(adc_handle, &adc_ch_conf);     /* ͨ������ */
}

/**
 * @brief       ���ADCת����Ľ��
 * @param       ch: ͨ��ֵ 0~17��ȡֵ��ΧΪ��ADC_CHANNEL_0~ADC_CHANNEL_17
 * @retval      ��
 */
uint32_t adc_get_result(uint32_t ch)
{
    adc_channel_set(&g_adc_handle , ch, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_239CYCLES_5);    /* ����ͨ�������кͲ���ʱ�� */

    HAL_ADC_Start(&g_adc_handle);                            /* ����ADC */
    HAL_ADC_PollForConversion(&g_adc_handle, 10);            /* ��ѯת�� */
    return (uint16_t)HAL_ADC_GetValue(&g_adc_handle);        /* �������һ��ADC1�������ת����� */
}

/**
 * @brief       ��ȡͨ��ch��ת��ֵ��ȡtimes��,Ȼ��ƽ��
 * @param       ch      : ͨ����, 0~17
 * @param       times   : ��ȡ����
 * @retval      ͨ��ch��times��ת�����ƽ��ֵ
 */
uint32_t adc_get_result_average(uint32_t ch, uint8_t times)
{
    uint32_t temp_val = 0;
    uint8_t t;

    for (t = 0; t < times; t++)     /* ��ȡtimes������ */
    {
        temp_val += adc_get_result(ch);
        delay_ms(5);
    }

    return temp_val / times;        /* ����ƽ��ֵ */
}

/**
 * @brief       ADC �ڲ��¶ȴ����� ��ʼ������
 *   @note      ����������ʹ��adc_init��ADC���д󲿷�����,�в���ĵط��ٵ�������
 *              ע��: STM32F103�ڲ��¶ȴ�����ֻ������ADC1��ͨ��16��, ����ADC�޷�����ת��.
 *
 * @param       ��
 * @retval      ��
 */
void adc_temperature_init(void)
{
    adc_init();                                            /* �ȳ�ʼ��ADC */
    SET_BIT(g_adc_handle.Instance->CR2, ADC_CR2_TSVREFE);  /* TSVREFE = 1, �����ڲ��¶ȴ�������Vrefint */
}

/**
 * @brief       ��ȡ�ڲ��¶ȴ������¶�ֵ
 * @param       ��
 * @retval      �¶�ֵ(������100��,��λ:��.)
 */
short adc_get_temperature(void)
{
    uint32_t adcx;
    short result;
    double temperature;

    adcx = adc_get_result_average(ADC_TEMPSENSOR_CHX, 1);  /* ��ȡ�ڲ��¶ȴ�����ͨ��,10��ȡƽ�� */
    temperature = (float)adcx * (3.3 / 4096);               /* ת��Ϊ��ѹֵ */
    temperature = (1.43 - temperature) / 0.0043 + 25;       /* �����¶� */
    result = temperature *= 10;                            /* ����10��. */
    return result;
}


/* ������� / �� STOP ǰ�ر� ADC��ADC ʹ��ʱ����Ҫ 1~2 mA����������һֱ���š�
   �´���֮ǰ adc_temperature_init() �����³�ʼ����У׼�� */
void adc_power_off(void)
{
    if(g_adc_handle.Instance != 0)           /* ��û��ʼ�����ͱ𶯣���������ÿվ�� */
    {
        HAL_ADC_Stop(&g_adc_handle);
        HAL_ADC_DeInit(&g_adc_handle);
    }
    __HAL_RCC_ADC1_CLK_DISABLE();
}



static uint16_t adc_raw_to_mv(uint32_t raw)
{
    return (uint16_t)((uint32_t)raw * g_vdda_mv / 4096U);
}

/**
 * @brief  Sample the internal VREFINT (1.20V) to derive the real VDDA.
 * @note   VREFINT is ADC1 channel 17 and needs TSVREFE set. 8 conversions
 *         without delay (about 21us each); result is smoothed 3:1 so a
 *         single disturbance cannot move the reference. Battery and VBUS
 *         conversion later use this value, which removes the roughly 10%
 *         error of assuming VDDA = 3.0V.
 */
static uint16_t adc_measure_vdda(void)
{
    uint32_t sum = 0;
    uint32_t raw, v;
    uint8_t  i;

    SET_BIT(g_adc_handle.Instance->CR2, ADC_CR2_TSVREFE);
    adc_channel_set(&g_adc_handle, ADC_CHANNEL_17, ADC_REGULAR_RANK_1, ADC_SAMPLETIME_239CYCLES_5);

    for(i = 0; i < VREFINT_SAMPLE_TIMES; i++)
    {
        HAL_ADC_Start(&g_adc_handle);
        HAL_ADC_PollForConversion(&g_adc_handle, 10);
        sum += (uint16_t)HAL_ADC_GetValue(&g_adc_handle);
    }
    raw = sum / VREFINT_SAMPLE_TIMES;
    g_vref_raw = (uint16_t)raw;

    if((raw >= VREFINT_VALID_MIN) && (raw <= VREFINT_VALID_MAX))
    {
        v = (uint32_t)ADC_VREFINT_MV * 4096U / raw;
        g_vdda_mv = (uint16_t)(((uint32_t)g_vdda_mv * 3U + v) / 4U);
    }
    return g_vdda_mv;
}

/* VDDA measured by VREFINT in mV, for upper computer or debug display */
uint16_t adc_get_vdda(void)
{
    return g_vdda_mv;
}

/**
 * @brief  Sample BVT(PA6) and USBE(PA7), update global voltage/flags.
 * @note   Call once per second from the main loop; ADC1 already initialized.
 */
/* ADC �õ��ſ�����ʼ�� + У׼�����ٿ��ڲ��¶ȴ����� TSVREFE�� */
void adc_batt_init(void)
{
    adc_init();                              /* init + self calibration */
    adc_measure_vdda();                      /* seed VDDA from VREFINT */
}

void adc_power_sample(void)
{
    uint32_t raw_bvt, raw_usbe;
    uint16_t v_adc;

    adc_measure_vdda();                      /* refresh real VDDA first */

    raw_bvt  = adc_get_result_average(ADC_BVT_CHX,  POWER_SAMPLE_TIMES);
    raw_usbe = adc_get_result_average(ADC_USBE_CHX, POWER_SAMPLE_TIMES);

    v_adc = adc_raw_to_mv(raw_bvt);
    g_batt_mv = (uint16_t)v_adc * ADC_DIV_FACTOR;

    v_adc = adc_raw_to_mv(raw_usbe);
    g_vbus_mv = (uint16_t)v_adc * ADC_DIV_FACTOR;

    g_usb_plug = (g_vbus_mv > USB_PLUG_MV) ? 1U : 0U;
    g_batt_low  = (g_batt_mv < BATT_LOW_MV) ? 1U : 0U;

    /* battery level: 3.0V = 0%, 3.9V = 100%, linear 0~100% */
    if(g_batt_mv <= BATT_EMPTY_MV)
    {
        g_batt_pct = 0;
    }
    else if(g_batt_mv >= BATT_FULL_MV)
    {
        g_batt_pct = 100;
    }
    else
    {
        g_batt_pct = (uint8_t)(((uint32_t)(g_batt_mv - BATT_EMPTY_MV) * 100U) / (BATT_FULL_MV - BATT_EMPTY_MV));
    }
}
