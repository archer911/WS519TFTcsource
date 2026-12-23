/* 
V1.2�汾  by  changwei 20261125  SHT�ɼ�  ����  LCD��ʾ  USB ͨѶ 0.2mA����
*/


#include "./SYSTEM/sys/sys.h"
#include "./BSP/TIM/gtim.h"
#include "./SYSTEM/usart/usart.h"
#include "./SYSTEM/delay/delay.h"
#include "./BSP/LED/led.h"
#define MODBUS_DEF_GLOBALS                       /* ���ļ������� modbus.h �е�ȫ�ֱ��� */
#include "./BSP/modbus/modbus.h" 
#include "./BSP/ADC/adc.h"
#include "./BSP/STMFLASH/stmflash.h"
#include "./BSP/IWDG/iwdg.h"
#include "./BSP/IIC/IIC40.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/TFT/tft_ui.h"
#include "./BSP/RTC/RTC.h"
/* #include "./BSP/PWM/pwm.h"  PWM released: PA6=BVT ADC, PA7=USBE ADC */
#include "./BSP/FREQ/freq.h"
#include "./BSP/FLASH/flash_w25q.h"                     /* PA0 = TIM2_ETR �ⲿ�����Ƶ */
#include "usbd_conf.h"                  /* USB CDC ���⴮�ڵײ����� */
#include "usbd_desc.h"                   /* USB ������ */
#include "usbd_cdc_interface.h"
#include "./BSP/KEY/key.h"          /* USB CDC �շ��ӿ� */
#include "./BSP/TOUCH/cst836u.h"     /* CST836U 电容触摸 (PB0=SCL/PB1=SDA/PB8=INT) */
#include "./BSP/BTPWR/bt_power.h"    /* 蓝牙模块电源使能 PA8=BLV */


/*SIZE��ʾ���ֳ�(2�ֽ�), ��С������2��������, ������ǵĻ�, ǿ�ƶ��뵽2�������� */
#define SIZE TEXT_LENTH / 2 + ((TEXT_LENTH % 2) ? 1 : 0)
#define FLASH_SAVE_ADDR 0X0800FC00  /* 64K flash last 1K page; MUST stay above image end (ROM 0x8004 > old 0x08008000 -> page erase wiped init data) */ /* ����FLASH �����ַ(����Ϊż��������ֵҪ���ڱ�������ռ��FLASH�Ĵ�С + 0X08000000) */
  uint8_t keydelaycnt;

   uint16_t tstsecondcnt;
    uint16_t timercnt;
 uint8_t ADC_TEMP_BIT;
uint8_t  RECORD_BIT;
uint32_t g_rec_next  = 0;
uint32_t g_rec_count = 0;
uint8_t  g_rec_full  = 0;
uint8_t  g_fw_ver[4] = {1, 0, 0, 3};   /* v1.0.0.3, 与读地址 126 回包四个字节一致 */
uint8_t CFG_RST_BIT;
  int16_t Temperature_internal_value;

USBD_HandleTypeDef USBD_Device;           /* USB �豸��� */
uint8_t Mystate_Bit;                /* ԭ C51 ״̬λ�ֽڣ�Para_set ���� 0�� */
float   ptdelta_v;                 /* �궨���¶�ֵ��ԭ C51 ȫ���������ɱ궨���̸�ֵ�� */
float   logtst;                    /* �궨��ʪ�ȵ� ln ֵ��ԭ C51 ȫ���������ɱ궨���̸�ֵ�� */

 
 #define	 DT_Model 0x08

void sht_calc(void);
void Varinit(void);
void CfgSavecheck(void);
void recorder_restart_interval(void);
/* ===================== �͹��ĵ��ȣ�STOP ģʽ�� ===================== */
/*
 * ֻ�ڲ��� USB����ع��磩ʱ���� STOP��
 *   - F1 ֻ��һ�� RTC ���ӣ��͹����ڼ���ʱ��������"˯�߷�Ƭ"��ʱ����Ĭ�� 10s һƬ����
 *   - ÿƬ����ι�����ָ� 72MHz �봮��/TIM/ADC���ٰ�˯������������¼��ʱ��
 *   - ��Ƭʱ������С�� IWDG ��ʱ������ 1s ��ΪԼ 26s����
 *   - ����¼�㡢�������ѡ����������ݡ��������� Flash ʱ��һ������ȫ��ģʽ��
 */
#define LP_SLEEP_CHUNK_SEC      15u          /* ���� STOP ˯��ʱ��(s)��IWDG ��� 17.5s���� 2.5s ���� */
#define LP_UART_IDLE_MS         1500u        /* ���ھ�Ĭ��ú������˯�ߣ�����δʹ��ʱ�� */
#define LP_UART_ACTIVE_MS      120000u       /* ����ʹ��ʱ������շ���Ĭ 2 ���Ӳ�����˯�ߣ�����͸�����ڣ� */
/* ��أ��͹��ģ�ģʽ�� SHT40 ��ʪ�Ȳɼ��� LCD ˢ�µ����ڣ���λ�� */
#define LP_SHT_REFRESH_SEC     30u
#define LP_KEY_HOLD_MS          3000u        /* �������Ѻ󱣳����ŵ�ʱ�� */

uint32_t g_lp_quiet_ms = 0;                  /* 1ms �ۼӣ������һ�δ�����/���ֽڵ�ʱ�䣨������ 120s�� */
uint16_t g_lp_hold_ms  = 0;                  /* 1ms �ݼ����������Ѻ�Ľ�˯���� */
static uint32_t rec_sec_cnt = 0;             /* ����һ����¼����������˯��ʱ���� */
static uint8_t  s_pwr_ready  = 0;            /* �ϵ�������һ�ε�ѹ���� */
static uint8_t  s_lp_sleeping = 0;           /* ��ǰ���ڵ͹��ĵ����� */
static uint32_t s_usb_soft_ms = 0;           /* ���ع� USB ��ʱ�̣�3s δö�����ٹ�һ�Σ� */
static uint8_t  s_usb_was_plug = 0;          /* ��һ�� VBUS ��ƽ��ʶ������� */
static uint8_t  s_usb_retry    = 0;          /* ���عҴ��� */
static uint8_t  s_usb_unplugged = 0;         /* ���гɰγ�������˯�ߣ�����һ�� VBUS ������ */
static uint16_t s_vbus_ref     = 0;          /* USB ��λʱ�� VBUS ��ѹ������׼ */
/* ---- �͹��ĵ����õ�ֻ����������������κ��߼��жϣ� ----
   g_lp_blk�����һ�ε͹����жϵ����ԭ��
     0=����˯  1=δ�ɹ���ѹ  2=USB������  3=���ŵ�δö��  4=����δ��Ĭ(����ʹ��ʱΪ 2 ���Ӵ���)
     5=������˯  6=֡δ������  7=�˵�������  8=��������Flash  9=��д��¼
     10=��¼����  11=�ѵ���¼��  20=����STOP��  21=�ձ����� */
volatile uint8_t  g_lp_blk      = 0;
volatile uint32_t g_lp_loop_cnt = 0;                  /* ��ѭ��Ȧ���������ж� CPU �Ƿ��ڿ�ת */
volatile uint16_t g_lp_chunk    = 0;                  /* ���һ���õķ�Ƭʱ��(s) */
/* ---- ˯��˲��� GPIO ���գ�Halt ʱֱ�ӿ���Щֵ��֪��ÿ��������˯ʱ��ʲô״̬ ---- */
volatile uint32_t g_crl_a = 0, g_crh_a = 0, g_odr_a = 0;
volatile uint32_t g_crl_b = 0, g_crh_b = 0, g_odr_b = 0;
volatile uint32_t g_crl_c = 0, g_crh_c = 0, g_odr_c = 0;


static uint32_t s_task_last_sec = 0;         /* �ϴ������ɼ�/ˢ��ʱ�� RTC �������� */
static uint8_t  s_task_valid    = 0;         /* �Ƿ��Ѿ�����һ�λ�׼ */

void MX_GPIO_Init (void);
/* F1 �� HAL �� USB �����ж������ǿ�Ƹ�λ�굥Ԫ��FRES ���壩�������� ISTR �� RESET ��־��
   ���ߺ�����ȴ�����һֱ�����ء���ʵ�⿨סԼ 26s �ű����Ź���λ���ڼ� MCU ���� 30mA��
   ���Ǳ����Ϳ� VBUS ��ѹ����λ��γ�������Ҫ����֡��ʼ�� ESOF �жϣ���ʼ����ɺ�ֱ�ӹص��� */
static void usb_irq_trim(void)
{
    USB->CNTR &= (uint16_t)~(USB_CNTR_SUSPM | USB_CNTR_SOFM | USB_CNTR_ESOFM);
    /* ISTR �� rc_w0��д 0 ���־��HAL �Ĺ����ֻ֧����־����������λ��
       ������ SUSP ��־���ڱ�� USB �ж���� CPU �Ͻ��Ǹ�����ѭ����������� */
    USB->ISTR &= (uint16_t)~(USB_ISTR_SUSP | USB_ISTR_ESOF | USB_ISTR_SOF);
}

/* ���׹ص� USB �ж��棺���Ρ����־���� NVIC ���𡢹� NVIC �ߡ�
   ���ߺ�����ߵ���������������־ + �κ�һ�� USB �ж϶����ܰ� CPU ��ס�� */
static void usb_irq_off(void)
{
    USB->CNTR &= (uint16_t)~(USB_CNTR_SUSPM | USB_CNTR_SOFM | USB_CNTR_ESOFM |
                             USB_CNTR_WKUPM | USB_CNTR_ERRM | USB_CNTR_CTRM);
    USB->ISTR &= (uint16_t)~(USB_ISTR_SUSP | USB_ISTR_WKUP | USB_ISTR_ERR |
                             USB_ISTR_SOF | USB_ISTR_ESOF | USB_ISTR_PMAOVR);
    NVIC_ClearPendingIRQ(USB_LP_CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
}

/* ===================== ���� USART1��PA9=ISP_T / PA10=ISP_R��9600 8N1�� =====================
 * ʹ�ܿ��أ�MyEMBcfg.MyPara_Bit[2] �� UART_ENABLE λ��0x08��
 *   1 -> PA9/PA10 ����Ϊ USART1��9600 8N1�������жϰ�ÿ���ֽ�ι modbus_rx_byte(..., RX_SRC_UART)
 *   0 -> �� USART1��PA9/PA10 ת�������루�����գ���ش�����©�磩
 * ͨѶЭ�飺�� USB CDC ��ȫһ�¡���ͬһ�� modbus_rx_byte ֡״̬����ͬһ��Ӧ��֡��
 *          proto_reply() �ѻذ�ֻ���ء���������������Ǹ��ڡ���
 */
static uint8_t  s_uart_on   = 0;            /* 1 = USART1 ��ǰ�ѳ�ʼ�� */
static uint8_t  s_rx_src    = RX_SRC_USB;   /* ���һ���ֽڵ���Դͨ�� */
static uint32_t s_uart_baud = 9600u;        /* ��ǰ���õĲ����ʣ�Baudbit �ı�ʱ����ֵ�ؿ� */

/* PA9/PA10 ��Ϊ�������룺���ڹر�/STOP ˯���ڼ��ã��������������������ĵ� */
static void uart_pins_idle(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin   = GPIO_PIN_9 | GPIO_PIN_10;
    gpio.Mode  = GPIO_MODE_INPUT;
    gpio.Pull  = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &gpio);
}

/* MyEMBcfg.Baudbit -> ʵ�ʲ����ʣ�1:2400 / 2:4800 / 3:9600 / 4:19200 / 5:115200 / ����:9600 */
static uint32_t uart_port_baudrate(void)
{
    switch (MyEMBcfg.Baudbit)
    {
        case 1:  return 2400u;
        case 2:  return 4800u;
        case 3:  return 9600u;
        case 4:  return 19200u;
        case 5:  return 115200u;
        default: return 9600u;
    }
}

/* �����ڣ����ʰ� Baudbit��usart_init �ڲ�������Ÿ���(AF)��ʱ�ӡ�8N1�������ж� */
static void uart_port_on(void)
{
    s_uart_baud = uart_port_baudrate();
    usart_init(s_uart_baud);
    s_uart_on = 1;
}

/* �ش��ڣ����跴��ʼ�� + ��ʱ�� + ����ת�������� + ���֡ */
static void uart_port_off(void)
{
    if (!s_uart_on)
    {
        return;
    }
    HAL_UART_DeInit(&g_uart1_handle);
    HAL_NVIC_DisableIRQ(USART1_IRQn);       /* ���ж��߲�����𣺱��� DeInit ������жϽ��վ�� */
    NVIC_ClearPendingIRQ(USART1_IRQn);
    __HAL_RCC_USART1_CLK_DISABLE();
    uart_pins_idle();
    recnum  = 0;
    recflag = 0;
    Combit  = 0;
    s_uart_on = 0;
}

/* ����ʵ��״̬��������λ����ѭ��ÿȦ��STOP ���Ѻ����һ�� */
void uart_port_sync(void)
{
    uint8_t  want = ((MyEMBcfg.MyPara_Bit[2] & UART_ENABLE) != 0) ? 1u : 0u;
    uint32_t baud = uart_port_baudrate();

    if (!want)
    {
        if (s_uart_on)
        {
            uart_port_off();
        }
        return;
    }

    if (!s_uart_on)
    {
        uart_port_on();                      /* �״δ� */
        return;
    }

    if (baud != s_uart_baud)                 /* Baudbit ���ˣ����������ؿ�һ�� */
    {
        uart_port_off();
        uart_port_on();
    }
}


/* ˯ǰ���ã����ڿ��ž͹ص���STOP �� USART ͣ�ӣ�����ֻ���� PA10 ���գ� */
static void uart_port_sleep(void)
{
    uart_port_off();
}

/* ͳһ�ذ���ͬһ������ֻ֡�ظ���������Ǹ��ڣ�UART �� USB CDC������·Э����ȫһ�� */
void proto_reply(uint8_t *buf, uint16_t len)
{
    if (s_rx_src == RX_SRC_UART)
    {
        if (s_uart_on)
        {
            HAL_UART_Transmit(&g_uart1_handle, buf, len, 1000);
            g_lp_quiet_ms = 0;                /* ���ڷ������ݣ����þ�Ĭ��ʱ */
        }
    }
    else
    {
        cdc_vcp_data_tx(buf, len);
    }
}

void lp_key_exti_init(void);
void lp_step(void);
void recorder_add_seconds(uint32_t sec);
static void lp_service_task(void);
int main(void)
{
   
  
    
    HAL_Init();                                             /* ��ʼ��HAL�� */
    sys_stm32_clock_init(RCC_PLL_MUL9);                     /* ����ʱ��, 72Mhz */
    delay_init(72);                                         /* ��ʱ��ʼ�� */
    /* USART1(PA9=ISP_T/PA10=ISP_R, 9600 8N1)���ϵ��ȿ�����֤ printf->fputc �д���ʱ�ӿ��ã�
       ֮����ѭ�� uart_port_sync() �ٰ� MyEMBcfg.MyPara_Bit[2] �� UART_ENABLE λ�������տ�/�� */
    uart_port_on();                                         /* �ϵ��ȿ� USART1(PA9/PA10)����ʱ Flash ����δ���أ�Baudbit=0 ��Ĭ�� 9600��Varinit �� sync ��ʵ�ʵ��ؿ���
                                                               USB ����־�� printf->fputc������ʱ��û���ͻῨ�������� */
    led_init();                                             /* ��ʼ��LED */
		gtim_timx_init(10 - 1, 7200 - 1);                        /* 10Khz�ļ���Ƶ�ʣ�����10 ��Ϊ1ms */
	/* ADC ��Ϊ"�õ��ſ�"���ڲ��¶��� USB ��λͨ����ȡ����ֻʣ��ص�ѹ */
	iwdg_init(IWDG_PRESCALER_256, 4095);                        /* Լ 26s @40kHz LSI���� STOP ��Ƭ˯�������� */  
	MX_GPIO_Init ();
	tft_ui_init();                                          /* TFT (ST7789 软件模拟 SPI) 初始化, 取代原 HT1621 段码 LCD */
	bt_power_init();                                       /* 蓝牙模块电源使能 PA8, 默认断电 */
	cst836u_init();                                        /* CST836U 触摸初始化 (软件 I2C PB0/PB1, INT PB8) */

	rtc_init(MyEMBcfg.RecIntervalMin);
	recorder_init();
/* pwm_init();  PWM released, PA6/PA7 -> ADC */
/* freq_etr_init(); released: PA0 reused as W25Q128 EE_CS */
    key_init();                                                
    lp_key_exti_init();                                        /* �������½����жϣ���ش���ʱ�ɻ��� */
USBD_Init(&USBD_Device, &VCP_Desc, 0);              /* ��ʼ��USB�豸 */
USBD_RegisterClass(&USBD_Device, &USBD_CDC);       /* ע��CDC�� */
USBD_CDC_RegisterInterface(&USBD_Device, &USBD_CDC_fops);  /* ע��CDC�ӿڻص� */
USBD_Start(&USBD_Device);                          /* ����USB */
usb_irq_trim();                                    /* �ص� SUSP/SOF �жϣ�������ע�� */

	Powerupcnt=0;	 // only once set 0 when  power on   or reset , do not put it in varini
		powerbit=0;
  CFG_RST_BIT=0;
 	ADC_TEMP_BIT=0;
	tstsecondcnt=0;
	timercnt=0;
	
	Tconvflag = 0;
    Treadflag = 0;
 
		
	cntarray[3]=250;
	cntarray[4]=500;
	Parachgbit=0;
	Parachgdelay=0;
  keydelaycnt=0; 
		
	
    while (1)
    {
    g_lp_loop_cnt++;
			StartTConv();
			TemRead();
			
			if(powerbit)
 	 Varinit();
 	     uart_port_sync();          /* ��������󣺰� MyPara_Bit[2] �� UART_ENABLE λ���� USART1 */
			
			
   receivecommand();
    
			
				 if(Parachgdelay>CFGCNT)
{ 
 CfgSavecheck();
 }
 
 if(CFG_RST_BIT==0)
	 iwdg_feed(); 
 
 
 if(ADC_TEMP_BIT==1)
 {ADC_TEMP_BIT=0;
    adc_batt_init();                 /* ADC �õ��ſ����������̹� */
    adc_power_sample();              /* BVT + USBE��g_batt_mv / g_usb_plug��USB ��ѹ ADC ��λ�� */
    adc_power_off();
    /* ֻ�� VBUS ����λ�����������豸�����������Ų����� STOP������ 48MHz û�� CDC �������
       ֻ�� dev_state ���У����ߺ�����һֱͣ�� CONFIGURED���豸����Զ˯����ȥ */
    usb_online = (g_usb_plug && (USBD_Device.dev_state == USBD_STATE_CONFIGURED)) ? 1U : 0U;
    s_pwr_ready = 1;                 /* ��ѹ�Ѳ��������͹��ĵ��ȿ��жϹ���״̬ */
   sht_calc() ;
	   recorder_tick_second();  
    }

		if(RECORD_BIT) { RECORD_BIT = 0; recorder_write_one(); }

		tft_ui_refresh();                                   /* TFT 界面刷新: 温湿度 / 时间日期 / 电量 / 记录数 */

		/* 触摸轮询: 上下滑切换主界面/配置界面; 配置屏内点按开关与步进器 */
		{
			uint16_t tx = 0, ty = 0;
			uint8_t  tp_down = cst836u_read_point(&tx, &ty);
			if(tp_down)
			{
				g_lp_hold_ms = LP_KEY_HOLD_MS;          /* 触摸事件阻止入睡 */
				g_lp_quiet_ms = 0;
			}
			tft_ui_touch_event(tx, ty, tp_down);
		}

		lp_step();                                           /* �͹��ĵ��ȣ���������Ž� STOP�������������� */

/* PWM_Output_Update();  PWM released */
	}
}

void sht_calc(void)
{ float tt;
  tt=(float)W_ADCnt*0.0267032883192187-450;//temp	 
 		  

   cntarray[1]=(int16_t)(tt);   /* �� ��10 ֵ��25.3�� -> 253 */
 

 tt=RH_ADC[0]*0.0190737773708705-60;//hum	   
	   
	  
	 cntarray[0]=(int16_t)(tt);   /* ʪ�� ��10��60.5%RH -> 605 */
}
void MX_GPIO_Init (void)
{__HAL_RCC_GPIOB_CLK_ENABLE();
GPIO_InitTypeDef gpio_init = {0};
gpio_init.Pin = GPIO_PIN_10 | GPIO_PIN_11;
gpio_init.Mode = GPIO_MODE_INPUT;
gpio_init.Pull = GPIO_PULLUP;
HAL_GPIO_Init(GPIOB, &gpio_init);
}


/* ===================== �͹���ʵ�� ===================== */

/* 按键 PB2 + 触摸中断 PB8 下降沿唤醒: 有触摸/按键时阻止进入低功耗 */
#define TP_INT_PIN      GPIO_PIN_8

void lp_key_exti_init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();

    gpio.Pin  = KEY3_PIN | TP_INT_PIN;
    gpio.Mode = GPIO_MODE_IT_FALLING;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KEY_GPIO_PORT, &gpio);

    HAL_NVIC_SetPriority(EXTI2_IRQn, 1, 0);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
}

/* EXTI �ص���ֻ����"��������˯��ȥ" */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if((GPIO_Pin == KEY3_PIN) || (GPIO_Pin == TP_INT_PIN))
    {
        g_lp_hold_ms = LP_KEY_HOLD_MS;
        g_lp_quiet_ms = 0;                    /* ��������Ϊһ�λ�����¸� 2 ���Ӵ��� */
    }
}

/* ���� USB���Ȱ� USB ���عҵ������ϣ�USBD_DeInit -> Init/Start��������Ƭ��λ��
   ��Ƭ��λ��������������һ�ε�Դ˲̬�����ع�ʧ�ܣ�3s ������û���豸�����������˻���·�� */
static void usb_soft_reinit(void)
{
    USBD_DeInit(&USBD_Device);
    USBD_Init(&USBD_Device, &VCP_Desc, 0);
    USBD_RegisterClass(&USBD_Device, &USBD_CDC);
    USBD_CDC_RegisterInterface(&USBD_Device, &USBD_CDC_fops);
    USBD_Start(&USBD_Device);
    HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);    /* ����ʱ�ع�������Ҫ�� */
    usb_irq_trim();                              /* �عҺ�ͬ���ص� SUSP/SOF �ж� */
    s_usb_soft_ms = HAL_GetTick();
}

/* USB �� D+/D- �ڶ��ߺ���븡������
  */
static void usb_pins_float(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    g.Pin  = GPIO_PIN_11 | GPIO_PIN_12;
    g.Mode = GPIO_MODE_ANALOG;
    g.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &g);

    /* RUN �ƣ�PB5��������������ͻ�ѵƵ�����˯��ʱ����ߵ�ƽ */
    __HAL_RCC_GPIOB_CLK_ENABLE();
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_5, GPIO_PIN_SET);
}

 
static void usb_dev_release(void)
{
    usb_irq_off();                       /* �ȹ��ж��棨ʱ�ӻ��ڣ����ٲ��豸 */
    USBD_DeInit(&USBD_Device);
    usb_online      = 0;
    s_usb_soft_ms   = 0;
    s_usb_retry     = 0;
    usb_pins_float();                    /* D+/D- ���գ��ϵ� 1.5K ������ 2mA */
}

 
static void usb_vbus_fall_check(void)
{
    if(s_usb_unplugged)                    /* ���аγ��������ظ����� */
    {
        s_vbus_ref = 0;
        return;
    }
    if(!g_usb_plug)                        /* ������λ��ֵ(2000mV)������ */
    {
        s_vbus_ref      = 0;
        s_usb_unplugged = 1;
        usb_dev_release();
        return;
    }
    if(s_vbus_ref == 0u)                   /* ��һ�μ�����λ���ǻ�׼ */
    {
        s_vbus_ref = g_vbus_mv;
        return;
    }
    if(g_vbus_mv > (uint16_t)(s_vbus_ref + 20u))   /* ������������ˢ�»�׼ */
    {
        s_vbus_ref = g_vbus_mv;
        return;
    }
    if((uint16_t)(g_vbus_mv + 120u) < s_vbus_ref)  /* ����λ��׼�� 120mV������ */
    {
        s_vbus_ref      = 0;
        s_usb_unplugged = 1;
        usb_dev_release();
    }
}

static void usb_plug_handler(void)
{
    uint8_t cfg;

    /* ÿȦ���� VBUS�����ߺ�Ҫ����� unplugged �� 1���ſ��ܽ� STOP��
       ��ǰ��䱻 "�ϵ��û˯��" ���ŵ����������߿����ٰ��߾���Զ˯����ȥ�� */
    usb_vbus_fall_check();

    if(s_usb_unplugged)
    {
        /* ���أ���ѹҪ�ص� 3V ���ϲ��� VBUS ����λ�������ѹ�������� */
        if(g_usb_plug && (g_vbus_mv > 3000u))
        {
            s_usb_unplugged = 0;
            s_usb_was_plug  = 1;
            s_usb_retry     = 0;
            s_usb_soft_ms   = 0;
            usb_soft_reinit();
        }
        return;
    }

    if(!g_usb_plug)                          /* VBUS ������λ��ֵ������ */
    {
        s_usb_unplugged = 1;
        s_usb_was_plug  = 0;
        usb_dev_release();
        return;
    }

    cfg = (USBD_Device.dev_state == USBD_STATE_CONFIGURED) ? 1U : 0U;
    if(cfg)                                  /* �ѱ��������ã�����ȫ�� */
    {
        s_usb_was_plug  = 1;
        s_usb_soft_ms   = 0;
        s_usb_retry     = 0;
        return;
    }

    if(!s_usb_was_plug)                      /* VBUS �����أ��²��� */
    {
        s_usb_was_plug = 1;
        usb_soft_reinit();
        return;
    }
    if(s_usb_soft_ms == 0u)
    {
        usb_soft_reinit();                   /* ��һ�η��ֲ��룺���ع� */
        return;
    }
    if((HAL_GetTick() - s_usb_soft_ms) > 3000u)
    {
        s_usb_retry++;
        if(s_usb_retry >= 2u)
        {
            s_usb_unplugged = 1;             /* ����ûö�ٳɹ���������Ƭ��λ������˯�� */
            s_usb_soft_ms   = 0;
        }
    }
}

/* �жϵ�ǰ�Ƿ������� STOP */
static uint8_t lp_can_sleep(void)
{
    uint32_t idle_limit;

    if(!s_pwr_ready)                    { g_lp_blk = 1;  return 0; }   /* ��û�ɹ���ѹ���ȱ�˯ */
    if(usb_online)                      { g_lp_blk = 2;  return 0; }   /* ���������ã�CDC ��Ҫ 48MHz ʱ�� */
    if(g_usb_plug && !s_usb_unplugged)  { g_lp_blk = 3;  return 0; }   /* ���ŵ���ûö�٣�����ʱ��ö�� */
    /* ����ʹ�ܣ�����/��λ�����ã�ʱ�� 2 ���ӻ���ڣ�δʹ���԰� 1.5s ������˯ */
    idle_limit = ((MyEMBcfg.MyPara_Bit[2] & UART_ENABLE) != 0) ? LP_UART_ACTIVE_MS : LP_UART_IDLE_MS;
    if(g_lp_quiet_ms < idle_limit)      { g_lp_blk = 4;  return 0; }   /* ���ڸ����շ����Ⱦ�Ĭ */
    if(g_lp_hold_ms)                    { g_lp_blk = 5;  return 0; }   /* �ձ��������� */
    if(recflag || recnum)               { g_lp_blk = 6;  return 0; }   /* ֡��û������ */
    if(setKeySatus != 0)                { g_lp_blk = 7;  return 0; }   /* �˵������� */
    if(Parachgbit)                      { g_lp_blk = 8;  return 0; }   /* �������� Flash */
    if(RECORD_BIT)                      { g_lp_blk = 9;  return 0; }   /* ��д��¼�� */
    if(g_rec_full)                      { g_lp_blk = 10; return 0; }
    g_lp_blk = 0;                                                     /* ������ STOP */
    return 1;
}

/* �˳��͹��ĵ��ȣ����ӸĻ�"��¼���" */
static void lp_exit(void)
{
    if(s_lp_sleeping)
    {
        s_lp_sleeping = 0;
        rtc_set_interval_min(MyEMBcfg.RecIntervalMin);
    }
}

/* ˯���ڼ� TIM4 ͣ�ڣ����� 1s �����ϵ�����SHT �ɼ���ʱ����������ʪ��ˢ�£�
   �����Լ��ܣ������� RTC ��ʵʱ�䲹������֤����ÿ 30s ������ˢ��һ�Ρ� */
static void lp_service_task(void)
{
    RTC_TimeTypeDef rt;
    RTC_DateTypeDef rd;
    uint32_t now_sec;
    uint32_t elapsed;

    if(rtc_get_calendar(&rt, &rd) != HAL_OK) { return; }

    now_sec = (uint32_t)rt.Hours * 3600u + (uint32_t)rt.Minutes * 60u + rt.Seconds;
    if(s_task_valid)
    {
        elapsed = (now_sec + 86400u - s_task_last_sec) % 86400u;
        if(elapsed < LP_SHT_REFRESH_SEC) { return; }        /* ����һ��ˢ�����ڣ�30s����������ֻ�ɵ�ѹ�����ٲɼ���ʪ�� */
    }
    s_task_last_sec = now_sec;
    s_task_valid    = 1;

    /* SHT40 ����ת����0xFD ���� -> ��ת�� -> ���أ�����ģʽ�� TIM �� 200/400ms ���ģ�����ͬ������ */
    Tconvflag = 1;
    StartTConv();
    delay_ms(20);
    Treadflag = 1;
    TemRead();
    sht_calc();

    /* ��ص�ѹ + USB ��λ��ÿ����һ�Σ��������̹� ADC */
    adc_batt_init();
    adc_power_sample();
    adc_power_off();

    /* ʱ������ʪ���������˵���ʱ������ʾ�������������̣� */
    if(setKeySatus == 0)
    {
        timesegupdate();
        Dispshowbit  = 1;
        BlinkIntbit  = 1;
        tft_ui_refresh();
    }
}

/* ˯һ����Ƭ��STOP + RTC ���ӻ��ѣ������ָ�ʱ�������� */
static void lp_sleep_once(uint16_t chunk_sec)
{
    adc_power_off();                         /* ADC ʹ��Ҫ 1~2 mA��˯ǰ����ص� */
    EXTI->PR = 0x000FFFFFu;                  /* �� EXTI ����λ������ WFI ���̷��� */
    NVIC_ClearPendingIRQ(RTC_Alarm_IRQn);
    NVIC_ClearPendingIRQ(EXTI2_IRQn);
    NVIC_ClearPendingIRQ(EXTI9_5_IRQn);
    NVIC_ClearPendingIRQ(USART1_IRQn);
    NVIC_ClearPendingIRQ(TIM4_IRQn);
    NVIC_ClearPendingIRQ(USB_LP_CAN1_RX0_IRQn);
    NVIC_ClearPendingIRQ(ADC1_2_IRQn);

	
	 
//#if LCD_OFF_IN_SLEEP
  //  lcd_sleep_enter();                       /* �� HT1622 ���������ڣ�ʡ ~150uA ���� */
//#endif

//	if(MyEMBcfg.MyPara_Bit[2]&LCD_OFF_IN)
//		lcd_sleep_enter(); 
	
    rtc_set_short_alarm_sec(chunk_sec);      /* ���� Alarm A ����Ƭ��ʱ�� */
    HAL_SuspendTick();                       /* SysTick 1ms ���� WFI���ȹص� */
    usb_pins_float();                        /* ˯ǰȷ�� D+/D- ������ */
    	uart_port_sleep();                       /* ˯ǰ�� USART1��PA9/PA10 ת�������������©�� */
    g_crl_a = GPIOA->CRL; g_crh_a = GPIOA->CRH; g_odr_a = GPIOA->ODR;
    g_crl_b = GPIOB->CRL; g_crh_b = GPIOB->CRH; g_odr_b = GPIOB->ODR;
    g_crl_c = GPIOC->CRL; g_crh_c = GPIOC->CRH; g_odr_c = GPIOC->ODR;
    g_lp_blk = 20;                           /* �����룺���� STOP �� */
    HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
    g_lp_blk = 21;                           /* �����룺�ձ����� */
    /* ---- ���Ѻ��ں˻ص� HSI 8MHz�������ؽ� 72MHz ��������� ---- */
    sys_stm32_clock_init(RCC_PLL_MUL9);
    delay_init(72);
    SHT_DelayScale(1);                       /* SHT λʱ��ָ� 72MHz �궨ֵ */
    HAL_ResumeTick();
    gtim_timx_init(10 - 1, 7200 - 1);        /* 10kHz ������10 �� = 1ms */
    uart_port_sync();                        /* STOP ���Ѻ� USART ʱ���Ѷ�ʧ����ʹ��λ�ؽ� 9600 8N1 */
    adc_batt_init();                         /* ADC ˯ǰ�� DeInit���������³�ʼ����У׼ */
    adc_power_sample();                      /* �Ѻ����̲�һ�Σ��ж�˯���ڼ��Ƿ���� USB */
    adc_power_off();
    s_pwr_ready = 1;

    /* ˯���ڼ��ղ����������ݣ�֡������������ɾ� */
    recnum = 0; recflag = 0; Combit = 0;
    g_lp_quiet_ms = LP_UART_ACTIVE_MS;       /* �����޻����Ϊ��Ĭ��������������˯�����ֽڻ��������¼�ʱ */
    I2reset();                               /* SHT ʱ�򱻴�ϣ���λ����������ת */
    Tconvflag = 0; Treadflag = 0;

#if LCD_OFF_IN_SLEEP
    lcd_sleep_exit();                        /* �ָ���������ʾ��RAM ������������ˢ�� */
#endif
    recorder_add_seconds(chunk_sec);         /* ��¼��ʱ����ʵ˯��ʱ���ƽ� */
    lp_service_task();                       /* ���� 1s ����SHT �ɼ� + ʱ��/��ʪ��ˢ�£���1��/���ӣ� */
    iwdg_feed();
}

/* ��ѭ��ÿȦ���ã���˯��˯һ����Ƭ������˯���������� */
void lp_step(void)
{
    uint16_t chunk = LP_SLEEP_CHUNK_SEC;
    uint32_t interval_sec;
    uint32_t remaining;

    usb_plug_handler();                  /* ÿȦ���� VBUS������/���붼Ҫ��ʱ��Ӧ */

    if(!lp_can_sleep())
    {
        lp_exit();
        return;
    }

    if(MyEMBcfg.RecIntervalMin > 0u)
    {
        interval_sec = (uint32_t)MyEMBcfg.RecIntervalMin * 60u;
        if(rec_sec_cnt >= interval_sec)      /* ����¼�㣺������ѭ��д��¼ */
        {
            g_lp_blk = 11;               /* �ѵ���¼�� */
            lp_exit();
            return;
        }
        remaining = interval_sec - rec_sec_cnt;
        if(remaining < (uint32_t)chunk)
        {
            chunk = (uint16_t)remaining;     /* ���һƬ��ȷ˯����¼ʱ�� */
        }
    }

    s_lp_sleeping = 1;
    g_lp_chunk = chunk;
    lp_sleep_once(chunk);

    usb_plug_handler();                      /* ˯���в����� USB�����عң�ʧ�ܲ��˻���Ƭ��λ�� */
    if(g_lp_hold_ms)
    {
        lp_exit();                           /* �������ѣ��ָ��������� */
    }
}


void Varinit(void)  // ������ʼ������ȡflash�е�ֵ
{
    uint8_t i;
    uint16_t buf[(EMB_CFG_SIZE + 1)/2];  // ���ֻ�����������ȡ��
    uint8_t *temP;
   powerbit=0;
    EMBcfg_P = &MyEMBcfg;
    temP = (uint8_t *)EMBcfg_P;

    // cfg flash read�����������ֻ��壬�ٿ������ṹ��
    stmflash_read(FLASH_SAVE_ADDR, buf, (EMB_CFG_SIZE + 1)/2);
    for(i = 0; i < EMB_CFG_SIZE; i++)
    {
        temP[i] = ((uint8_t *)buf)[i];
    }

    MyADD = MyEMBcfg.My485ADD[0];

    /* record interval: 0 = disabled, unit minute, 1..1440 (1440 = once a day) */
    if(MyEMBcfg.RecIntervalMin > RTC_INTERVAL_MIN_MAX)
    {
        MyEMBcfg.RecIntervalMin = RTC_INTERVAL_MIN_DEFAULT;
    }
    rtc_set_interval_min(MyEMBcfg.RecIntervalMin);
    recorder_restart_interval();      /* count a fresh interval after any config load */

    // �ж�Flash�ǿյ�(0xFF)������Ĭ�ϲ�����д��Flash
 if( (MyEMBcfg.My485ADD[0] == 0xFF) && (MyEMBcfg.My485ADD[1] == 0xFF) )
	
    {
        MyADD = 1;
        MyEMBcfg.Baudbit =5;//1:2400/ 2:4800/ 3:9600/ 4:19200/ 5:115200/����:9600
        MyEMBcfg.My485ADD[0] = 1;
        MyEMBcfg.My485ADD[1] = 1;
        MyEMBcfg.RH_K = 1.0f;
        MyEMBcfg.RH_A = 0.0f;
        MyEMBcfg.T_K = 1.0f;
        MyEMBcfg.T_A = 0.0f;
        MyEMBcfg.Tf_K = 0.0390625f;
        MyEMBcfg.Tf_A = 400.0f;
 
        MyEMBcfg.WPpara[1] = 0;
        MyEMBcfg.WPpara[2] = 0;
        MyEMBcfg.T_off = 0;
        MyEMBcfg.RH_off = 0;

        MyEMBcfg.MyPara_Bit[2] = UART_ENABLE;
        MyEMBcfg.MyPara_Bit[0] = 0;
        MyEMBcfg.MyPara_Bit[1] = 0;
        MyEMBcfg.MyPara_Bit[3] = DT_Model;
        MyEMBcfg.Pedge_Num = 7;
				
				  MyEMBcfg.T_Range[0]=100;
		  MyEMBcfg.T_Range[1]=0;
		   MyEMBcfg.O_Range[0]=20;
		  MyEMBcfg.O_Range[1]=4;
			
	  MyEMBcfg.RHI_K=0;
MyEMBcfg.RHI_A=100;
MyEMBcfg.TI_K=0;
MyEMBcfg.TI_A=100;
	MyEMBcfg.RecIntervalMin = 60;


        // Ĭ�ϲ���д��Flash
        for(i = 0; i < EMB_CFG_SIZE; i++)
        {
            ((uint8_t *)buf)[i] = temP[i];
        }
        stmflash_write(FLASH_SAVE_ADDR, buf, (EMB_CFG_SIZE + 1)/2);
    }
}

void CfgSavecheck(void)
{
    uint32_t i;
    uint8_t *temP;
    uint16_t buf[(EMB_CFG_SIZE + 1U)/2U];

    // �ر�ȫ���жϣ����51�� EA=0��
    __disable_irq();

    Parachgbit = 0;
    Parachgdelay = 0;

    temP = (uint8_t *)EMBcfg_P;

    // �ѽṹ�����ݿ��������ֻ�����
    for(i = 0; i < EMB_CFG_SIZE; i++)
    {
        ((uint8_t *)buf)[i] = *temP++;
    }

    // stmflash_write�ڲ��Դ����� + д�� 
    stmflash_write(FLASH_SAVE_ADDR, buf, (EMB_CFG_SIZE + 1U)/2U);

    // д�����¼���һ���������ԭ���߼�һ��
    Varinit();
        uart_port_sync();          /* ��������󣺰� MyPara_Bit[2] �� UART_ENABLE λ���� USART1 */

    // ��ȫ���жϣ���� EA=1��
    __enable_irq();
		//CFG_RST_BIT=1;
}


void RS485Rec_en(void)
{
    // DE=0 ����
 //   HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_RESET);
}
void RS485Rec_dis(void)
{
    // DE=1 ����
   // HAL_GPIO_WritePin(RS485_DE_PORT, RS485_DE_PIN, GPIO_PIN_SET);
}

/**
 * @brief Modbus CRC16
 */
uint16_t crc16_Modbus(uint8_t *buf, uint16_t len)
{
    uint16_t crc = 0xFFFF;
    uint16_t i,j;
    for(i=0; i<len; i++)
    {
        crc ^= buf[i];
        for(j=0; j<8; j++)
        {
            if(crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

/**
 * @brief ����֡������ڣ���ѭ����� recflag==1 ����
 */
/* Modbus �ֽ���״̬��: UART �� USB CDC ����
 * ÿ���ֽڵ�һ��, ����һ֡�� recflag=1 */
void modbus_rx_byte(uint8_t b, uint8_t src)
{
    s_rx_src = src;                      /* ��ס��һ֡����Դ�ڣ��ذ�ֻ��ԭ· */
    g_lp_quiet_ms = 0;                   /* ���ֽڽ��������ڲ���Ĭ���ݲ��� STOP */
    if(Comdelay >= Com_delay)
    {
        recnum = 0;
    }

    if(recnum == 0)
    {
        if ((b == MyADD) || (b == 0))
        {
            Combit = 1;
            Comdelay = 0;
            sbufin[5] = 0;
            sbufin[recnum] = b;
            recnum++;
        }
    }
    else if(recnum == 1) /* command */
    {
        if((b != 0x03) && (b != 0x10))
        {
            recnum = 0;
            return;
        }
        sbufin[recnum] = b;
        recnum++;
    }
    else if(recnum == 2) /* add hi */
    {
        /* add hi relaxed: record frame high byte may be 0x10 */
        sbufin[recnum] = b;
        recnum++;
    }
    else if(recnum == 3) /* add lo */
    {
        if(b > 255) { recnum = 0; return; }
        sbufin[recnum] = b;
        recnum++;
    }
    else if(recnum == 4) /* op number hi */
    {
        /* op hi relaxed */
        sbufin[recnum] = b;
        recnum++;
    }
    else if(recnum == 5) /* op number lo */
    {
        if(b > 255) { recnum = 0; return; }
        sbufin[recnum] = b;
        recnum++;
    }
    else
    {
        switch (sbufin[1])
        {
            case 0x03: /* read */
                if((recnum > 5) && (recnum < 8))
                {
                    sbufin[recnum] = b;
                    if(recnum == 7) { recflag = 1; }
                    else { recnum++; }
                }
                else { recnum = 0; return; }
                break;
            case 0x10: /* write */
                /* record-reset frame on meta base: two accepted framings */
                if((((uint32_t)sbufin[2] << 8) | sbufin[3]) == META_BASE_ADDR)
                {
                    if(recnum == 6)
                    {
                        sbufin[6] = b;
                        recnum++;
                    }
                    else if(sbufin[6] == 0x04u)
                    {
                        /* S6 byte count, data S7..S10, CRC S11/S12 */
                        if(recnum < 12) { sbufin[recnum] = b; recnum++; }
                        else { sbufin[recnum] = b; recflag = 1; }
                    }
                    else
                    {
                        /* S6..S9 data, CRC S10/S11 */
                        if(recnum < 11) { sbufin[recnum] = b; recnum++; }
                        else { sbufin[recnum] = b; recflag = 1; }
                    }
                    break;
                }
                if((recnum > 5) && (recnum < (9 + sbufin[6])))
                {
                    sbufin[recnum] = b;
                    if(recnum == (8 + sbufin[6])) { recflag = 1; }
                    else { recnum++; }
                }
                else { recnum = 0; return; }
                break;
            default:
                recnum = 0;
                return;
        }
    }
}

void receivecommand(void)
{
    union
    {
        uint8_t crc_byte[2];
        uint16_t crc16_int;
    }crc;
if(recflag==0) return;
    Combit = 0;
    recflag = 0;

    // recnum+1-2��ԭ�߼����ܳ��ȼ�2��CRC
    crc.crc16_int = crc16_Modbus(sbufin, recnum + 1 - 2);
    if (!((crc.crc_byte[1]==sbufin[recnum]) && (crc.crc_byte[0]==sbufin[recnum-1])))
    {
        outnum = 0;
        recflag = 0;
        recnum = 0;
        return;
    }

    outnum = 0;
    recflag = 0;
    recnum = 0;

    if(sbufin[0] == 0)
    {
        allprocess();
    }
    else if(sbufin[0] == MyADD)
    {
        switch(sbufin[1])
        {
        case 0x03:
            if(((uint32_t)sbufin[2] << 8 | sbufin[3]) >= META_BASE_ADDR)
                ReadRecords();
            else
                ReadRealTH(sbufin[3]);
            break;
        case 0x10:
            if(((uint32_t)sbufin[2] << 8 | sbufin[3]) == META_BASE_ADDR)
                RecorderResetCmd();
            else
                WPSet(sbufin[3]);
            break;
        default:
            RS485Rec_en();
            break;
        }
    }
    else
    {
        RS485Rec_en();
    }
}

void allprocess(void)
{
    switch(sbufin[1])
    {
    case COM_WRCmd:
        switch(sbufin[3])
        {
        case COM_WRADDRESS:
            SaveMeAddress();
            break;
        case 30:
            Toffset();
            break;
        case 32:
            RHoffset();
            break;
        case 34:
        case 36:
        case 40:
        case 42:
        case 44:
        case 46:
        case 52:
            Para_set(sbufin[3]);
            break;
        default:
            break;
        }
        break;
    case COM_RDCmd:
        if(sbufin[3]==COM_RDADDRESS)
        {
            ReadMeAddress();
        }
        break;
    default:
        break;
    }
}

void SaveMeAddress(void)
{
    union
    {
        uint8_t crc_byte[2];
        uint16_t crc16_int;
    }crc;

    MyEMBcfg.My485ADD[0] = sbufin[8];
    MyADD = sbufin[8];

    sbufin[0] = 0;
    sbufin[1] = 0x10;
    sbufin[2] = 0x0;
    sbufin[3] = COM_WRADDRESS;
    sbufin[4] = 0x0;
    sbufin[5] = 0x1;
    sbufin[6] = 0x0;
    sbufin[7] = 0x0;

    crc.crc16_int = crc16_Modbus(sbufin,6);
    sbufin[6] = crc.crc_byte[0];
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

    RS485Rec_dis();
    Parachgbit = 1;

  
   
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
  //  RS485Rec_en();
}

void ReadMeAddress(void)
{
    union
    {
        uint8_t crc_byte[2];
        uint16_t crc16_int;
    }crc;

    sbufin[0] = 0;
    sbufin[1] = 0x03;
    sbufin[2] = 2;
    sbufin[3] = 0x0;
    sbufin[4] = MyADD;

    crc.crc16_int = crc16_Modbus(sbufin,5);
    sbufin[5] = crc.crc_byte[0];
    sbufin[6] = crc.crc_byte[1];

    txdnumModbus = 5 + sbufin[2];
 //   RS485Rec_dis();

        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
  //  RS485Rec_en();
}

void ReadRealTH(uint8_t addoffset)
{
    union
    {
        uint8_t crc_byte[4];
        uint16_t crc16_int;
        int16_t signedintv;
        float tt;
    }crc;
 
    uint8_t *temP;
    uint8_t k;

    EMBcfg_P = &MyEMBcfg;
    temP = (uint8_t *)EMBcfg_P;

    sbufin[0] = MyADD;
    sbufin[1] = 0x03;
    sbufin[2] = 4;
 sbufin[2] = sbufin[5] + sbufin[5];
    switch(addoffset)
    {
    case COM_RDTHADDRESS:
        sbufin[2] = sbufin[5] + sbufin[5];

        crc.crc16_int = Temperature_internal_value;//cntarray[3];
        sbufin[3] = crc.crc_byte[1];
        sbufin[4] = crc.crc_byte[0];
        crc.crc16_int = cntarray[0];
        sbufin[5] = crc.crc_byte[1];
        sbufin[6] = crc.crc_byte[0];
        crc.crc16_int = cntarray[1];
        sbufin[7] = crc.crc_byte[1];
        sbufin[8] = crc.crc_byte[0];
        crc.crc16_int =g_batt_mv;
        sbufin[9] = crc.crc_byte[1];
        sbufin[10] = crc.crc_byte[0];
		
		    crc.crc16_int =g_vbus_mv;
        sbufin[11] = crc.crc_byte[1];
        sbufin[12] = crc.crc_byte[0];
		
 
        sbufin[13] =g_usb_plug;// crc.crc_byte[1];
        sbufin[14] =g_batt_pct;// crc.crc_byte[0];
        
        /* clear the payload bytes beyond the defined fields */
        for(k = 15; k < (3 + sbufin[2]); k++) { sbufin[k] = 0; }
        break;

    case 4:
			
		 temP = (uint8_t *)&MyEMBcfg.Baudbit;
        sbufin[4] = *(temP  );
        sbufin[3] = *(temP + 1);
        break;
		
		
    case 6:
    case 8:
    case 10:
    case 12:
    case 14:
    case 16:
			 temP = (uint8_t *)&MyEMBcfg.RH_off;
        sbufin[4] = *(temP + addoffset-6);
        sbufin[3] = *(temP + addoffset-6 + 1);
        break;

    case 18:
    case 20:
    case 22:
			  temP = (uint8_t *)&MyEMBcfg.RH_K;
        sbufin[6] = *(temP   + (addoffset - 18)*2);
        sbufin[5] = *(temP + (addoffset - 18)*2 + 1);
        sbufin[4] = *(temP + (addoffset - 18)*2 + 2);
        sbufin[3] = *(temP  + (addoffset - 18)*2 + 3);
        break;

    case 86:
    case 88:
        temP = (uint8_t *)&MyEMBcfg.WPpara[0];
        sbufin[3] = *(temP + (addoffset - 86)*2);
        sbufin[4] = *(temP + (addoffset - 86)*2 + 1);
        sbufin[5] = *(temP + (addoffset - 86)*2 + 2);
        sbufin[6] = *(temP + (addoffset - 86)*2 + 3);
        break;

    case 52:
        temP = (uint8_t *)&MyEMBcfg.Pedge_Num;
        sbufin[3] = *(temP);
        sbufin[4] = *(temP + 1);
        break;

    case 34:
        sbufin[3] = MyEMBcfg.MyPara_Bit[0];
        sbufin[4] = MyEMBcfg.MyPara_Bit[1];
        sbufin[5] = MyEMBcfg.MyPara_Bit[2];
        sbufin[6] = MyEMBcfg.MyPara_Bit[3];
        break;

 

    case 40:
        sbufin[2] = sbufin[5] + sbufin[5];
        crc.signedintv = MyEMBcfg.t1_cali;
        sbufin[3] = crc.crc_byte[0];
        sbufin[4] = crc.crc_byte[1];
        crc.crc16_int = MyEMBcfg.tfadc_cali[0];
        sbufin[5] = crc.crc_byte[0];
        sbufin[6] = crc.crc_byte[1];
        crc.crc16_int = MyEMBcfg.tfadc_cali[1];
        sbufin[7] = crc.crc_byte[0];
        sbufin[8] = crc.crc_byte[1];
        crc.crc16_int = MyEMBcfg.rh_cali;
        sbufin[9] = crc.crc_byte[0];
        sbufin[10] = crc.crc_byte[1];
        crc.crc16_int = MyEMBcfg.rh_caliadc[0];
        sbufin[11] = crc.crc_byte[0];
        sbufin[12] = crc.crc_byte[1];
        break;

		
			case 48:	  //T range  
//	case 50:	  //R range
	    temP = (uint8_t *)&MyEMBcfg.T_Range[0];
 sbufin[3] =*(temP+(addoffset-48)*2);
 sbufin[4] =*(temP+(addoffset-48)*2+1);
  sbufin[5] =*(temP+(addoffset-48)*2+2);
   sbufin[6] =*(temP+(addoffset-48)*2+3);
    break;
			
			
    case 64:
    case 66:
        temP = (uint8_t *)&MyEMBcfg.RHI_K;
        sbufin[6] = *(temP + (addoffset - 64)*2);
        sbufin[5] = *(temP + (addoffset - 64)*2 + 1);
        sbufin[4] = *(temP + (addoffset - 64)*2 + 2);
        sbufin[3] = *(temP + (addoffset - 64)*2 + 3);
        break;

    case 60:
    case 62:
        temP = (uint8_t *)&MyEMBcfg.RHI_A;
        sbufin[4] = *(temP + addoffset - 60);
        sbufin[3] = *(temP + addoffset - 60 + 1);
        break;

   

    case 92://TRK_A
    case 94://TRA_A
    case 96://
    case 98:
    case 100:
    case 102:
    case 104:
    case 106:
    case 108:
    case 110:
    case 112:
    case 114:
    case 116:
    case 118:
    case 120:
    case 122:
        temP = (uint8_t *)&MyEMBcfg.TRK_A;
        sbufin[6] = *(temP + (addoffset - 92)*2);
        sbufin[5] = *(temP + (addoffset - 92)*2 + 1);
        sbufin[4] = *(temP + (addoffset - 92)*2 + 2);
        sbufin[3] = *(temP + (addoffset - 92)*2 + 3);
        break;

    case 36:   /* record interval: 2 bytes, high byte first */
        sbufin[3] = (uint8_t)((MyEMBcfg.RecIntervalMin >> 8) & 0xFF);
        sbufin[4] = (uint8_t)(MyEMBcfg.RecIntervalMin & 0xFF);
        break;

    case 126:
        sbufin[3] = g_fw_ver[0];
        sbufin[4] = g_fw_ver[1];
        sbufin[5] = g_fw_ver[2];
        sbufin[6] = g_fw_ver[3];
        break;

    case 124:  /* myDT: year,month,day,hour,min,sec,weekday,0xFF, 8 bytes */
    {
        RTC_TimeTypeDef rt;
        RTC_DateTypeDef rd;
        sbufin[2] = 8;
        if (rtc_get_calendar(&rt, &rd) == HAL_OK)
        {
            sbufin[3]  = rd.Year;
            sbufin[4]  = rd.Month;
            sbufin[5]  = rd.Date;
            sbufin[6]  = rt.Hours;
            sbufin[7]  = rt.Minutes;
            sbufin[8]  = rt.Seconds;
            sbufin[9]  = rd.WeekDay;
            sbufin[10] = 0xFF;
        }
        else
        {
            sbufin[3] = sbufin[4] = sbufin[5] = 0;
            sbufin[6] = sbufin[7] = sbufin[8] = 0;
            sbufin[9]  = 0;
            sbufin[10] = 0xFF;
        }
        break;
    }

    default:
        RS485Rec_en();
        return;
    }

    crc.crc16_int = crc16_Modbus(sbufin, 3 + sbufin[2]);
    sbufin[3 + sbufin[2]] = crc.crc_byte[0];
    sbufin[4 + sbufin[2]] = crc.crc_byte[1];
    txdnumModbus = 5 + sbufin[2];

 //   RS485Rec_dis();
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
  //  RS485Rec_en();
}

 
void WPSet(uint8_t addoffset)
{
	union
    {
        uint8_t  crc_byte[4];
        uint16_t crc16_int;
        int16_t  signedintv;
        float    tt;
    }crc;

 
    uint8_t *temP;

    EMBcfg_P = &MyEMBcfg;
    temP = (uint8_t *)EMBcfg_P;

    uint8_t cfg_dirty = 1U;

    sbufin[4] = 0x00;

    switch (addoffset)
    {
     
				
				    case 4:
			
		   temP = (uint8_t *)&MyEMBcfg.Baudbit;
     *(temP  )     = sbufin[8];
            *(temP   + 1) = sbufin[7];
            break;

 
						
						
						

        case 6:   // R_off
        case 8:   // T_off
        case 10:  // Tf_off
        case 12:  // R_A
        case 14:  // T_A
        case 16:  // Tf_A
					  temP = (uint8_t *)&MyEMBcfg.RH_off;
				
				
            *(temP + addoffset-6)     = sbufin[8];
            *(temP + addoffset-6  + 1) = sbufin[7];
            break;

        case 18:  // RH_K
        case 20:  // T_K
        case 22:  // Tf_K
					  temP = (uint8_t *)&MyEMBcfg.RH_K;
            *(temP  + (addoffset - 18)*2 + 0) = sbufin[10];
            *(temP  + (addoffset - 18)*2 + 1) = sbufin[9];
            *(temP   + (addoffset - 18)*2 + 2) = sbufin[8];
            *(temP   + (addoffset - 18)*2 + 3) = sbufin[7];
            break;
 

        case 36:  // RecInterval: 0 = no record, unit minute, 1..1440 (1440 = once a day)
        {
            uint16_t v = (uint16_t)(((uint16_t)sbufin[7] << 8) | (uint16_t)sbufin[8]);
            if(v > RTC_INTERVAL_MIN_MAX) { v = RTC_INTERVAL_MIN_MAX; }
            MyEMBcfg.RecIntervalMin = v;
            rtc_set_interval_min(v);            /* 0 -> alarm off, no wake-up */
            recorder_restart_interval();        /* count from the new setting */
        }
        break;
						
						
        case 52:
            temP = (uint8_t *)&MyEMBcfg.Pedge_Num;
            *(temP + 0) = sbufin[7];
            *(temP + 1) = sbufin[8];
            break;

        case 64:  // RHI_K
        case 66:  // TI_K
            temP = (uint8_t *)&MyEMBcfg.RHI_K;
            *(temP + (addoffset - 64)*2 + 0) = sbufin[10];
            *(temP + (addoffset - 64)*2 + 1) = sbufin[9];
            *(temP + (addoffset - 64)*2 + 2) = sbufin[8];
            *(temP + (addoffset - 64)*2 + 3) = sbufin[7];
            break;
         case 60:  // RHI_A
        case 62:  // TI_A
            temP = (uint8_t *)&MyEMBcfg.RHI_A;
            *(temP + addoffset - 60 + 0) = sbufin[8];
            *(temP + addoffset - 60 + 1) = sbufin[7];
            break;

        case 92:
        case 94:
        case 96:
        case 98:
        case 100:
        case 102:
        case 104:
        case 106:
        case 108:
        case 110:
        case 112:
        case 114:
        case 116:
        case 118:
        case 120:
        case 122:
            temP = (uint8_t *)&MyEMBcfg.TRK_A;
            *(temP + (addoffset - 92)*2 + 0) = sbufin[10];
            *(temP + (addoffset - 92)*2 + 1) = sbufin[9];
            *(temP + (addoffset - 92)*2 + 2) = sbufin[8];
            *(temP + (addoffset - 92)*2 + 3) = sbufin[7];
            break;

        case 48:  // T_Range / O_Range
            temP = (uint8_t *)&MyEMBcfg.T_Range[0];
            *(temP + (addoffset - 48)*2 + 0) = sbufin[7];
            *(temP + (addoffset - 48)*2 + 1) = sbufin[8];
            *(temP + (addoffset - 48)*2 + 2) = sbufin[9];
            *(temP + (addoffset - 48)*2 + 3) = sbufin[10];
            break;

        case 30:
            Toffset();
            return;

        case 86:
        case 88:
            temP = (uint8_t *)&MyEMBcfg.WPpara[0];
            *(temP + (addoffset - 86)*2 + 0) = sbufin[7];
            *(temP + (addoffset - 86)*2 + 1) = sbufin[8];
            *(temP + (addoffset - 86)*2 + 2) = sbufin[9];
            *(temP + (addoffset - 86)*2 + 3) = sbufin[10];
            break;

        case 124:  /* myDT write: year,month,day,hour,min,sec,weekday,0xFF */
        {
            RTC_TimeTypeDef rt;
            RTC_DateTypeDef rd;
            rt.Hours   = sbufin[10];
            rt.Minutes = sbufin[11];
            rt.Seconds = sbufin[12];
            rd.Year    = sbufin[7];
            rd.Month   = sbufin[8];
            rd.Date    = sbufin[9];
            rd.WeekDay = (sbufin[13] <= 6U) ? sbufin[13] : 0U;
            if (rtc_calendar_is_valid(&rt, &rd))
            {
                if (rd.Year >= 20U)
                {
                    (void)rtc_set_calendar(&rt, &rd);      /* complete set: date + time */
                }
                else
                {
                    /* ��λ����ʱ���û������ڣ�2000-01-01��һ�𷢹�����ֻ��ʱ�䣬��סԭ���� */
                    RTC_TimeTypeDef ct;
                    RTC_DateTypeDef cd;
                    if (rtc_get_calendar(&ct, &cd) == HAL_OK)
                    {
                        (void)rtc_set_calendar(&rt, &cd);
                    }
                }
                /* setting the calendar resets the RTC prescaler and clears the alarm:
                   re-arm the record interval and restart the count from the new time */
                rtc_set_interval_min(MyEMBcfg.RecIntervalMin);
                recorder_restart_interval();
            }
            cfg_dirty = 0U;
            break;
        }

        default:
            break;
    }

    // ��װmodbusӦ��֡
    sbufin[0] = MyADD;
    sbufin[1] = 0x10;
    sbufin[2] = 0x00;
    sbufin[5] = 0x02;
    sbufin[6] = 0x00;
    sbufin[7] = 0x00;

  		   crc.crc16_int = crc16_Modbus(sbufin, 6);
    sbufin[6] = crc.crc_byte[0];
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

//    RS485Rec_dis();
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
   // RS485Rec_en();
		if (cfg_dirty) { Parachgbit = 1; }
		
	
}


/**
 * @brief   ����д�루ԭ C51 Para_set��
 * @param   addoffset: Modbus �Ĵ�����ַ 34/36/38/40/42/44/46/52/86/88
 * @note    ԭ C51 �� unsigned char xdata * ���ֽ�ֱ��Ѱַ�ṹ�壬���ﻻ�� uint8_t *��
 *          �ֽ�ƫ��������˳����ȫ�հ᣻P_SW2 / xdata ���� 51 ר��д���Ѷ�����
 */
void Para_set(uint8_t addoffset)
{
    int16_t  ih, il;
    float    lnh, lnl;
    uint8_t *temP;
    float    jj;
    union
    {
        uint8_t  crc_byte[2];
        uint16_t crc16_int;
        int16_t  signedintv;
    }crc;

    crc.crc_byte[0] = sbufin[7];
    crc.crc_byte[1] = sbufin[8];

    switch(addoffset)
    {
        case 52:                                            /* Pedge_Num */
            temP = (uint8_t *)&MyEMBcfg.Pedge_Num;
            *(temP)     = sbufin[7];
            *(temP + 1) = sbufin[8];
            break;

        case 86:                                            /* WP ���� */
        case 88:
            temP = (uint8_t *)&MyEMBcfg.WPpara[0];
            *(temP + (addoffset - 86) * 2)     = sbufin[7];
            *(temP + (addoffset - 86) * 2 + 1) = sbufin[8];
            *(temP + (addoffset - 86) * 2 + 2) = sbufin[9];
            *(temP + (addoffset - 86) * 2 + 3) = sbufin[10];
            Mystate_Bit = 0;
            break;

        case 34:                                            /* ParaSET��4 ��������־�ֽ� */
            MyEMBcfg.MyPara_Bit[0] = sbufin[7];
            MyEMBcfg.MyPara_Bit[1] = sbufin[8];
            MyEMBcfg.MyPara_Bit[2] = sbufin[9];
            MyEMBcfg.MyPara_Bit[3] = sbufin[10];
            break;

        case 36:                                            /* RecInterval */
        {
            uint16_t v = (uint16_t)(((uint16_t)sbufin[7] << 8) | (uint16_t)sbufin[8]);
            if(v > RTC_INTERVAL_MIN_MAX) { v = RTC_INTERVAL_MIN_MAX; }
            MyEMBcfg.RecIntervalMin = v;
            rtc_set_interval_min(v);
            recorder_restart_interval();
        }
            break;

        case 40:                                            /* Tf0_cali���� 1 �ű궨�� */
            MyEMBcfg.t1_cali = crc.signedintv;
            MyEMBcfg.TRK_A   = ptdelta_v;                   /* �궨ʱ���¶�ֵ��ԭȫ������ */
            break;

        case 42:                                            /* Tf1_cali�����¶�б�� / �ؾ� */
            il  = MyEMBcfg.t1_cali;
            ih  = crc.signedintv;
            jj  = (float)ih - (float)il;
            MyEMBcfg.T_K = jj / (ptdelta_v - MyEMBcfg.TRK_A);
            MyEMBcfg.T_A = (int16_t)((float)ih - ptdelta_v * MyEMBcfg.T_K);
            break;

        case 44:                                            /* RH 0 �ű궨�� */
            MyEMBcfg.rh_cali = (int16_t)crc.crc16_int;
            MyEMBcfg.TRA_A   = logtst;                      /* �궨ʱ�� ln(RH) ֵ��ԭȫ������ */
            break;

        case 46:                                            /* RH 1 �ű궨�㣺��ʪ��б�� / �ؾ� */
            il  = MyEMBcfg.rh_cali;
            ih  = crc.signedintv;
            jj  = (float)ih - (float)il;
            lnh = logtst;
            lnl = MyEMBcfg.TRA_A;
            MyEMBcfg.RH_K = jj / (lnh - lnl);
            MyEMBcfg.RH_A = (int16_t)(ih - lnh * MyEMBcfg.RH_K);
            break;

        case 38:                                            /* �¶� / ¶�����ƫ�� */
            crc.crc_byte[0] = sbufin[9];
            crc.crc_byte[1] = sbufin[10];
            MyEMBcfg.T_off  = (int16_t)(crc.signedintv - (int16_t)(cntarray[1] - MyEMBcfg.T_off));
            MyEMBcfg.Tf_off = (int16_t)(crc.signedintv - (int16_t)(cntarray[2] - MyEMBcfg.Tf_off));
            break;

        default:
            break;
    }

    /* ---------------- ��Ӧ֡ ---------------- */
    sbufin[0] = 0;
    sbufin[1] = 0x10;
    sbufin[2] = 0x0;
    sbufin[3] = 0x0;
    sbufin[4] = 0x0;
    sbufin[5] = 0x2;
    sbufin[6] = 0x0;
    sbufin[7] = 0x0;

    crc.crc16_int = crc16_Modbus(sbufin, 6);
    sbufin[6] = crc.crc_byte[0];        /* CRC ���ֽ���ǰ���� receivecommand ��У�鷽ʽһ�� */
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

    RS485Rec_dis();
    Parachgbit = 1;
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
    RS485Rec_en();
}

/**
 * @brief   �¶� / ¶��ƫ��д�루ԭ C51 Toffset��
 */
void Toffset(void)
{
    union
    {
        uint8_t  crc_byte[2];
        uint16_t crc16_int;
        int16_t  signedintv;
    }crc;

    crc.crc_byte[0] = sbufin[7];
    crc.crc_byte[1] = sbufin[8];

    MyEMBcfg.T_off  = (int16_t)(crc.signedintv - (int16_t)cntarray[1] + MyEMBcfg.T_off);
    MyEMBcfg.Tf_off = (int16_t)(crc.signedintv - (int16_t)cntarray[2] + MyEMBcfg.Tf_off);

    sbufin[0] = 0;
    sbufin[1] = 0x10;
    sbufin[2] = 0x0;
    sbufin[3] = COM_WRADDRESS;
    sbufin[4] = 0x0;
    sbufin[5] = 0x1;
    sbufin[6] = 0x0;
    sbufin[7] = 0x0;

    cntarray[1] = (int16_t)crc.signedintv;

    crc.crc16_int = crc16_Modbus(sbufin, 6);
    sbufin[6] = crc.crc_byte[0];
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

    RS485Rec_dis();
    Parachgbit = 1;
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
    RS485Rec_en();
}

/**
 * @brief   ʪ��ƫ��д�루ԭ C51 RHoffset��
 */
void RHoffset(void)
{
    union
    {
        uint8_t  crc_byte[2];
        uint16_t crc16_int;
        int16_t  signedintv;
    }crc;

    crc.crc_byte[0] = sbufin[7];
    crc.crc_byte[1] = sbufin[8];

    MyEMBcfg.RH_off = (int16_t)(crc.signedintv - (int16_t)cntarray[0] + MyEMBcfg.RH_off);

    sbufin[0] = 0;
    sbufin[1] = 0x10;
    sbufin[2] = 0x0;
    sbufin[3] = COM_WRADDRESS;
    sbufin[4] = 0x0;
    sbufin[5] = 0x1;
    sbufin[6] = 0x0;
    sbufin[7] = 0x0;

    cntarray[0] = (int16_t)crc.signedintv;

    crc.crc16_int = crc16_Modbus(sbufin, 6);
    sbufin[6] = crc.crc_byte[0];
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

    RS485Rec_dis();
    Parachgbit = 1;
        proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
    RS485Rec_en();
}


/* ===================== History record on W25Q128 ===================== */

#define RECORD_INTERVAL_SEC   60u    /* one record per minute (test setting) */

/* rec_sec_cnt ���������Ƶ��ļ�ͷ�����͹��ĵ���Ҫ�ã� */

void recorder_init(void)
{
    uint8_t meta[RECORD_LEN];
    uint32_t max_rec;
    uint16_t i;

    w25q_init();
    g_rec_count = 0;

    /* The count is stored in rolling slots: one 16-byte block per record,
       256 slots inside sector 0, filled in ascending order. A blank slot
       (0xFF) means the end; the previous slot holds the newest count. */
    SHTERR |= 0x01;
    for(i = 0; i < RECORD_META_SLOTS; i++)
    {
        w25q_read((uint32_t)i * RECORD_LEN, meta, RECORD_LEN);
        if((meta[0] == 0xFF) && (meta[1] == 0xFF) &&
           (meta[2] == 0xFF) && (meta[3] == 0xFF))
        {
            break;
        }
        g_rec_count = ((uint32_t)meta[0] << 24) | ((uint32_t)meta[1] << 16) |
                      ((uint32_t)meta[2] << 8)  |  (uint32_t)meta[3];
        SHTERR &= ~0x01;
    }
    max_rec = RECORD_MAX_TOTAL;
    if(g_rec_count > max_rec) { g_rec_count = 0; }
/* g_rec_count=0 is a debug override: it would discard the count restored above */
    g_rec_next  = RECORD_BLOCK_BASE + (g_rec_count / RECORD_PER_BLOCK) * RECORD_BLOCK_BYTES
                  + (g_rec_count % RECORD_PER_BLOCK) * RECORD_LEN;
    g_rec_full  = 0;
    RECORD_BIT  = 0;
    rec_sec_cnt = 0;
}

/* Clear record count and restart from the first record slot.
 * Sector 0 holds config only (record count at 0..3); record data lives from
 * sector 1 (offset 0x1000) on, so erasing sector 0 never touches history. */
void recorder_reset(void)
{
    uint8_t zero[RECORD_LEN];
    uint8_t k;
    /* debug flag: SHTERR bit2 = 1 means sector erase FAILED (0 = OK) */
    SHTERR &= ~(0x02+0x04);
    if(w25q_erase_sector(0) != 0) { SHTERR |= 0x02; return; }
    if(w25q_is_empty(0, RECORD_LEN) == 0u) { SHTERR |= 0x04; return; }
    for(k = 0; k < RECORD_LEN; k++) { zero[k] = 0xFF; }
    zero[0] = 0; zero[1] = 0; zero[2] = 0; zero[3] = 0;
    w25q_write_record(0, zero, RECORD_LEN);

    g_rec_count = 0;
    g_rec_next  = RECORD_BLOCK_BASE;
    g_rec_full  = 0;
    rec_sec_cnt = 0;
    RECORD_BIT  = 0;
}

/* ��¼��ʱ������ģʽ��ÿ�� +1���͹���ģʽ��ÿ��˯�߻�������ʵ˯���������ӣ�
   ���� STOP �ڼ� TIM ͣ��Ҳ����Ѽ�¼��������� */
void recorder_add_seconds(uint32_t sec)
{
    uint16_t interval_min;
    uint32_t interval_sec;

    if(g_rec_full || (sec == 0u)) { return; }

    interval_min = MyEMBcfg.RecIntervalMin;
    if(interval_min > RTC_INTERVAL_MIN_MAX)
    {
        interval_min = RTC_INTERVAL_MIN_MAX;
    }
    if(interval_min == 0u)
    {
        rec_sec_cnt = 0;                       /* 0 = recording disabled */
        return;
    }

    interval_sec = (uint32_t)interval_min * 60u;
    rec_sec_cnt += sec;
    if(rec_sec_cnt >= interval_sec)
    {
        rec_sec_cnt = 0;
        RECORD_BIT  = 1;
    }
}

void recorder_tick_second(void)
{
    recorder_add_seconds(1u);
}

/* Called after the interval parameter changes: count from the new setting */
void recorder_restart_interval(void)
{
    rec_sec_cnt = 0;
}

void recorder_write_one(void)
{
    RTC_TimeTypeDef rt;
    RTC_DateTypeDef rd;
    uint8_t rec[RECORD_LEN];
    int16_t temp, hum;
    uint8_t k;
    uint8_t meta[RECORD_LEN];
    uint16_t slot;
    uint32_t blk, addr;

    if(g_rec_full) { return; }
    if(g_rec_count >= RECORD_MAX_TOTAL)
    {
        g_rec_full = 1;
        return;
    }

    /* ��ʽ��ַ����� = ����/15��������� = ����%15 */
    blk = (uint32_t)(g_rec_count / RECORD_PER_BLOCK);
    addr = RECORD_BLOCK_BASE + blk * RECORD_BLOCK_BYTES
           + (uint32_t)(g_rec_count % RECORD_PER_BLOCK) * RECORD_LEN;

    for(k = 0; k < RECORD_LEN; k++) { rec[k] = 0xFF; }

    temp = cntarray[1];   /* temperature x10, cntarray[1] */
    hum  = cntarray[0];   /* humidity    x10, cntarray[0] */
    rec[0] = (uint8_t)(temp >> 8);
    rec[1] = (uint8_t)(temp & 0xFF);
    rec[2] = (uint8_t)(hum >> 8);
    rec[3] = (uint8_t)(hum & 0xFF);

    if(rtc_get_calendar(&rt, &rd) != HAL_OK) { return; }

    /* RTC not set yet: skip, otherwise junk records with 2000-1-0 are stored */
    if((rd.Year < 20u) || (rd.Month < 1u) || (rd.Month > 12u) ||
       (rd.Date < 1u) || (rd.Date > 31u) || (rt.Hours > 23u) ||
       (rt.Minutes > 59u) || (rt.Seconds > 59u))
    {
        return;
    }

    /* sensor not converted yet: both channels zero, do not store */
    if((temp == 0) && (hum == 0)) { return; }

    rec[4]  = rd.Year;
    rec[5]  = rd.Month;
    rec[6]  = rd.Date;
    rec[7]  = rt.Hours;
    rec[8]  = rt.Minutes;
    rec[9]  = rt.Seconds;
    rec[10] = rd.WeekDay;

    /* NOR flash only clears bits. ������λ�� 4KB������ 16 �飻
       ����ֻ���¿�ĵ�һ����λ���жϣ��ұ��뱣֤����������д���Ŀ鲻������� */
    if((g_rec_count % RECORD_PER_BLOCK) == 0u)
    {
        if((blk % RECORD_SECTOR_BLOCKS) == 0u)
        {
            /* �����׿飺���������ɾ������� 15 ��ֱ�ӿ��� */
            if(w25q_erase_sector(addr) != 0u) { return; }
        }
        else if(w25q_is_empty(addr, RECORD_PER_BLOCK * RECORD_LEN) == 0u)
        {
            /* �쳣�����������̼�/�����жϣ��������������ᶪ��������д�Ŀ� */
            if(w25q_erase_sector(addr) != 0u) { return; }
        }
    }

    if(w25q_write_record(addr, rec, RECORD_LEN) != 0) { return; }

    g_rec_next  = addr + RECORD_LEN;
    g_rec_count += 1;
SHTERR1=g_rec_count;

    /* rolling count slot: slot index = count % 256, sector recycled on wrap */
    for(k = 0; k < RECORD_LEN; k++) { meta[k] = 0xFF; }
    meta[0] = (uint8_t)(g_rec_count >> 24);
    meta[1] = (uint8_t)(g_rec_count >> 16);
    meta[2] = (uint8_t)(g_rec_count >> 8);
    meta[3] = (uint8_t)(g_rec_count & 0xFF);
    slot = (uint16_t)(g_rec_count % RECORD_META_SLOTS);
    if(slot == 0u) { (void)w25q_erase_sector(0); }
    (void)w25q_write_record((uint32_t)slot * RECORD_LEN, meta, RECORD_LEN);
}

/* 按记录序号读取一条记录: temp/hum 为 ×10 定点; 成功返回 1 */
uint8_t recorder_read_idx(uint32_t idx, int16_t *temp, int16_t *hum, uint8_t *hh, uint8_t *mm)
{
    uint8_t rec[RECORD_LEN];
    uint32_t blk, addr;

    if(idx >= g_rec_count) { return 0u; }

    blk  = idx / RECORD_PER_BLOCK;
    addr = RECORD_BLOCK_BASE + blk * RECORD_BLOCK_BYTES
           + (idx % RECORD_PER_BLOCK) * RECORD_LEN;

    if(w25q_read(addr, rec, RECORD_LEN) != 0u) { return 0u; }

    *temp = (int16_t)(((uint16_t)rec[0] << 8) | rec[1]);
    *hum  = (int16_t)(((uint16_t)rec[2] << 8) | rec[3]);
    *hh   = rec[7];
    *mm   = rec[8];
    return 1u;
}

void ReadRecords(void)
{
    union
    {
        uint8_t  crc_byte[4];
        uint16_t crc16_int;
    } crc;
    uint32_t bus_addr, block, first, idx, addr;
    uint16_t count, n, i, j, off;

    bus_addr = ((uint32_t)sbufin[2] << 8) | sbufin[3];
    count    = ((uint16_t)sbufin[4] << 8) | sbufin[5];

    if(bus_addr < META_BASE_ADDR) { RS485Rec_en(); return; }

    if(count == 0) { count = 1; }
    if(count > RECORD_MAX_PER_FRAME) { count = RECORD_MAX_PER_FRAME; }

    n = 0;
    off = 3;

    if(bus_addr == META_BASE_ADDR)
    {
        /* 0x1000����¼����16 �ֽڣ�ǰ 4 �ֽڴ�ˣ����� 0xFF */
        n = 1;
        for(j = 0; j < RECORD_LEN; j++) { sbufin[off + j] = 0xFF; }
        sbufin[off + 0] = (uint8_t)(g_rec_count >> 24);
        sbufin[off + 1] = (uint8_t)(g_rec_count >> 16);
        sbufin[off + 2] = (uint8_t)(g_rec_count >> 8);
        sbufin[off + 3] = (uint8_t)(g_rec_count & 0xFF);
        off += RECORD_LEN;
    }
    else if(bus_addr < RECORD_BLOCK_BASE)
    {
        /* 0x1001~0x1FFF Ԥ������������������ 0xFF */
        n = count;
        for(i = 0; i < n; i++)
        {
            for(j = 0; j < RECORD_LEN; j++) { sbufin[off + j] = 0xFF; }
            off += RECORD_LEN;
        }
    }
    else
    {
        /* 0x2000 + ��ţ��̶������ϴ�������������/δд���Ĳ�λ�� 0xFF ���� */
        block = bus_addr - RECORD_BLOCK_BASE;
        if(block >= RECORD_BLOCK_MAX) { RS485Rec_en(); return; }

        n     = count;
        first = block * RECORD_PER_BLOCK;

        for(i = 0; i < n; i++)
        {
            idx = first + i;
            if(idx < g_rec_count)
            {
                addr = RECORD_BLOCK_BASE + block * RECORD_BLOCK_BYTES
                       + (uint32_t)i * RECORD_LEN;
                w25q_read(addr, &sbufin[off], RECORD_LEN);
            }
            else
            {
                for(j = 0; j < RECORD_LEN; j++) { sbufin[off + j] = 0xFF; }
            }
            off += RECORD_LEN;
        }
    }

    sbufin[0] = MyADD;
    sbufin[1] = 0x03;
    sbufin[2] = (uint8_t)(n * RECORD_LEN);

    crc.crc16_int = crc16_Modbus(sbufin, 3 + sbufin[2]);
    sbufin[3 + sbufin[2]] = crc.crc_byte[0];
    sbufin[4 + sbufin[2]] = crc.crc_byte[1];
    txdnumModbus = 5 + sbufin[2];

    proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
}

/* 0x10 write to bus address 0x1000: set record count to 0 and restart.
 * Accepts data S6..S9 (no byte count) or S7..S10 (S6 = 0x04 byte count). */
void RecorderResetCmd(void)
{
    union
    {
        uint8_t  crc_byte[2];
        uint16_t crc16_int;
    } crc;

    recorder_reset();
		
    sbufin[0] = MyADD;
    sbufin[1] = 0x10;
    sbufin[2] = (uint8_t)(META_BASE_ADDR >> 8);
    sbufin[3] = (uint8_t)(META_BASE_ADDR & 0xFF);
    sbufin[4] = 0x00;
    sbufin[5] = 0x04;

    crc.crc16_int = crc16_Modbus(sbufin, 6);
    sbufin[6] = crc.crc_byte[0];
    sbufin[7] = crc.crc_byte[1];
    txdnumModbus = 8;

    proto_reply(sbufin, txdnumModbus);         /* �ذ�ֻ����������Դ�ڣ�UART / USB CDC�� */
}
