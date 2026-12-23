/**
 ****************************************************************************************************
 * @file        lcd.h
 * @version     V1.0
 * @date        2026-11-07
 * @brief       HT1621/HT1633 ���� LCD ������STM32F103C8T6 �棩
 *              �� STC8H1K17(C51) �汾��ֲ�����߱����
 *              HT_CS = PB10   HT_WR = PB11   HT_DATA = PB12
 ****************************************************************************************************
 */

#ifndef _LCD_H
#define _LCD_H

#include "./SYSTEM/sys/sys.h"

/* ==================== ���Ŷ��壨����ֻ����� ==================== */
#define HT_CS_PIN           GPIO_PIN_10         /* PB10 - CS   Ƭѡ  */
#define HT_WR_PIN           GPIO_PIN_11         /* PB11 - WR   ʱ��  */
#define HT_DATA_PIN         GPIO_PIN_12         /* PB12 - DATA ����  */
#define HT_PORT             GPIOB
#define HT_CLK_ENABLE()     do{ __HAL_RCC_GPIOB_CLK_ENABLE(); }while(0)

/* ����ԭ C51 ��ĺ�����ԭ����д P3|=HT_WR �ȣ� */
#define HT_CS               HT_CS_PIN
#define HT_WR               HT_WR_PIN
#define HT_DATA             HT_DATA_PIN

/* λ������BSRR ��һ / BRR ���㣬����ָ�72MHz ���޶��ⶶ�� */
#define HT_CS_H()           do{ HT_PORT->BSRR = HT_CS;   }while(0)
#define HT_CS_L()           do{ HT_PORT->BRR  = HT_CS;   }while(0)
#define HT_WR_H()           do{ HT_PORT->BSRR = HT_WR;   }while(0)
#define HT_WR_L()           do{ HT_PORT->BRR  = HT_WR;   }while(0)
#define HT_DATA_H()         do{ HT_PORT->BSRR = HT_DATA; }while(0)
#define HT_DATA_L()         do{ HT_PORT->BRR  = HT_DATA; }while(0)

/* λ��ʱѭ��������
 * ԭ C51 �� i=50 �Ŀ�ѭ����72MHz ��һ��ѭ��Լ 0.2us��30 ��Լ 4~5us��
 * Զ���� HT1621 Ҫ��� 200ns ��С������������Ҳ�����׶�λ��
 * �����߳������Ŵ󣬿����� 60�� */
#define HT_DLY_CNT          30

/* ==================== HT1621 �����֣���ԭ����һ�£� ==================== */
#define XTAL32              0x28        /* ʹ���ⲿ 32K ����     */
#define RC256               0x30        /* ʹ���ڲ� 256K RC �� */
#define SYSEN               0x02        /* ���񵴷�����        */
#define LCDON               0x06        /* �� LCD              */
#define SYSDIS              0x00        /* �ر��񵴷�����        */
#define LCDOFF              0x04        /* ��ʾ�ر�              */
#define TONE4               0x80        /* BZ ���Ƶ�� 4K        */
#define TONEON              0x12        /* �� BZ ���          */
#define TONEOFF             0x10        /* �ر� BZ ���          */
#define CLRWDT              0x1C        /* �� WDT                */
#define F1                  0x40        /* WDT 4 �����          */
#define IRQEN               0x10        /* IRQ �����ֹ          */
#define IRQDIS              0x00        /* IRQ �������          */
#define WDTEN               0x0E        /* �� WDT              */
#define WDTDIS              0x0A        /* �ر� WDT              */
#define TIMERDIS            0x08        /* �ر�ʱ�����          */

#define BIAS                0x50        /* 1/3 ƫѹ + 4 ��������1/2 ƫѹ�� 0x52�� */

/* ==================== ����λ���壨ԭ���հᣬ������Ķ��� ==================== */
#define X1                  0x80        /* SEG0 COM1, addr46 bit7 */
#define X2                  0x20        /* SEG0 COM3, addr46 bit5 */
#define X3                  0x10         /* >>>   */
#define X4                  0x80        /* SEG0 COM5, addr47 bit7 */
#define X5                  0x20        /* SEG0 COM7, addr47 bit5 */
#define PH                  0x10        /* PH    */
#define PT                  0x10        /* PT    */

#define S1                  0x40
#define S2                  0x20
#define S3                  0x10

#define D1                  0x10
#define D2                  0x10
#define D3                  0x10    /* week   */
#define D4                  0x10
#define D5                  0x10

#define S4                  0x10
#define S5                  0x10
#define S6                  0x80
#define S7                  0x40
#define S8                  0x20

#define X6                  0x40
#define X7                  0x40
#define X8                  0x10        /* SEG0 COM8, addr47 bit4: long line, not an icon */
 
#define Lcd_offvalue  (9999)  
#define LCD_OFF_IN 0x01
/* MyEMBcfg.MyPara_Bit[1] ��Ļ���/���ϱ�־λ����ԭ�����壩 */
#define  LCD_Menu (2000)  

	 #define WDTU  (0x2)   				   
   #define DREWU  (0x1)
    #define RHU  (0x0)
	    #define Fdeg  (0x2)
			

/* ʪ�ȵ�λ��0 = %RH������ = ¶�� */


/* ˢ�±�־λ */
#define Trefresh            0x01
#define RHrefresh           0x02
extern uint8_t  g_batt_pct;    /* battery level 0~100 % */
extern uint8_t  usb_online;    /* battery level 0~9  */


/* ==================== ȫ�ֱ����������� lcd.c�� ==================== */
extern uint8_t  Segshow_v[48];          /* ��ʾ���棺48 �� �� 4 λ */
extern uint8_t  setKeySatus;            /* ����/�˵�״̬           */
extern int16_t  SignedDisp;             /* ���Ż��棨ԭ��������  */
extern uint8_t  Dispshowbit;            /* ��ʾˢ������            */
extern uint8_t  NormalShow_seq;         /* ������ʾ��ѯ���        */
extern uint8_t  Blinkonbit;
extern uint8_t  BlinkIntbit;
extern uint8_t  ValueRefeshbit;
extern uint8_t  RHunit;
extern uint8_t  hhmmblinkbit;

/* ���� / ��λ��ʾ��أ�ԭ C51 ȫ�ֱ����� */
extern uint8_t  KeyFlag1;               /* �м����±�־������ɨ��ģ����λ��      */
extern uint8_t  Keychgbit;              /* ��ֵ�ѱ仯��־                        */
extern uint8_t  T_UnitDisp;             /* �¶ȵ�λ��ʾֵ��ԭ MyEMBcfg.T_unit��  */
extern uint8_t  RH_UnitDisp;            /* ʪ�ȵ�λ��ʾֵ��ԭ MyEMBcfg.RH_unit�� */

/* ==================== ������������ Flash�� ==================== */
extern const uint8_t digit_L[10];       /* ���� �� 4 λ */
extern const uint8_t digit_H[10];       /* ���� �� 4 λ */
extern const uint8_t digit_sL[10];      /* С�� �� 4 λ */
extern const uint8_t digit_sH[10];      /* С�� �� 4 λ */
extern const uint8_t Menu_seg_L[6][3];
extern const uint8_t Menu_seg_H[6][3];
extern const uint8_t charseg[6][3];
extern const uint16_t BaudrateArr[4];

/* ==================== �ӿں��� ==================== */
void lcd_init(void);                    /* GPIO + HT1621 ��ʼ�������� */
void Delay(void);                       /* λ��ʱ                     */
void Start_spi(void);                   /* ��ʼʱ��                   */
void SendBit(uint8_t dat, uint8_t bitcnt);
void SendByte(uint8_t dat);
/* 1 = �� STOP ǰ�� HT1622 �� SYS DIS���� RC ��������ʾ�����RAM �������������� SYS EN��
   ���ڵ�ش���ʱ��Ҫ������ڣ��������������ָ���Ĭ�� 0 = ��һֱ���� */
#define LCD_OFF_IN_SLEEP    0

void SENDCOMA(uint8_t com);             /* �����ID=100��           */
void SENDCOMB(uint8_t adr);
void lcd_sleep_enter(void);             /* ������LCD OFF + SYS DIS */
void lcd_sleep_exit(void);              /* ���ѣ�SYS EN + LCD ON */             /* ��д RAM ���� + ��ַ��ID=101�� */
void DISP_ALL(void);                    /* ���񵴡�����ʾ���� RAM     */
void HT1633RAM_update(void);            /* ����ˢ��                   */
void dispshow(void);                    /* ����ģʽ��ˢ����ʪ��       */
void Disprefresh(void);                 /* ��ʾ���ȣ����� / �����˵� / ��˸ */
void TempDisp(int Value);               /* �¶���ʾ�����˵����룩     */
void HumidityDisp(int Value);           /* ʪ����ʾ                   */
void ADD_Disp(int Value);               /* 485 ��ַ��ʾ               */
void BPST_Disp(int Value);              /* ��������ʾ                 */
void YEAR_Disp(int Value);              /* ��/ʱ����ʾ��������        */
void MM_Disp(int Value);                /* ��/ʱ/��/����ʾ��������    */
void timesegupdate(void);               /* ��ַ + ������һ��ˢ��      */
void ALL_Cliear(void);                  /* �建��                     */

#endif
