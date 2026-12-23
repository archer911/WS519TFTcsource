/**
 ****************************************************************************************************
 * @file        key.c
 * @brief       按键扫描: PB0=KEY1(SET), PB1=KEY2(INC), PB2=KEY3(DEC)
 *              TIM4 1ms 中断调用 key_scan()
 ****************************************************************************************************
 */
#include "key.h"
#include "./BSP/LCD/lcd.h"
#include "./BSP/modbus/modbus.h"

/* 按键内部状态 */
static uint16_t Keypresstime = 0;
static uint16_t KeyDelay     = 0;
static uint16_t keyspeed     = KeyspeedDelay;
static uint8_t  PreKey       = Keyno;
static uint8_t  keyshift     = Keyno;

/* 菜单总数: 0=正常, 1=地址, 2=记录间隔  , 3=TC, 4=HP, 5=T单位, 6=RH单位 */
#define MenuNum          2//   6

/* Trefresh/RHrefresh: 触发显示刷新的位掩码 */
#define Trefresh            0x01
#define RHrefresh           0x02

extern uint8_t  Parachgbit;
extern uint8_t  ValueRefeshbit;
extern uint8_t  Mystate_Bit;

/* 注意: PB0/PB1 已分配给 CST836U 触摸 I2C (SCL/SDA), 不再扫描物理按键;
 *       仅保留 KEY3 = PB2 (DEC)。KEY1/KEY2 相关宏保留, 只读 PB2。 */
void key_init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin  = KEY3_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(KEY_GPIO_PORT, &gpio);
}

/**
 * @brief  读当前按键组合 (仅 KEY3=PB2)
 */
static uint8_t key_read(void)
{
    uint8_t k3 = HAL_GPIO_ReadPin(KEY_GPIO_PORT, KEY3_PIN);

    if(k3 == GPIO_PIN_RESET)                                return Keydown;
    return Keyno;
}

/**
 * @brief  按键动作处理 (原 STC8H KeyDeal)
 */
void KeyDeal(void)
{
    KeyDelay++;
    Keypresstime = 0;

    if(KeyDelay < keyspeed) return;
    if(PreKey == Keyset) return;

    KeyFlag1 = 1;
    KeyDelay = 0;

    if(PreKey != keyshift)
    {
        PreKey = keyshift;
        Parachgbit = 1;
    }
    else
    {
        if((keyshift != Keyset) && (keyshift != Keyupdown))
        {
            keyspeed -= KeyspeedInt;
            if(keyspeed < KeyspeedMin) keyspeed = KeyspeedMin;
        }
    }

    if(keyshift == Keyset)
    {
        setKeySatus++;
        if(setKeySatus > MenuNum)
        {
            setKeySatus = 0;
            ValueRefeshbit |= (Trefresh + RHrefresh);
            Mystate_Bit = 0;
        }
        Keychgbit = 1;
    }
    else if(keyshift == Keyupdown)
    {
        /* 原代码注释掉了, 暂不处理 */
    }
    else if(keyshift == Keyup)
    {
        switch(setKeySatus)
        {
            case 1:
                MyEMBcfg.My485ADD[0]++;
                if(MyEMBcfg.My485ADD[0] == 0) MyEMBcfg.My485ADD[0] = 1;
                break;
            case 2:
                if(MyEMBcfg.RecIntervalMin < 1440) MyEMBcfg.RecIntervalMin++;
                else MyEMBcfg.RecIntervalMin = 0;      /* 1440 -> 0 (off) */
                break;
            case 5:
                MyEMBcfg.T_unit++;
                if(MyEMBcfg.T_unit > 1) MyEMBcfg.T_unit = 1;
                MyEMBcfg.MyPara_Bit[1] &= 0xFD;
                MyEMBcfg.MyPara_Bit[1] |= (MyEMBcfg.T_unit << 1);
                break;
            case 6:
                MyEMBcfg.RH_unit++;
                if(MyEMBcfg.RH_unit > 2) MyEMBcfg.RH_unit = 0;
                MyEMBcfg.MyPara_Bit[1] &= 0xF3;
                if(MyEMBcfg.RH_unit == 1)
                    MyEMBcfg.MyPara_Bit[1] |= 0x04;
                else if(MyEMBcfg.RH_unit == 2)
                    MyEMBcfg.MyPara_Bit[1] |= 0x08;
                break;
            case 3:
            case 4:
                if((MyEMBcfg.WPpara[setKeySatus-2] < -99) || (KeyDelay == KeyspeedInt))
                    MyEMBcfg.WPpara[setKeySatus-2] += 10;
                else
                    MyEMBcfg.WPpara[setKeySatus-2]++;
                if(MyEMBcfg.WPpara[setKeySatus-2] > 999)
                    MyEMBcfg.WPpara[setKeySatus-2] = 999;
                break;
            default:
                break;
        }
        Parachgbit = 1;
        Keychgbit  = 1;
    }
    else if(keyshift == Keydown)
    {
        switch(setKeySatus)
        {
            case 1:
                MyEMBcfg.My485ADD[0]--;
                if(MyEMBcfg.My485ADD[0] == 0) MyEMBcfg.My485ADD[0] = 1;
                break;
            case 2:
                if(MyEMBcfg.RecIntervalMin > 0) MyEMBcfg.RecIntervalMin--;
                break;
            case 3:
            case 4:
                if((MyEMBcfg.WPpara[setKeySatus-2] < -99) || (KeyDelay == KeyspeedInt))
                    MyEMBcfg.WPpara[setKeySatus-2] -= 10;
                else
                    MyEMBcfg.WPpara[setKeySatus-2]--;
                if(MyEMBcfg.WPpara[setKeySatus-2] < -999)
                    MyEMBcfg.WPpara[setKeySatus-2] = -999;
                break;
            case 5:
                MyEMBcfg.T_unit--;
                if((int8_t)MyEMBcfg.T_unit < 0) MyEMBcfg.T_unit = 0;
                MyEMBcfg.MyPara_Bit[1] &= 0xFD;
                MyEMBcfg.MyPara_Bit[1] |= (MyEMBcfg.T_unit << 1);
                break;
            case 6:
                MyEMBcfg.RH_unit--;
                if((int8_t)MyEMBcfg.RH_unit < 0) MyEMBcfg.RH_unit = 0;
                MyEMBcfg.MyPara_Bit[1] &= 0xF3;
                if(MyEMBcfg.RH_unit == 1)
                    MyEMBcfg.MyPara_Bit[1] |= 0x04;
                else if(MyEMBcfg.RH_unit == 2)
                    MyEMBcfg.MyPara_Bit[1] |= 0x08;
                break;
            default:
                break;
        }
        Parachgbit = 1;
        Keychgbit  = 1;
    }
}

/**
 * @brief  按键扫描, TIM4 1ms 中断里调用
 */
void key_scan(void)
{
    if(Keypresstime > ResumNormal)
    {
        if(setKeySatus > 0)
        {
            setKeySatus = 0;
            ValueRefeshbit |= (Trefresh + RHrefresh);
            Parachgbit = 1;
            PreKey = Keyno;
        }
    }
    else
    {
        Keypresstime++;
    }

    keyshift = key_read();

    if(keyshift != Keyno)
    {
        BlinkIntbit = 0;
        KeyDeal();
    }
    else
    {
        keyspeed = KeyspeedDelay;
        PreKey   = Keyno;
        KeyFlag1 = 0;
    }
}
