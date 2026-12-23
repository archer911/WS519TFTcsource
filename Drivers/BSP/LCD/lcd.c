/**
 ****************************************************************************************************
 * @file        lcd.c
 * @brief       原 HT1621/HT1633 段码 LCD 驱动已替换为 ST7789 TFT (见 BSP/TFT)。
 *
 * 本文件仅保留旧固件各模块 (按键 / 定时中断 / Modbus) 仍在引用的显示状态标志位,
 * 所有段码扫描 / RAM 刷写 / 位拨时序函数均改为空实现, 不再驱动 PB10/PB11/PB12
 * (这三个口已改作 TFT 的 T_CS / T_DC / T_RST)。
 *
 * 旧版段码驱动源码备份: backup_tft_20261201/LCD/lcd_legacy.c.bak
 ****************************************************************************************************
 */

#include "./BSP/LCD/lcd.h"

/* ==================== 跨模块共享的显示状态标志 ==================== */
uint8_t  Segshow_v[48]    = {0};   /* 显示缓冲 (保留, 段码方案已弃用) */
uint8_t  setKeySatus      = 0;     /* 菜单 / 翻面状态 */
int16_t  SignedDisp       = 0;
uint8_t  Dispshowbit      = 0;     /* 显示刷新请求位 */
uint8_t  NormalShow_seq   = 0;
uint8_t  Blinkonbit       = 0;
uint8_t  BlinkIntbit      = 0;
uint8_t  ValueRefeshbit   = 0;
uint8_t  RHunit           = 0;
uint8_t  hhmmblinkbit     = 0;

uint8_t  KeyFlag1         = 0;     /* 按键按下标志 */
uint8_t  Keychgbit        = 0;     /* 数值变化标志 */
uint8_t  T_UnitDisp       = 0;
uint8_t  RH_UnitDisp      = 0;

/* ==================== 空实现占位 (段码时序已移除) ==================== */

void Delay(void)                 { }
void Start_spi(void)            { }
void SendBit(uint8_t dat, uint8_t bitcnt)  { (void)dat; (void)bitcnt; }
void SendByte(uint8_t dat)      { (void)dat; }
void SENDCOMA(uint8_t com)       { (void)com; }
void SENDCOMB(uint8_t adr)      { (void)adr; }

void lcd_sleep_enter(void)       { }
void lcd_sleep_exit(void)        { }

void DISP_ALL(void)              { }
void HT1633RAM_update(void)      { }
void ALL_Cliear(void)            { }
void dispshow(void)              { }
void Disprefresh(void)           { }

void TempDisp(int Value)         { (void)Value; }
void HumidityDisp(int Value)     { (void)Value; }
void ADD_Disp(int Value)         { (void)Value; }
void BPST_Disp(int Value)         { (void)Value; }
void YEAR_Disp(int Value)         { (void)Value; }
void MM_Disp(int Value)          { (void)Value; }
void timesegupdate(void)         { }

void UsbIconDisp(uint8_t on)     { (void)on; }

/* 兼容旧声明: 段码 LCD 初始化由 TFT 界面 tft_ui_init() 取代 */
void lcd_init(void)              { }
