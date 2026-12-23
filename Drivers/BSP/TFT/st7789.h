/**
 ****************************************************************************************************
 * @file        st7789.h
 * @brief       ST7789 TFT 驱动 (软件模拟 SPI, GPIO 任意引脚) - WS519LB 温湿度记录仪
 *
 * 面板: 2.40" IPS, 320 x 240 横屏, RGB565, 4 线 SPI
 *
 * ---------------- 实际管脚对应 (按 WS519LB 实板 T_* 网名) ----------------
 *   T_BL   PB10  (GPIO 推挽输出, 背光; 高电平点亮)
 *   T_CS   PB11  (GPIO 推挽输出, 片选, 低有效)
 *   T_DC   PB12  (GPIO 推挽输出, 数据/命令: 0=命令 1=数据)
 *   T_RST  PB13  (GPIO 推挽输出, 复位, 低有效)
 *   T_SDA  PB14  (MOSI, MCU -> 屏 数据, 软件模拟)
 *   T_SCL  PB15  (SCK, 时钟, 软件模拟)
 *
 * 说明: 本方案 SPI 走软件位模拟 (GPIO 翻转), 不占用 SPI2 硬件复用,
 *       因此引脚可任意分配; 若实测时钟/数据接反, 只需交换下面 CLK/MOSI 两个 PIN 宏。
 ****************************************************************************************************
 */

#ifndef __ST7789_H
#define __ST7789_H

#include "stm32f1xx_hal.h"

/* ---------------- 分辨率 (横屏 320 x 240) ---------------- */
#define TFT_W               320
#define TFT_H               240

/* ---------------- 控制引脚 ---------------- */
#define TFT_BL_PORT         GPIOB
#define TFT_BL_PIN          GPIO_PIN_10
#define TFT_CS_PORT         GPIOB
#define TFT_CS_PIN          GPIO_PIN_11
#define TFT_DC_PORT         GPIOB
#define TFT_DC_PIN          GPIO_PIN_12
#define TFT_RST_PORT        GPIOB
#define TFT_RST_PIN         GPIO_PIN_13

/* ---------------- 模拟 SPI 通信引脚 ---------------- */
#define TFT_CLK_PORT        GPIOB
#define TFT_CLK_PIN         GPIO_PIN_15      /* T_SCL = 时钟 SCK  */
#define TFT_MOSI_PORT       GPIOB
#define TFT_MOSI_PIN        GPIO_PIN_14      /* T_SDA = 数据 MOSI */

/* ---------------- RGB565 颜色 ---------------- */
#define TFT_BLACK           0x0000
#define TFT_WHITE           0xFFFF
#define TFT_RED             0xF800
#define TFT_GREEN           0x07E0
#define TFT_BLUE            0x001F
#define TFT_YELLOW          0xFFE0
#define TFT_GRAY            0x8410

/* 主题配色 (与 UI 效果图一致, 已按 RGB565 换算) */
#define COLOR_BG             0x10C4   /* 深底 #101B26 */
#define COLOR_BAND          0x1105   /* 顶/底条 #16222F */
#define COLOR_DIVIDER       0x29C9
#define COLOR_TEMP          0xFC49   /* 温度橙 #FF8A4C */
#define COLOR_RH            0x4E3E   /* 湿度青 #4DC4F2 */
#define COLOR_BT            0x4D1F   /* 蓝牙蓝 #4DA3FF */
#define COLOR_BATT         0x3EB3   /* 电量绿 #3ED598 */
#define COLOR_TIME          0xEF9F   /* 时间白 #EAF1F8 */
#define COLOR_DATE          0x7C95   /* 日期灰蓝 #7E93A8 */
#define COLOR_FOOTER        0x6BF1   /* 底部灰 #6B7C8C */

/* ---------------- 基础接口 ---------------- */
void     tft_init(void);
void     tft_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1);
void     tft_fill(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color);
void     tft_clear(uint16_t color);
void     tft_draw_pixel(uint16_t x, uint16_t y, uint16_t color);

/* ASCII 5x7 字库: scale=1 为 5x7, 放大后每像素 scale x scale */
void     tft_ascii_char(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t scale);
void     tft_ascii_string(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale);
uint16_t tft_ascii_width(const char *s, uint8_t scale);

/* 24x36 原生大字库: 0-9 . : - (行主序, 每行 3 字节, bit7 左) */
#define BIG_W               24U
#define BIG_H               36U
void     tft_dig_char(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg);
void     tft_dig_string(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg);
uint16_t tft_dig_width(const char *s);
/* 带比例放大的数字接口 (scale 预留, 当前按原生 24x36 渲染) */
void     tft_dig_char_s(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, uint8_t scale);
void     tft_dig_string_s(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg, uint8_t scale);
uint16_t tft_dig_width_s(const char *s, uint8_t scale);
uint16_t tft_dig_advance(char ch);

/* 16x16 中文字库 (GB2312 内码, 见 tft_font_cn.h) */
void     tft_cn_char(uint16_t x, uint16_t y, uint16_t code, uint16_t fg, uint16_t bg, uint8_t scale);

/* 背光 / 睡眠 */
void     tft_backlight(uint8_t on);
void     tft_display(uint8_t on);
void     tft_sleep_in(void);
void     tft_sleep_out(void);

#endif
