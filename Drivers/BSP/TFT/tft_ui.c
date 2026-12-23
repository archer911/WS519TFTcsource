/**
 ****************************************************************************************************
 * @file        tft_ui.c
 * @brief       WS519LB 320x240 深色主题界面实现
 ****************************************************************************************************
 */

#include "tft_ui.h"
#include "st7789.h"
#include "./BSP/modbus/modbus.h"
#include "./BSP/ADC/adc.h"
#include "./BSP/RTC/RTC.h"
#include "./BSP/BTPWR/bt_power.h"
#include "./BSP/TOUCH/cst836u.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* ==================== 界面布局常量 ==================== */
#define TOP_BAR_H       34U
#define MID_BOTTOM_Y    158U
#define FOOTER_TOP_Y    216U
#define HALF_DIV_X      159U
#define VAL_Y           70U    /* 温湿度大数字顶边 */
#define UNIT_Y          122U   /* 温湿度单位行顶边 (下移) */

/* 蓝牙连接状态标志 (供 BLE / 通信模块写入) */
uint8_t g_bt_connected = 0;

/* 各区域上一次渲染内容缓存: 内容未变化则跳过该区域擦除/重绘, 避免整屏闪烁 */
static char    s_last_temp[8]   = {0};
static char    s_last_rh[8]     = {0};
static char    s_last_dt[32]    = {0};
static char    s_last_footer[64]= {0};
static uint16_t s_last_batt     = 0xFFFF;
static uint8_t  s_last_usb      = 0xFF;
static uint8_t  s_last_bt       = 0xFF;
static uint8_t  s_screen_on     = 1;    /* 1=亮屏, 0=息屏(面板 SLPIN) */

typedef enum { UI_MAIN = 0, UI_CONFIG = 1, UI_CURVE = 2 } ui_screen_t;
static ui_screen_t s_nav       = UI_MAIN;
static uint32_t   s_cfg_tick   = 0;    /* 配置界面最后操作时刻 */
#define CFG_IDLE_MS             60000U  /* 配置界面 1 分钟无操作退回主界面 */

static void enter_main(void);
static void enter_config(void);
static void enter_curve(void);

/* 温湿度大数字倍率 (预留, 当前按原生 24×36 渲染) */
#define DIG_BIG_SCALE   1U

/* ==================== 中文内码 ==================== */
#define CN_XING     0x661F
#define CN_QI       0x671F
#define CN_RI       0x65E5
#define CN_YI       0x4E00
#define CN_ER       0x4E8C
#define CN_SAN      0x4E09
#define CN_SI       0x56DB
#define CN_WU       0x4E94
#define CN_LIU      0x516D
#define CN_YI2      0x5DF2   /* 已 */
#define CN_WEI      0x672A   /* 未 */
#define CN_LIAN     0x8FDE   /* 连 */
#define CN_JIE      0x63A5   /* 接 */
#define CN_LAN      0x84DD   /* 蓝 */
#define CN_YA       0x7259   /* 牙 */
#define CN_PING     0x5C4F   /* 屏 */
#define CN_MU       0x5E55   /* 幕 */
#define CN_DI       0x5730   /* 地 */
#define CN_ZHI      0x5740   /* 址 */
#define CN_JIAN     0x95F4   /* 间 */
#define CN_GE       0x9694   /* 隔 */
#define CN_GONG     0x529F   /* 功 */
#define CN_NENG     0x80FD   /* 能 */
#define CN_PEI      0x914D   /* 配 */
#define CN_ZHI2     0x7F6E   /* 置 */
#define CN_FEN      0x5206   /* 分 */

extern void CfgSavecheck(void);   /* 配置整体写 Flash 并回读重载 (main.c) */

/* WeekDay: 0=周日 1=周一 ... 6=周六 (.NET DayOfWeek 约定, 与 RTC.c 一致) */
static const uint16_t s_week_day[7] =
{
    CN_RI, CN_YI, CN_ER, CN_SAN, CN_SI, CN_WU, CN_LIU
};

/* ==================== 基础绘图辅助 ==================== */
static void ui_line(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1, uint16_t color)
{
    int dx = abs((int)x1 - (int)x0);
    int dy = abs((int)y1 - (int)y0);
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx - dy;
    int x = x0, y = y0;

    while (1)
    {
        tft_draw_pixel((uint16_t)x, (uint16_t)y, color);
        if (x == (int)x1 && y == (int)y1) { break; }
        int e2 = 2 * err;
        if (e2 > -dy) { err -= dy; x += sx; }
        if (e2 <  dx) { err += dx; y += sy; }
    }
}

/* 小圆圈 (温度单位的 °) */
static void ui_degree(uint16_t x, uint16_t y, uint16_t color)
{
    tft_draw_pixel(x + 1, y,     color);
    tft_draw_pixel(x,     y + 1, color);
    tft_draw_pixel(x + 2, y + 1, color);
    tft_draw_pixel(x + 1, y + 2, color);
}

/* 圆角矩形填充: r 圆角半径, bg 为四角抠除处的底色 */
static void ui_round_rect(uint16_t x, uint16_t y, uint16_t w, uint16_t h,
                          uint16_t r, uint16_t fill, uint16_t bg)
{
    uint16_t i, j;
    tft_fill(x, y, (uint16_t)(x + w - 1U), (uint16_t)(y + h - 1U), fill);
    if(r > 0U && w > r && h > r)
    {
        for(j = 0U; j < r; j++)
        {
            for(i = 0U; i < r; i++)
            {
                int16_t dx = (int16_t)(r - 1U - i);
                int16_t dy = (int16_t)(r - 1U - j);
                if(dx * dx + dy * dy > (int16_t)(r * r))
                {
                    tft_draw_pixel(x + i,            y + j,            bg);
                    tft_draw_pixel(x + w - 1U - i,   y + j,            bg);
                    tft_draw_pixel(x + i,            y + h - 1U - j,    bg);
                    tft_draw_pixel(x + w - 1U - i,   y + h - 1U - j,    bg);
                }
            }
        }
    }
}

/* 蓝牙图标 (简化蓝牙符), cx,cy 为中心, s 为半高 */
static void ui_bt_icon(uint16_t cx, uint16_t cy, uint16_t color)
{
    ui_line(cx,       cy - 7, cx,       cy + 7, color);   /* 中竖线 */
    ui_line(cx,       cy - 7, cx + 5,   cy - 2, color);
    ui_line(cx,       cy - 7, cx - 5,    cy - 2, color);
    ui_line(cx,       cy + 7, cx + 5,   cy + 2, color);
    ui_line(cx,       cy + 7, cx - 5,    cy + 2, color);
    ui_line(cx - 5,   cy - 2, cx + 5,    cy + 2, color);
    ui_line(cx + 5,   cy - 2, cx - 5,    cy + 2, color);
}

/* ==================== 数值格式化 ====================
 * 把 ×10 的定点值格式化为 "26.4" / "-5.2", out 缓冲 >= 8 字节
 */
static void fmt_x10(int16_t v, char *out)
{
    uint8_t i = 0;
    uint16_t mag;
    int16_t  int_part;

    if (v < 0) { out[i++] = '-'; mag = (uint16_t)(-v); }
    else       { mag = (uint16_t)v; }

    int_part = mag / 10U;

    if (int_part >= 100) { out[i++] = (char)('0' + (int_part / 100) % 10); }
    if (int_part >= 10)  { out[i++] = (char)('0' + (int_part / 10)  % 10); }
    out[i++] = (char)('0' + (int_part % 10));
    out[i++] = '.';
    out[i++] = (char)('0' + (mag % 10U));
    out[i] = '\0';
}

static uint16_t batt_percent(void)
{
    uint16_t pct = g_batt_pct;
    if (pct > 100U) { pct = 100U; }
    return pct;
}

/* ==================== 静态框架 ==================== */
static void ui_draw_frame(void)
{
    /* 整屏深底 */
    tft_clear(COLOR_BG);

    /* 顶栏 / 底栏 浅底 */
    tft_fill(0, 0, TFT_W - 1, TOP_BAR_H - 1, COLOR_BAND);
    tft_fill(0, MID_BOTTOM_Y, TFT_W - 1, FOOTER_TOP_Y - 1, COLOR_BAND);

    /* 横向分隔线 */
    tft_fill(0, TOP_BAR_H, TFT_W - 1, TOP_BAR_H, COLOR_DIVIDER);
    tft_fill(0, MID_BOTTOM_Y, TFT_W - 1, MID_BOTTOM_Y, COLOR_DIVIDER);

    /* 中部竖向分隔线 */
    tft_fill(HALF_DIV_X, TOP_BAR_H + 10, HALF_DIV_X, MID_BOTTOM_Y - 10, COLOR_DIVIDER);

    /* 静态单位: 不随数值变化, 框架只画一次, 刷新时不重绘 */
    /* 左半 °C (中心 x≈79) */
    ui_degree(71, UNIT_Y + 3, COLOR_TEMP);
    tft_ascii_string(77, UNIT_Y, "C", COLOR_TEMP, COLOR_BG, 2);
    /* 右半 %RH (中心 x≈239, 宽 48) */
    tft_ascii_string(215, UNIT_Y, "%RH", COLOR_RH, COLOR_BG, 2);
}

/* ==================== 各动态区域绘制 ==================== */
static void ui_draw_status(void)
{
    uint16_t color;

    if (g_bt_connected == s_last_bt) { return; }
    s_last_bt = g_bt_connected;

    /* 擦除顶栏左侧状态区 */
    tft_fill(8, 4, 160, 30, COLOR_BAND);

    /* 已连接 = 蓝牙蓝; 未连接 = 灰, 仅靠图标识别 */
    color = g_bt_connected ? COLOR_BT : COLOR_DATE;
    ui_bt_icon(18, 17, color);
}

static void ui_draw_battery(void)
{
    uint16_t pct = batt_percent();
    uint16_t bx = 226, by = 10, bw = 34, bh = 15;
    uint16_t fill_w;
    uint8_t  usb = g_usb_plug;
    char buf[8];

    if (pct == s_last_batt && usb == s_last_usb) { return; }
    s_last_batt = pct;
    s_last_usb  = usb;

    /* 擦除顶栏右侧电量区 */
    tft_fill(216, 4, 312, 30, COLOR_BAND);

    /* 电池外框 */
    tft_fill(bx, by, bx + bw - 1, by, TFT_WHITE);
    tft_fill(bx, by + bh - 1, bx + bw - 1, by + bh - 1, TFT_WHITE);
    tft_fill(bx, by, bx, by + bh - 1, TFT_WHITE);
    tft_fill(bx + bw - 1, by, bx + bw - 1, by + bh - 1, TFT_WHITE);
    /* 电池正极小凸头 */
    tft_fill(bx + bw, by + 4, bx + bw + 2, by + bh - 5, TFT_WHITE);

    /* 内部电量填充 */
    fill_w = (uint16_t)((uint32_t)(bw - 4) * pct / 100U);
    if (fill_w > 0)
    {
        tft_fill(bx + 2, by + 2, bx + 1 + fill_w, by + bh - 2, COLOR_BATT);
    }

    /* USB 插入: 电池图标左侧叠加黄色闪电充电标识 (9×13, 行主序 bit7 左) */
    if (usb)
    {
        static const uint8_t bolt[13] =
        {
            0x00, 0x02, 0x06, 0x0C, 0x18, 0x30, 0x3C,
            0x1E, 0x06, 0x0C, 0x18, 0x30, 0x20
        };
        const uint16_t bcx = bx + bw / 2U;
        const uint16_t bcy = by + bh / 2U;
        uint8_t  r, c;
        for(r = 0U; r < 13U; r++)
        {
            for(c = 0U; c < 9U; c++)
            {
                if(bolt[r] & (uint8_t)(1 << (7 - c)))
                {
                    tft_draw_pixel((uint16_t)(bcx + c - 4),
                                   (uint16_t)(bcy + r - 6), 0xFFE0);
                }
            }
        }
    }

    /* 百分比文本 */
    snprintf(buf, sizeof(buf), "%u%%", pct);
    tft_ascii_string(270, 12, buf, TFT_WHITE, COLOR_BAND, 1);
}

/* 数字位级增量刷新: 新旧串等长时只擦除/重绘发生变化的数位;
   长度变化 (如个位进位到十位、正负号) 才整段擦除重绘。 */
static void refresh_number(const char *old, const char *num, uint16_t gx,
                           uint16_t fg, uint16_t bg, uint16_t x0, uint16_t x1)
{
    uint16_t i, dx;
    const uint16_t h    = BIG_H;   /* 原生 24×36 数字高度 */

    if (strlen(old) != strlen(num))
    {
        /* 长度不一致: 整段数字区域擦除后重绘 */
        tft_fill(x0, TOP_BAR_H + 10, x1, VAL_Y + h + 2, bg);
        tft_dig_string_s(gx, VAL_Y, num, fg, bg, DIG_BIG_SCALE);
        return;
    }

    dx = gx;
    for (i = 0; num[i] != '\0'; i++)
    {
        if (old[i] != num[i])
        {
            tft_fill(dx, VAL_Y, (uint16_t)(dx + BIG_W - 1), (uint16_t)(VAL_Y + h - 1), bg);
            tft_dig_char_s(dx, VAL_Y, num[i], fg, bg, DIG_BIG_SCALE);
        }
        dx = (uint16_t)(dx + tft_dig_advance(num[i]));
    }
}

static void ui_draw_temp(void)
{
    char num[8];
    uint16_t num_w, gx;

    fmt_x10(cntarray[1], num);
    if (strcmp(num, s_last_temp) == 0) { return; }

    num_w = tft_dig_width_s(num, DIG_BIG_SCALE);
    gx = (uint16_t)((HALF_DIV_X - num_w) / 2U);

    refresh_number(s_last_temp, num, gx, COLOR_TEMP, COLOR_BG, 4, HALF_DIV_X - 5);

    strncpy(s_last_temp, num, sizeof(s_last_temp) - 1);
    s_last_temp[sizeof(s_last_temp) - 1] = '\0';
}

static void ui_draw_rh(void)
{
    char num[8];
    uint16_t num_w, gx;

    fmt_x10(cntarray[0], num);
    if (strcmp(num, s_last_rh) == 0) { return; }

    num_w  = tft_dig_width_s(num, DIG_BIG_SCALE);
    gx = 160U + (uint16_t)((159U - num_w) / 2U);

    refresh_number(s_last_rh, num, gx, COLOR_RH, COLOR_BG, HALF_DIV_X + 5, TFT_W - 5);

    strncpy(s_last_rh, num, sizeof(s_last_rh) - 1);
    s_last_rh[sizeof(s_last_rh) - 1] = '\0';
}

/* 日期 + 时间 + 星期 合并为同一行, 同字号 (5x7) 同颜色 */
static void ui_draw_datetime(RTC_TimeTypeDef *rt, RTC_DateTypeDef *rd)
{
    char date[12], time[6], combo[32];
    uint16_t dw, tw, cw, total, x, yA, yC;
    uint8_t wd = (rd->WeekDay <= 6U) ? rd->WeekDay : 0U;

    snprintf(date, sizeof(date), "20%02u-%02u-%02u", rd->Year, rd->Month, rd->Date);
    snprintf(time, sizeof(time), "%02u:%02u", rt->Hours, rt->Minutes);
    snprintf(combo, sizeof(combo), "%s %s #%u", date, time, wd);
    if (strcmp(combo, s_last_dt) == 0) { return; }
    strncpy(s_last_dt, combo, sizeof(s_last_dt) - 1);
    s_last_dt[sizeof(s_last_dt) - 1] = '\0';

    /* 擦除整条下排区域 */
    tft_fill(0, MID_BOTTOM_Y + 6, TFT_W - 1, FOOTER_TOP_Y - 6, COLOR_BAND);

    dw = tft_ascii_width(date, 2);
    tw = tft_ascii_width(time, 2);
    cw = 3U * 16U;                       /* 星期X 三个 16x16 中文 */
    total = (uint16_t)(dw + 10U + tw + 10U + cw);
    x = (uint16_t)((TFT_W - total) / 2U);

    yA = 183;                            /* 放大一倍 (10x14) 文本行顶 */
    yC = 184;                            /* 16x16 中文下移, 与日期基线对齐 */

    tft_ascii_string(x, yA, date, COLOR_TIME, COLOR_BAND, 2);
    x = (uint16_t)(x + dw + 10U);
    tft_ascii_string(x, yA, time, COLOR_TIME, COLOR_BAND, 2);
    x = (uint16_t)(x + tw + 10U);

    tft_cn_char(x,      yC, CN_XING,         COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(x + 16, yC, CN_QI,           COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(x + 32, yC, s_week_day[wd], COLOR_TIME, COLOR_BAND, 1);
}

static void ui_draw_footer(void)
{
    char rec[32], ver[16], combo[64];
    uint16_t rw, rx, vw, vx;

    /* 中间: 记录数与记录间隔; 最右端: 固件版本四段号 */
    snprintf(rec, sizeof(rec), "REC:%u @%u",
             (unsigned int)g_rec_count, (unsigned int)MyEMBcfg.RecIntervalMin);
    snprintf(ver, sizeof(ver), "v%u.%u.%u.%u",
             (unsigned int)g_fw_ver[0], (unsigned int)g_fw_ver[1],
             (unsigned int)g_fw_ver[2], (unsigned int)g_fw_ver[3]);
    snprintf(combo, sizeof(combo), "%s|%s", rec, ver);

    if (strcmp(combo, s_last_footer) == 0) { return; }
    strncpy(s_last_footer, combo, sizeof(s_last_footer) - 1);
    s_last_footer[sizeof(s_last_footer) - 1] = '\0';

    tft_fill(0, FOOTER_TOP_Y, TFT_W - 1, TFT_H - 1, COLOR_BG);

    rw = tft_ascii_width(rec, 1);
    rx = (uint16_t)((TFT_W - rw) / 2U);
    tft_ascii_string(rx, 222, rec, COLOR_FOOTER, COLOR_BG, 1);

    vw = tft_ascii_width(ver, 1);
    vx = (uint16_t)(TFT_W - 8U - vw);
    tft_ascii_string(vx, 222, ver, COLOR_FOOTER, COLOR_BG, 1);
}

/* ==================== 对外接口 ==================== */
void tft_ui_init(void)
{
    tft_init();
    ui_draw_frame();
}

void tft_ui_refresh(void)
{
    RTC_TimeTypeDef rt;
    RTC_DateTypeDef rd;
    static uint32_t s_last_tick = 0;
    uint32_t now = HAL_GetTick();

    if(!s_screen_on) { return; }              /* 息屏状态停止刷屏, 省 SPI/背光功耗 */

    /* 配置界面: 1 分钟无操作自动退回主界面 */
    if(s_nav == UI_CONFIG)
    {
        if((now - s_cfg_tick) >= CFG_IDLE_MS) { enter_main(); }
        return;
    }

    /* 曲线界面: 进入时绘一次, 停留期间不自动刷新 */
    if(s_nav == UI_CURVE) { return; }

    /* 节流: 主循环每圈都会调用, 界面数据秒级变化即可, 300ms 刷新一次 */
    if (s_last_tick != 0 && (now - s_last_tick) < 300U) { return; }
    s_last_tick = now;

    ui_draw_status();
    ui_draw_battery();
    ui_draw_temp();
    ui_draw_rh();

    if (rtc_get_calendar(&rt, &rd) == HAL_OK)
    {
        ui_draw_datetime(&rt, &rd);
    }

    ui_draw_footer();
}

/* ==================== 功能配置界面 ==================== */
#define CFG_R1_Y       38U
#define CFG_R2_Y       84U
#define CFG_R3_Y       130U
#define CFG_R4_Y       172U
#define CFG_ROW_H      40U

#define SW_X           252U
#define SW_W           52U
#define SW_H           28U
#define BTN_M_X        172U
#define BTN_P_X        254U
#define BTN_W          34U

#define SWIPE_MIN_DY   40U
#define REP_DELAY_MS   500U
#define REP_RATE_MS    120U

typedef enum
{
    HIT_NONE = 0,
    HIT_BT_SW,
    HIT_SCR_SW,
    HIT_ADDR_M,
    HIT_ADDR_P,
    HIT_INT_M,
    HIT_INT_P,
    HIT_CUR_PREV,
    HIT_CUR_NEXT
} hit_t;

static uint8_t  s_cfg_dirty  = 0;
static uint8_t  s_tp_down    = 0;
static uint16_t s_start_x    = 0;
static uint16_t s_start_y    = 0;
static uint16_t s_cur_x      = 0;
static uint16_t s_cur_y      = 0;
static uint32_t s_down_tick  = 0;
static uint32_t s_last_rep   = 0;
static hit_t    s_hit        = HIT_NONE;

/* ---------- 配置数据读写 ---------- */
static uint16_t cfg_addr_get(void)  { return MyADD; }
static uint16_t cfg_int_get(void)   { return MyEMBcfg.RecIntervalMin; }

static void cfg_addr_set(uint16_t v)
{
    if(v < 1U)   { v = 1U; }
    if(v > 254U) { v = 254U; }
    MyEMBcfg.My485ADD[0] = (uint8_t)v;
    MyADD = (uint8_t)v;
    s_cfg_dirty = 1;
}

static void cfg_int_set(uint16_t v)
{
    if(v > 60U) { v = 60U; }
    MyEMBcfg.RecIntervalMin = v;
    rtc_set_interval_min(v);              /* 0 -> 关闹钟, 其余按分钟重订 */
    s_cfg_dirty = 1;
}

/* ---------- 控件绘制 ---------- */
static void draw_switch(uint16_t px, uint16_t py, uint8_t on)
{
    int x = px, y = py, sw = SW_W, sh = SW_H;
    uint16_t track = on ? COLOR_BT : 0x3A4A;
    ui_round_rect((uint16_t)x, (uint16_t)y, (uint16_t)sw, (uint16_t)sh, 8U, track, COLOR_BAND);
    if(on) { ui_round_rect(x + 27, y + 3, 25, sh - 6, 5U, TFT_WHITE, track); }
    else   { ui_round_rect(x + 3,  y + 3, 23, sh - 6, 5U, 0x9AA5,   track); }
}

static void draw_btn(uint16_t px, uint16_t py, char ch)
{
    int x = px, y = py, bw = BTN_W;
    ui_round_rect((uint16_t)x, (uint16_t)y, (uint16_t)bw, 34U, 4U, 0x2434, COLOR_BAND);
    tft_ascii_string(x + 11, y + 9, &ch, TFT_WHITE, 0x2434, 2);
}

/* 仅刷新步进器数值区 (局刷, 不动两侧按钮) */
static void draw_stepper_value(uint16_t row_y, uint16_t val)
{
    char buf[8];
    uint16_t w, x;

    tft_fill(206U, (uint16_t)(row_y + 3U), 253U, (uint16_t)(row_y + 37U), COLOR_BAND);
    snprintf(buf, sizeof(buf), "%u", val);
    w = tft_ascii_width(buf, 2);
    x = (uint16_t)(229U - w / 2U);
    tft_ascii_string(x, (uint16_t)(row_y + 13U), buf, COLOR_TIME, COLOR_BAND, 2);
}

/* 整组步进器: 按钮 + 数值 (仅进配置屏时整屏绘制用) */
static void draw_stepper_full(uint16_t row_y, uint16_t val)
{
    draw_btn(BTN_M_X, row_y + 3U, '-');
    draw_btn(BTN_P_X, row_y + 3U, '+');
    draw_stepper_value(row_y, val);
}

static void ui_draw_config(void)
{
    tft_clear(COLOR_BG);

    /* 标题栏: 「FUN」靠右对齐, 右边距 16px */
    tft_fill(0, 0, TFT_W - 1U, TOP_BAR_H - 1U, COLOR_BAND);
    tft_ascii_string(286U, 11U, "FUN", COLOR_TIME, COLOR_BAND, 1);

    /* 行卡片 */
    tft_fill(12U, CFG_R1_Y, 307U, CFG_R1_Y + CFG_ROW_H - 1U, COLOR_BAND);
    tft_fill(12U, CFG_R2_Y, 307U, CFG_R2_Y + CFG_ROW_H - 1U, COLOR_BAND);
    tft_fill(12U, CFG_R3_Y, 307U, CFG_R3_Y + CFG_ROW_H - 1U, COLOR_BAND);
    tft_fill(12U, CFG_R4_Y, 307U, CFG_R4_Y + CFG_ROW_H - 1U, COLOR_BAND);

    /* 蓝牙 */
    tft_cn_char(20U, CFG_R1_Y + 12U, CN_LAN, COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(36U, CFG_R1_Y + 12U, CN_YA,  COLOR_TIME, COLOR_BAND, 1);
    draw_switch(SW_X, CFG_R1_Y + 6U, g_bt_connected);

    /* 屏幕 */
    tft_cn_char(20U, CFG_R2_Y + 12U, CN_PING, COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(36U, CFG_R2_Y + 12U, CN_MU,   COLOR_TIME, COLOR_BAND, 1);
    draw_switch(SW_X, CFG_R2_Y + 6U, s_screen_on);

    /* 地址 */
    tft_cn_char(20U, CFG_R3_Y + 12U, CN_DI,  COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(36U, CFG_R3_Y + 12U, CN_ZHI, COLOR_TIME, COLOR_BAND, 1);
    draw_stepper_full(CFG_R3_Y, cfg_addr_get());

    /* 间隔 */
    tft_cn_char(20U, CFG_R4_Y + 12U, CN_JIAN, COLOR_TIME, COLOR_BAND, 1);
    tft_cn_char(36U, CFG_R4_Y + 12U, CN_GE,   COLOR_TIME, COLOR_BAND, 1);
    draw_stepper_full(CFG_R4_Y, cfg_int_get());
}

/* ---------- 界面切换 ---------- */
static void enter_config(void)
{
    s_nav = UI_CONFIG;
    s_cfg_tick = HAL_GetTick();
    /* 屏幕开关不持久化: 每次进入配置界面强制亮屏、开关置打开, 不沿用上一次的关闭状态 */
    if(!s_screen_on) { tft_sleep_out(); }
    s_screen_on = 1;
    ui_draw_config();
}

static void enter_main(void)
{
    s_nav = UI_MAIN;
    /* 强制主界面各动态区下次重绘 */
    s_last_temp[0] = 0;
    s_last_rh[0]   = 0;
    s_last_dt[0]   = 0;
    s_last_footer[0]= 0;
    s_last_batt    = 0xFFFF;
    s_last_usb     = 0xFF;
    s_last_bt      = 0xFF;
    ui_draw_frame();
}

static void wake_screen(void)
{
    if(!s_screen_on)
    {
        tft_sleep_out();
        s_screen_on = 1;
        /* 唤醒后若仍在配置界面, 屏幕开关补绘为蓝色开态, 不残留上一次的灰色 */
        if(s_nav == UI_CONFIG)
        {
            draw_switch(SW_X, CFG_R2_Y + 6U, 1U);
        }
    }
}

/* ---------- 动作 ---------- */
static void act_bt(void)
{
    g_bt_connected = (uint8_t)(!g_bt_connected);
    if(g_bt_connected) { bt_power_on(); }
    else               { bt_power_off(); }
    s_last_bt = 0xFF;
    ui_draw_status();
    draw_switch(SW_X, CFG_R1_Y + 6U, g_bt_connected);
}

static void act_screen(void)
{
    if(s_screen_on)
    {
        /* 息屏: 一并关断蓝牙, 置未连接; 亮屏后不自动恢复 */
        bt_power_off();
        g_bt_connected = 0;
        s_last_bt = 0xFF;
        ui_draw_status();
        tft_sleep_in();
        s_screen_on = 0;
    }
    else
    {
        tft_sleep_out();
        s_screen_on = 1;
    }
    draw_switch(SW_X, CFG_R2_Y + 6U, s_screen_on);
}

static hit_t hit_test(uint16_t x, uint16_t y)
{
    if(y >= CFG_R1_Y && y <= CFG_R1_Y + CFG_ROW_H - 1U &&
       x >= SW_X && x <= SW_X + SW_W - 1U) { return HIT_BT_SW; }

    if(y >= CFG_R2_Y && y <= CFG_R2_Y + CFG_ROW_H - 1U &&
       x >= SW_X && x <= SW_X + SW_W - 1U) { return HIT_SCR_SW; }

    if(y >= CFG_R3_Y && y <= CFG_R3_Y + CFG_ROW_H - 1U)
    {
        if(x >= BTN_M_X && x <= BTN_M_X + BTN_W - 1U) { return HIT_ADDR_M; }
        if(x >= BTN_P_X && x <= BTN_P_X + BTN_W - 1U) { return HIT_ADDR_P; }
    }

    if(y >= CFG_R4_Y && y <= CFG_R4_Y + CFG_ROW_H - 1U)
    {
        if(x >= BTN_M_X && x <= BTN_M_X + BTN_W - 1U) { return HIT_INT_M; }
        if(x >= BTN_P_X && x <= BTN_P_X + BTN_W - 1U) { return HIT_INT_P; }
    }

    return HIT_NONE;
}

static void apply_hit(hit_t h)
{
    switch(h)
    {
        case HIT_BT_SW:  act_bt();                       break;
        case HIT_SCR_SW: act_screen();                   break;
        case HIT_ADDR_M: cfg_addr_set((uint16_t)(cfg_addr_get() - 1U)); draw_stepper_value(CFG_R3_Y, cfg_addr_get()); break;
        case HIT_ADDR_P: cfg_addr_set((uint16_t)(cfg_addr_get() + 1U)); draw_stepper_value(CFG_R3_Y, cfg_addr_get()); break;
        case HIT_INT_M:  cfg_int_set((uint16_t)(cfg_int_get()  - 1U)); draw_stepper_value(CFG_R4_Y, cfg_int_get());  break;
        case HIT_INT_P:  cfg_int_set((uint16_t)(cfg_int_get()  + 1U)); draw_stepper_value(CFG_R4_Y, cfg_int_get());  break;
        default: break;
    }
}

/* ==================== 温湿度曲线界面 ==================== */
#define CV_L            30U
#define CV_R            290U
#define CV_T            46U
#define CV_B            172U
#define CV_PER          30U
#define CV_STEP         10U
#define PAGER_Y         210U
#define PREV_X          12U
#define NEXT_X          244U
#define PAGER_W         64U
#define PAGER_H         24U

static int16_t  cv_temp[CV_PER];
static int16_t  cv_hum[CV_PER];
static uint8_t  cv_hh[CV_PER];
static uint8_t  cv_mm[CV_PER];
static uint16_t cv_n    = 0;
static uint32_t cv_offset = 0;
static uint32_t cv_total   = 0;

static void cv_load_window(void)
{
    uint32_t end, start, i, k = 0;
    int16_t  t, h;
    uint8_t  hh, mm;

    cv_total = g_rec_count;
    cv_n = 0;
    if(cv_total == 0U) { return; }

    end   = cv_total - cv_offset;
    start = (end > CV_PER) ? (end - CV_PER) : 0U;

    for(i = start; i < end; i++)
    {
        if(recorder_read_idx(i, &t, &h, &hh, &mm) != 0u)
        {
            cv_temp[k] = t;
            cv_hum[k]  = h;
            cv_hh[k]   = hh;
            cv_mm[k]   = mm;
            k++;
        }
    }
    cv_n = (uint16_t)k;
}

static uint16_t cv_xof(uint16_t i)
{
    if(cv_n <= 1U) { return CV_L; }
    return (uint16_t)(CV_L + (uint32_t)(CV_R - CV_L) * i / (cv_n - 1U));
}

static int16_t cv_yof(float v, float lo, float hi)
{
    float r = (v - lo) / (hi - lo);
    if(r < 0.0f) { r = 0.0f; }
    if(r > 1.0f) { r = 1.0f; }
    return (int16_t)(CV_B - r * (float)(CV_B - CV_T));
}

static void cv_draw_pager(void)
{
    char buf[16];
    uint32_t maxOff = (cv_total > CV_PER) ? (cv_total - CV_PER) : 0U;
    uint8_t  prev_dis = (cv_offset >= maxOff);
    uint8_t  next_dis = (cv_offset == 0U);

    tft_fill(0, PAGER_Y, TFT_W - 1U, TFT_H - 1U, COLOR_BAND);

    /* 左/右箭头按钮 */
    ui_round_rect(PREV_X,  PAGER_Y + 3U, PAGER_W, PAGER_H, 5U, COLOR_DIVIDER, COLOR_BAND);
    ui_round_rect(NEXT_X,  PAGER_Y + 3U, PAGER_W, PAGER_H, 5U, COLOR_DIVIDER, COLOR_BAND);
    tft_ascii_string(PREV_X + 27U, PAGER_Y + 8U, "<", prev_dis ? COLOR_DATE : COLOR_TIME, COLOR_DIVIDER, 2);
    tft_ascii_string(NEXT_X + 27U, PAGER_Y + 8U, ">", next_dis ? COLOR_DATE : COLOR_TIME, COLOR_DIVIDER, 2);

    /* 中间起止时间 */
    if(cv_n > 0U)
    {
        snprintf(buf, sizeof(buf), "%02d:%02d-%02d:%02d",
                 cv_hh[0], cv_mm[0], cv_hh[cv_n - 1U], cv_mm[cv_n - 1U]);
    }
    else
    {
        snprintf(buf, sizeof(buf), "--:--");
    }
    tft_ascii_string(110U, PAGER_Y + 10U, buf, COLOR_DATE, COLOR_BAND, 1);
}

static void draw_curve(void)
{
    char buf[16];
    uint16_t i;
    int16_t  tMin, tMax, hMin, hMax;
    float tLo, tHi, hLo, hHi;
    uint16_t x0, x1, yt0, yt1, yh0, yh1;

    tft_clear(COLOR_BG);

    /* 顶栏 + 图例(只保留单位) */
    tft_fill(0, 0, TFT_W - 1U, TOP_BAR_H - 1U, COLOR_BAND);
    tft_fill(237U, 11U, 243U, 17U, COLOR_TEMP);
    ui_degree(248U, 10U, COLOR_TEMP);
    tft_ascii_string(253U, 11U, "C", COLOR_TEMP, COLOR_BAND, 1);
    tft_fill(275U, 11U, 281U, 17U, COLOR_RH);
    tft_ascii_string(286U, 11U, "%RH", COLOR_RH, COLOR_BAND, 1);

    if(cv_n == 0U)
    {
        tft_ascii_string(118U, 108U, "NO DATA", COLOR_DATE, COLOR_BG, 2);
        cv_draw_pager();
        return;
    }

    /* 本屏极值 -> 自适应量程: 上限=max×1.2, 下限=min÷1.2 */
    tMin = tMax = cv_temp[0];
    hMin = hMax = cv_hum[0];
    for(i = 1U; i < cv_n; i++)
    {
        if(cv_temp[i] < tMin) { tMin = cv_temp[i]; }
        if(cv_temp[i] > tMax) { tMax = cv_temp[i]; }
        if(cv_hum[i]  < hMin) { hMin = cv_hum[i];  }
        if(cv_hum[i]  > hMax) { hMax = cv_hum[i];  }
    }
    tLo = tMin / 1.2f;  tHi = tMax * 1.2f;
    hLo = hMin / 1.2f;  hHi = hMax * 1.2f;
    if(tHi - tLo < 1.0f) { float m = (tLo + tHi) / 2.0f; tLo = m - 0.5f; tHi = m + 0.5f; }
    if(hHi - hLo < 1.0f) { float m = (hLo + hHi) / 2.0f; hLo = m - 0.5f; hHi = m + 0.5f; }

    /* 三条网格线 + 左右纵轴刻度(左温度 右湿度) */
    {
        uint8_t f;
        for(f = 0U; f <= 2U; f++)
        {
            float fr = (float)f / 2.0f;
            int16_t gy = (int16_t)(CV_B - fr * (float)(CV_B - CV_T));
            int tv = (int)((tLo + (tHi - tLo) * fr) / 10.0f + 0.5f);
            int hv = (int)((hLo + (hHi - hLo) * fr) / 10.0f + 0.5f);
            ui_line(CV_L, (uint16_t)gy, CV_R, (uint16_t)gy, COLOR_DIVIDER);

            snprintf(buf, sizeof(buf), "%d", tv);
            tft_ascii_string(CV_L - 4U, (uint16_t)(gy - 3U), buf, COLOR_TEMP, COLOR_BG, 1);
            snprintf(buf, sizeof(buf), "%d", hv);
            tft_ascii_string(CV_R + 4U, (uint16_t)(gy - 3U), buf, COLOR_RH, COLOR_BG, 1);
        }
    }

    /* 横轴 5 个时间刻度 */
    {
        uint8_t f;
        for(f = 0U; f < 5U; f++)
        {
            uint16_t idx = (uint16_t)((uint32_t)f * (cv_n - 1U) / 4U);
            snprintf(buf, sizeof(buf), "%02d:%02d", cv_hh[idx], cv_mm[idx]);
            tft_ascii_string(cv_xof(idx) - 14U, 180U, buf, COLOR_DATE, COLOR_BG, 1);
        }
    }

    /* 温度曲线(橙) */
    x0 = cv_xof(0U); yt0 = cv_yof((float)cv_temp[0], tLo, tHi);
    for(i = 1U; i < cv_n; i++)
    {
        x1 = cv_xof(i); yt1 = cv_yof((float)cv_temp[i], tLo, tHi);
        ui_line(x0, (uint16_t)yt0, x1, (uint16_t)yt1, COLOR_TEMP);
        x0 = x1; yt0 = yt1;
    }

    /* 湿度曲线(蓝) */
    x0 = cv_xof(0U); yh0 = cv_yof((float)cv_hum[0], hLo, hHi);
    for(i = 1U; i < cv_n; i++)
    {
        x1 = cv_xof(i); yh1 = cv_yof((float)cv_hum[i], hLo, hHi);
        ui_line(x0, (uint16_t)yh0, x1, (uint16_t)yh1, COLOR_RH);
        x0 = x1; yh0 = yh1;
    }

    cv_draw_pager();
}

static hit_t cv_hit_test(uint16_t x, uint16_t y)
{
    if(y >= PAGER_Y && y <= PAGER_Y + PAGER_H + 3U)
    {
        if(x >= PREV_X && x <= PREV_X + PAGER_W - 1U) { return HIT_CUR_PREV; }
        if(x >= NEXT_X && x <= NEXT_X + PAGER_W - 1U) { return HIT_CUR_NEXT; }
    }
    return HIT_NONE;
}

static void cv_press(hit_t h)
{
    uint32_t maxOff = (cv_total > CV_PER) ? (cv_total - CV_PER) : 0U;

    if(h == HIT_CUR_PREV)
    {
        if(cv_offset < maxOff)
        {
            cv_offset += CV_STEP;
            if(cv_offset > maxOff) { cv_offset = maxOff; }
            cv_load_window();
            draw_curve();
        }
    }
    else if(h == HIT_CUR_NEXT)
    {
        if(cv_offset > 0U)
        {
            cv_offset -= CV_STEP;
            if(cv_offset > maxOff) { cv_offset = 0U; }
            cv_load_window();
            draw_curve();
        }
    }
}

static void enter_curve(void)
{
    s_nav = UI_CURVE;
    cv_offset = 0U;
    cv_load_window();
    draw_curve();
}

/* 主循环每圈调用: down=1 有触点(带坐标), down=0 抬起 */
void tft_ui_touch_event(uint16_t x, uint16_t y, uint8_t down)
{
    uint32_t now = HAL_GetTick();

    if(down)
    {
        if(!s_tp_down)
        {
            s_tp_down   = 1;
            s_start_x    = x;
            s_start_y    = y;
            s_cur_x      = x;
            s_cur_y      = y;
            s_down_tick  = now;
            s_last_rep   = now;

            if(s_nav == UI_CONFIG)
            {
                s_hit = hit_test(x, y);
                s_cfg_tick = now;
                if(s_hit != HIT_NONE) { apply_hit(s_hit); }
            }
            else if(s_nav == UI_CURVE)
            {
                s_hit = cv_hit_test(x, y);
                if(s_hit != HIT_NONE) { cv_press(s_hit); }
            }
            else
            {
                s_hit = HIT_NONE;
            }
        }
        else
        {
            s_cur_x = x;
            s_cur_y = y;

            /* 步进器长按连加/连减 */
            if(s_hit == HIT_ADDR_M || s_hit == HIT_ADDR_P ||
               s_hit == HIT_INT_M  || s_hit == HIT_INT_P)
            {
                if((now - s_down_tick) >= REP_DELAY_MS &&
                   (now - s_last_rep)  >= REP_RATE_MS)
                {
                    s_last_rep = now;
                    s_cfg_tick = now;
                    apply_hit(s_hit);
                }
            }
        }
    }
    else
    {
        if(s_tp_down)
        {
            int16_t sdx = (int16_t)s_cur_x - (int16_t)s_start_x;
            int16_t sdy = (int16_t)s_cur_y - (int16_t)s_start_y;
            int16_t ax  = (sdx < 0) ? (int16_t)-sdx : sdx;
            int16_t ay  = (sdy < 0) ? (int16_t)-sdy : sdy;

            if(ay >= SWIPE_MIN_DY && ay > ax)
            {
                wake_screen();
                if(sdy > 0)                      /* 下滑 */
                {
                    if(s_nav == UI_MAIN)       { enter_config(); }  /* 主界面 -> 功能界面 */
                    else if(s_nav == UI_CONFIG) { enter_main(); }  /* 功能界面 -> 主界面 */
                    else if(s_nav == UI_CURVE) { enter_config(); }  /* 曲线界面 -> 功能界面 */
                }
                else                             /* 上滑 */
                {
                    if(s_nav == UI_CONFIG) { enter_main(); }  /* 功能界面 -> 主界面 */
                }
            }
            else if(ax >= SWIPE_MIN_DY && ax > ay)
            {
                wake_screen();
                if(sdx < 0)                      /* 左滑 */
                {
                    if(s_nav == UI_MAIN)       { enter_curve(); }  /* 主界面 -> 曲线界面 */
                    else if(s_nav == UI_CURVE) { enter_main(); }  /* 曲线界面 -> 主界面 */
                }
                else                             /* 右滑 */
                {
                    if(s_nav == UI_CURVE) { enter_main(); }   /* 曲线界面 -> 主界面 */
                }
            }

            /* 抬起时统一落盘配置 */
            if(s_cfg_dirty)
            {
                CfgSavecheck();
                s_cfg_dirty = 0;
            }
        }
        s_tp_down = 0;
        s_hit     = HIT_NONE;
    }
}

