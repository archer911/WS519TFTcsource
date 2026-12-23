/**
 ****************************************************************************************************
 * @file        usb_cdc.h
 * @version     V1.0
 * @date        2026-11-07
 * @brief       USB CDC(ACM) 虚拟串口驱动（STM32F103C8T6，USB 全速设备，PA11/PA12）
 *              插上 USB 后 PC 端出现一个虚拟 COM 口，可代替 RS485 做参数读写/调试
 ****************************************************************************************************
 */

#ifndef _USB_CDC_H
#define _USB_CDC_H

#include "./SYSTEM/sys/sys.h"

/* ==================== 硬件定义 ==================== */
/* STM32F103 的 USB 全速设备固定使用 PA11(USB_DM) / PA12(USB_DP)，
 * USB 时钟由 PLL 72MHz 自动分频得到 48MHz（RCC 的 USBPRE=0，复位默认值即可用）。
 * 板子上必须由 USB 座提供 VBUS 与 D+/D- 接线，软件不需要额外的 IO 配置。 */

/* ==================== 描述符参数 ==================== */
#define USB_CDC_VID                 0x0483  /* ST 的 VID，配合 0x5740 时 Windows 10 直接识别为虚拟串口 */
#define USB_CDC_PID                 0x5740
#define USB_CDC_MANUFACTURER        "Wosion"
#define USB_CDC_PRODUCT             "WS392 USB-CDC"

/* ==================== 接口函数 ==================== */
void     usb_cdc_init(void);                            /* 初始化 USB 设备并连接 */
uint8_t  usb_cdc_connected(void);                       /* 1 = PC 已完成配置（可以收发） */
uint8_t  usb_cdc_rx_ready(void);                        /* 1 = 有收到的数据 */
uint32_t usb_cdc_read(uint8_t *buf, uint32_t maxlen);   /* 读走收到的数据，返回实际长度 */
uint8_t  usb_cdc_write(const uint8_t *buf, uint32_t len);/* 发送数据，返回 1 成功 */

#endif
