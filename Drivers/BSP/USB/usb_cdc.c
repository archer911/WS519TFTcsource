/**
 ****************************************************************************************************
 * @file        usb_cdc.c
 * @version     V1.0
 * @date        2026-11-07
 * @brief       USB CDC(ACM) 虚拟串口驱动（STM32F103C8T6）
 *              只依赖 HAL 的 PCD 驱动（Drivers/STM32F1xx_HAL_Driver 里已有 stm32f1xx_hal_pcd.c），
 *              工程里没有 ST 的 USB Device 中间件，所以这里用最小实现自己处理：
 *                - 设备/配置/字符串描述符
 *                - EP0 标准请求 + CDC 类请求
 *                - 2 个批量端点（OUT 接收 / IN 发送）+ 1 个中断通知端点（只开不用）
 *              使用：usb_cdc_init()  ->  usb_cdc_write() / usb_cdc_read()
 ****************************************************************************************************
 */

#include "./BSP/USB/usb_cdc.h"

/* ==================== 端点分配 ==================== */
#define CDC_EP_NOTIFY           0x81        /* EP1 IN  中断，用于串口状态通知（本工程不发） */
#define CDC_EP_OUT              0x02        /* EP2 OUT 批量，PC -> MCU */
#define CDC_EP_IN               0x82        /* EP2 IN  批量，MCU -> PC */
#define CDC_MPS                 64U         /* 全速批量端点最大包长 */

/* ==================== 描述符 ==================== */
typedef struct __attribute__((packed))
{
    uint8_t  bLength;
    uint8_t  bDescriptorType;
    uint16_t bcdUSB;
    uint8_t  bDeviceClass;
    uint8_t  bDeviceSubClass;
    uint8_t  bDeviceProtocol;
    uint8_t  bMaxPacketSize0;
    uint16_t idVendor;
    uint16_t idProduct;
    uint16_t bcdDevice;
    uint8_t  iManufacturer;
    uint8_t  iProduct;
    uint8_t  iSerialNumber;
    uint8_t  bNumConfigurations;
} usb_dev_desc_t;

typedef struct __attribute__((packed))
{
    uint8_t  bmRequestType;
    uint8_t  bRequest;
    uint16_t wValue;
    uint16_t wIndex;
    uint16_t wLength;
} usb_setup_t;

/* bmRequestType 的方向位 */
#define USB_REQ_DIR_IN          0x80

/* 标准请求码 */
#define USB_REQ_GET_STATUS      0x00
#define USB_REQ_CLEAR_FEATURE   0x01
#define USB_REQ_SET_FEATURE     0x03
#define USB_REQ_SET_ADDRESS     0x05
#define USB_REQ_GET_DESCRIPTOR  0x06
#define USB_REQ_SET_DESCRIPTOR  0x07
#define USB_REQ_GET_CONFIG      0x08
#define USB_REQ_SET_CONFIG      0x09
#define USB_REQ_GET_INTERFACE   0x0A
#define USB_REQ_SET_INTERFACE   0x0B

/* CDC 类请求码 */
#define CDC_SET_LINE_CODING     0x20
#define CDC_GET_LINE_CODING     0x21
#define CDC_SET_CONTROL_LINE    0x22

/* 描述符类型 */
#define USB_DESC_DEVICE         1
#define USB_DESC_CONFIG         2
#define USB_DESC_STRING         3

/* 设备描述符 */
static const usb_dev_desc_t s_dev_desc =
{
    18,                         /* bLength */
    USB_DESC_DEVICE,            /* bDescriptorType */
    0x0200,                     /* bcdUSB  2.00 */
    0x02,                       /* bDeviceClass：CDC */
    0x00,                       /* bDeviceSubClass */
    0x00,                       /* bDeviceProtocol */
    64,                         /* bMaxPacketSize0 */
    USB_CDC_VID,                /* idVendor */
    USB_CDC_PID,                /* idProduct */
    0x0200,                     /* bcdDevice */
    1,                          /* iManufacturer */
    2,                          /* iProduct */
    0,                          /* iSerialNumber */
    1                           /* bNumConfigurations */
};

/* 配置描述符集合（总长 67 字节：2 接口 + 3 端点 + CDC 功能描述符） */
static const uint8_t s_cfg_desc[] =
{
    /* --- 配置描述符 9 --- */
    0x09, 0x02, 67, 0x00,
    0x02,                   /* bNumInterfaces = 2   */
    0x01,                   /* bConfigurationValue  */
    0x00,                   /* iConfiguration       */
    0x80,                   /* bmAttributes：总线供电，不支持远程唤醒 */
    0x32,                   /* bMaxPower：100mA     */

    /* --- 接口 0：CDC 通讯接口 9 --- */
    0x09, 0x04, 0x00, 0x00, 0x01,
    0x02, 0x02, 0x01,       /* class CDC / subclass ACM / protocol AT */
    0x00,

    /* --- 功能描述符 5：Header --- */
    0x05, 0x24, 0x00, 0x10, 0x01,
    /* --- 功能描述符 5：Call Management --- */
    0x05, 0x24, 0x01, 0x00, 0x01,
    /* --- 功能描述符 4：ACM --- */
    0x04, 0x24, 0x02, 0x02,
    /* --- 功能描述符 5：Union --- */
    0x05, 0x24, 0x06, 0x00, 0x01,

    /* --- 端点 0x81：中断 IN 7 --- */
    0x07, 0x05, CDC_EP_NOTIFY, 0x03, 8, 0x00, 0x10,

    /* --- 接口 1：CDC 数据接口 9 --- */
    0x09, 0x04, 0x01, 0x00, 0x02,
    0x0A, 0x00, 0x00,       /* class CDC-Data */
    0x00,

    /* --- 端点 0x02：批量 OUT 7 --- */
    0x07, 0x05, CDC_EP_OUT, 0x02, CDC_MPS, 0x00, 0x00,
    /* --- 端点 0x82：批量 IN 7 --- */
    0x07, 0x05, CDC_EP_IN,  0x02, CDC_MPS, 0x00, 0x00,
};

/* 描述符长度自检：改描述符后若长度与 wTotalLength 不一致，编译期直接报错 */
typedef char usb_chk_dev_desc[(sizeof(s_dev_desc) == 18) ? 1 : -1];
typedef char usb_chk_cfg_desc[(sizeof(s_cfg_desc) == 67) ? 1 : -1];

/* 字符串描述符：语言 ID 固定，厂名/产品名按 UTF-16LE 运行时生成，避免手写 bLength 出错 */
static const uint8_t s_str_lang[] = { 0x04, USB_DESC_STRING, 0x09, 0x04 };        /* 0x0409 英文 */
static uint8_t       s_str_buf[64];

/* 串口线路编码（PC 侧设置的波特率等，本工程不使用，只做读回） */
static uint8_t s_line_coding[7] = { 0x00, 0xC2, 0x01, 0x00, 0x00, 0x00, 0x08 };   /* 115200 8N1 */

/* ==================== 运行状态 ==================== */
PCD_HandleTypeDef g_usb_pcd;                            /* USB 设备句柄 */

static volatile uint8_t  s_usb_cfg    = 0;              /* 1 = 主机已完成 SET_CONFIGURATION */
static volatile uint8_t  s_ep0_state  = 0;
static volatile uint8_t  s_ep_in_busy = 0;              /* 批量 IN 正在发送 */

#define EP0_IDLE        0
#define EP0_DATA_IN     1
#define EP0_STATUS_IN   2
#define EP0_DATA_OUT    3

static const uint8_t    *s_ep0_buf = 0;                 /* EP0 待发送数据 */
static volatile uint16_t s_ep0_len = 0;                 /* EP0 待发送总长 */
static volatile uint16_t s_ep0_ofs = 0;                 /* EP0 已发送长度 */

/* 接收：HAL 把数据拷到 s_rx_tmp，再转进环形缓冲 */
static uint8_t           s_rx_tmp[CDC_MPS];
static uint8_t           s_rx_ring[256];
static volatile uint16_t s_rx_w = 0;
static volatile uint16_t s_rx_r = 0;

/* ================================================================================== */
/*                                  EP0 收发控制                                      */
/* ================================================================================== */

/**
 * @brief   生成 UTF-16LE 字符串描述符
 * @param   dst: 输出缓冲；src: ASCII 字符串
 * @retval  描述符字节数
 */
static uint16_t build_string_desc(uint8_t *dst, const char *src)
{
    uint16_t n = 0;
    uint16_t i;

    while((src[n] != 0) && (n < 30))
    {
        n++;
    }

    dst[0] = (uint8_t)(2 + n * 2);
    dst[1] = USB_DESC_STRING;
    for(i = 0; i < n; i++)
    {
        dst[2 + i * 2]     = (uint8_t)src[i];
        dst[2 + i * 2 + 1] = 0;
    }
    return (uint16_t)(2 + n * 2);
}

/**
 * @brief   发送 EP0 的下一包（数据发完后补零长度状态包）
 */
static void ep0_send_chunk(void)
{
    uint16_t remain = (uint16_t)(s_ep0_len - s_ep0_ofs);
    uint16_t n;

    if(remain > CDC_MPS)
    {
        n = CDC_MPS;
    }
    else
    {
        n = remain;
    }

    if(remain > 0)
    {
        s_ep0_state = EP0_DATA_IN;
        HAL_PCD_EP_Transmit(&g_usb_pcd, 0x80, (uint8_t *)(s_ep0_buf + s_ep0_ofs), n);
    }
    else
    {
        s_ep0_state = EP0_STATUS_IN;
        HAL_PCD_EP_Transmit(&g_usb_pcd, 0x80, NULL, 0);
    }
}

/**
 * @brief   EP0 开始一次控制读（IN 方向）
 */
static void ep0_send(const void *buf, uint16_t len, uint16_t wlength)
{
    s_ep0_buf = (const uint8_t *)buf;
    s_ep0_len = (len > wlength) ? wlength : len;        /* 按主机要求截断 */
    s_ep0_ofs = 0;
    ep0_send_chunk();
}

/**
 * @brief   EP0 空状态包应答（无数据阶段的请求）
 */
static void ep0_status_only(void)
{
    s_ep0_state = EP0_STATUS_IN;
    HAL_PCD_EP_Transmit(&g_usb_pcd, 0x80, NULL, 0);
}

/**
 * @brief   请求无法支持，让 EP0 返回 STALL
 */
static void ep0_stall(void)
{
    s_ep0_state = EP0_IDLE;
    HAL_PCD_EP_SetStall(&g_usb_pcd, 0x80);
}

/* ================================================================================== */
/*                                    设备配置                                        */
/* ================================================================================== */

/**
 * @brief   打开 CDC 用到的端点并挂起接收
 */
static void cdc_open_endpoints(void)
{
    HAL_PCD_EP_Open(&g_usb_pcd, CDC_EP_NOTIFY, 8, EP_TYPE_INTR);
    HAL_PCD_EP_Open(&g_usb_pcd, CDC_EP_OUT, CDC_MPS, EP_TYPE_BULK);
    HAL_PCD_EP_Open(&g_usb_pcd, CDC_EP_IN, CDC_MPS, EP_TYPE_BULK);

    HAL_PCD_EP_Receive(&g_usb_pcd, CDC_EP_OUT, s_rx_tmp, CDC_MPS);
}

/**
 * @brief   关闭端点（复位/去配置时）
 */
static void cdc_close_endpoints(void)
{
    HAL_PCD_EP_Close(&g_usb_pcd, CDC_EP_NOTIFY);
    HAL_PCD_EP_Close(&g_usb_pcd, CDC_EP_OUT);
    HAL_PCD_EP_Close(&g_usb_pcd, CDC_EP_IN);
}

/* ================================================================================== */
/*                                   SETUP 处理                                       */
/* ================================================================================== */

/**
 * @brief   标准请求 + CDC 类请求处理
 */
static void cdc_setup_stage(void)
{
    const usb_setup_t *req = (const usb_setup_t *)(const void *)g_usb_pcd.Setup;
    uint8_t type = (uint8_t)(req->wValue >> 8);
    uint8_t idx  = (uint8_t)(req->wValue & 0xFF);

    switch(req->bRequest)
    {
        case USB_REQ_GET_DESCRIPTOR:
            switch(type)
            {
                case USB_DESC_DEVICE:
                    ep0_send(&s_dev_desc, (uint16_t)sizeof(s_dev_desc), req->wLength);
                    break;

                case USB_DESC_CONFIG:
                    ep0_send(s_cfg_desc, (uint16_t)sizeof(s_cfg_desc), req->wLength);
                    break;

                case USB_DESC_STRING:
                    if(idx == 0)
                    {
                        ep0_send(s_str_lang, (uint16_t)sizeof(s_str_lang), req->wLength);
                    }
                    else if(idx == 1)
                    {
                        ep0_send(s_str_buf, build_string_desc(s_str_buf, USB_CDC_MANUFACTURER), req->wLength);
                    }
                    else if(idx == 2)
                    {
                        ep0_send(s_str_buf, build_string_desc(s_str_buf, USB_CDC_PRODUCT), req->wLength);
                    }
                    else
                    {
                        ep0_stall();
                    }
                    break;

                default:
                    ep0_stall();
                    break;
            }
            break;

        case USB_REQ_SET_ADDRESS:
            /* 地址由 HAL 记下，等状态包发完再真正写进 DADDR */
            HAL_PCD_SetAddress(&g_usb_pcd, (uint8_t)(req->wValue & 0x7F));
            ep0_status_only();
            break;

        case USB_REQ_SET_CONFIG:
            if((req->wValue & 0xFF) == 1)
            {
                cdc_open_endpoints();
                s_usb_cfg = 1;
            }
            else
            {
                cdc_close_endpoints();
                s_usb_cfg = 0;
            }
            ep0_status_only();
            break;

        case USB_REQ_GET_CONFIG:
        {
            static uint8_t cfg_val;
            cfg_val = s_usb_cfg ? 1 : 0;
            ep0_send(&cfg_val, 1, req->wLength);
            break;
        }

        case USB_REQ_GET_INTERFACE:
        {
            static uint8_t alt_val = 0;
            ep0_send(&alt_val, 1, req->wLength);
            break;
        }

        case USB_REQ_SET_INTERFACE:
            ep0_status_only();
            break;

        case USB_REQ_GET_STATUS:
        {
            static uint8_t st_val[2] = { 0x00, 0x00 };
            ep0_send(st_val, 2, req->wLength);
            break;
        }

        case USB_REQ_CLEAR_FEATURE:
        case USB_REQ_SET_FEATURE:
            ep0_status_only();
            break;

        case CDC_SET_LINE_CODING:
            /* 7 字节 OUT 数据阶段，收到后由 DataOut 回调补状态包 */
            s_ep0_state = EP0_DATA_OUT;
            HAL_PCD_EP_Receive(&g_usb_pcd, 0x00, s_line_coding, 7);
            break;

        case CDC_GET_LINE_CODING:
            ep0_send(s_line_coding, 7, req->wLength);
            break;

        case CDC_SET_CONTROL_LINE:
            ep0_status_only();
            break;

        default:
            ep0_stall();
            break;
    }
}

/* ================================================================================== */
/*                                   HAL 回调                                          */
/* ================================================================================== */

/**
 * @brief   USB 复位：主机重新枚举，回到默认状态
 */
void HAL_PCD_ResetCallback(PCD_HandleTypeDef *hpcd)
{
    s_usb_cfg    = 0;
    s_ep0_state  = EP0_IDLE;
    s_ep_in_busy = 0;
    s_rx_w = s_rx_r = 0;

    HAL_PCD_EP_Open(hpcd, 0x00, 64, EP_TYPE_CTRL);      /* EP0 控制端点 */
}

/**
 * @brief   SETUP 阶段
 */
void HAL_PCD_SetupStageCallback(PCD_HandleTypeDef *hpcd)
{
    UNUSED(hpcd);
    cdc_setup_stage();
}

/**
 * @brief   IN 数据阶段完成（EP0 分包续发 / 批量发送结束）
 */
void HAL_PCD_DataInStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if(epnum == 0)
    {
        if(s_ep0_state == EP0_DATA_IN)
        {
            uint16_t remain = (uint16_t)(s_ep0_len - s_ep0_ofs);
            s_ep0_ofs = (uint16_t)(s_ep0_ofs + ((remain > CDC_MPS) ? CDC_MPS : remain));
            ep0_send_chunk();
        }
        else if(s_ep0_state == EP0_STATUS_IN)
        {
            s_ep0_state = EP0_IDLE;
        }
    }
    else if(epnum == 2)
    {
        s_ep_in_busy = 0;                               /* 批量 IN 发完，可以发下一包 */
    }
}

/**
 * @brief   OUT 数据阶段完成（EP0 数据阶段 / 批量接收）
 */
void HAL_PCD_DataOutStageCallback(PCD_HandleTypeDef *hpcd, uint8_t epnum)
{
    if(epnum == 0)
    {
        if(s_ep0_state == EP0_DATA_OUT)
        {
            ep0_status_only();                          /* SET_LINE_CODING 收到，回状态包 */
        }
    }
    else if(epnum == 2)
    {
        uint32_t cnt = HAL_PCD_EP_GetRxCount(hpcd, CDC_EP_OUT);
        uint32_t i;

        for(i = 0; i < cnt; i++)
        {
            uint16_t next = (uint16_t)((s_rx_w + 1) & 0xFF);
            if(next != s_rx_r)                          /* 环形缓冲不满才存 */
            {
                s_rx_ring[s_rx_w] = s_rx_tmp[i];
                s_rx_w = next;
            }
        }

        HAL_PCD_EP_Receive(hpcd, CDC_EP_OUT, s_rx_tmp, CDC_MPS);   /* 重新挂接收 */
    }
}

/* ================================================================================== */
/*                                  MSP 与中断                                        */
/* ================================================================================== */

/**
 * @brief   USB 底层初始化（HAL 里是 __weak，这里给实现）
 */
void HAL_PCD_MspInit(PCD_HandleTypeDef *hpcd)
{
    GPIO_InitTypeDef gpio_init = {0};

    if(hpcd->Instance == USB)
    {
        __HAL_RCC_USB_CLK_ENABLE();

        /* PA11=USB_DM / PA12=USB_DP：F1 的 USB 收发器由外设接管，
         * GPIO 保持浮空输入（复位默认状态）即可，不要配成推挽输出。 */
        __HAL_RCC_GPIOA_CLK_ENABLE();
        gpio_init.Pin  = GPIO_PIN_11 | GPIO_PIN_12;
        gpio_init.Mode = GPIO_MODE_INPUT;
        gpio_init.Pull = GPIO_NOPULL;
        HAL_GPIO_Init(GPIOA, &gpio_init);

        HAL_NVIC_SetPriority(USB_LP_CAN1_RX0_IRQn, 2, 0);
        HAL_NVIC_EnableIRQ(USB_LP_CAN1_RX0_IRQn);
    }
}

void HAL_PCD_MspDeInit(PCD_HandleTypeDef *hpcd)
{
    if(hpcd->Instance == USB)
    {
        __HAL_RCC_USB_CLK_DISABLE();
        HAL_NVIC_DisableIRQ(USB_LP_CAN1_RX0_IRQn);
    }
}

/**
 * @brief   USB 低优先级中断（F103 上 USB 与 CAN1 RX0 共用一个向量）
 */
void USB_LP_CAN1_RX0_IRQHandler(void)
{
    HAL_PCD_IRQHandler(&g_usb_pcd);
}

/* ================================================================================== */
/*                                   对外接口                                         */
/* ================================================================================== */

/**
 * @brief   初始化 USB 设备并连接
 * @note    要在时钟配置（sys_stm32_clock_init）之后调用，USB 需要 48MHz
 */
void usb_cdc_init(void)
{
    g_usb_pcd.Instance                     = USB;
    g_usb_pcd.Init.dev_endpoints           = 8;
    g_usb_pcd.Init.speed                   = PCD_SPEED_FULL;
    g_usb_pcd.Init.ep0_mps                 = PCD_EP0MPS_64;
    g_usb_pcd.Init.phy_itface              = PCD_PHY_EMBEDDED;
    g_usb_pcd.Init.Sof_enable              = DISABLE;
    g_usb_pcd.Init.low_power_enable        = DISABLE;
    g_usb_pcd.Init.lpm_enable              = DISABLE;
    g_usb_pcd.Init.battery_charging_enable = DISABLE;

    HAL_PCD_Init(&g_usb_pcd);
    HAL_PCD_Start(&g_usb_pcd);
}

/**
 * @brief   主机是否已完成配置
 */
uint8_t usb_cdc_connected(void)
{
    return s_usb_cfg;
}

/**
 * @brief   是否有收到的数据
 */
uint8_t usb_cdc_rx_ready(void)
{
    return (s_rx_w != s_rx_r) ? 1 : 0;
}

/**
 * @brief   读走收到的数据
 * @param   buf: 目标缓冲；maxlen: 最多取多少字节
 * @retval  实际取到的字节数
 */
uint32_t usb_cdc_read(uint8_t *buf, uint32_t maxlen)
{
    uint32_t n = 0;

    while((s_rx_r != s_rx_w) && (n < maxlen))
    {
        buf[n++] = s_rx_ring[s_rx_r];
        s_rx_r = (uint16_t)((s_rx_r + 1) & 0xFF);
    }
    return n;
}

/**
 * @brief   发送数据到 PC
 * @param   buf/len: 数据与长度
 * @retval  1 = 已发出，0 = 未连接或上一包还没发完
 * @note    单次最多 CDC_MPS(64) 字节，超过请分多次调用
 */
uint8_t usb_cdc_write(const uint8_t *buf, uint32_t len)
{
    if((s_usb_cfg == 0) || (s_ep_in_busy != 0) || (len == 0))
    {
        return 0;
    }
    if(len > CDC_MPS)
    {
        len = CDC_MPS;
    }

    s_ep_in_busy = 1;
    if(HAL_PCD_EP_Transmit(&g_usb_pcd, CDC_EP_IN, (uint8_t *)buf, (uint16_t)len) != HAL_OK)
    {
        s_ep_in_busy = 0;
        return 0;
    }
    return 1;
}
