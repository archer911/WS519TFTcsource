 #ifndef __MODBUS_H
#define __MODBUS_H
#include "stm32f1xx_hal.h"
#include "stdint.h"

#define USART_REC_LEN       200
#define USART_EN_RX         1
#define RXBUFFERSIZE        1
#define RX_BUF_MAX          264

/* modbus_rx_byte 的 src 参数：这一帧是从哪个口进来的 */
#define RX_SRC_UART         0u
#define RX_SRC_USB          1u

 


#define Com_delay           500

#define COM_WRCmd           0x10
#define COM_RDCmd           0x03
#define COM_WRADDRESS       0x00
#define COM_RDADDRESS       0x00
#define COM_RDTHADDRESS     0x02

/* History record on W25Q128: 16 bytes per record.
 * Response length field is one byte (<=255), so one frame holds at most
 * 15 records = 240 bytes. 16 records = 256 bytes would overflow it. */
#define RECORD_LEN            16u
#define META_BASE_ADDR        0x1000u   /* 总线地址 0x1000：读记录数(16B，前4字节大端) */

/* 分块上传协议：一块固定 15 条（15*16=240 字节，长度字段单字节，16 条=256 会溢出）
 * 总线地址 0x2000 + 块号（0~4095） -> 一次返回该块 15 条，无效记录用 0xFF 补齐
 * Flash 存储：每块占 256 字节（页对齐），第 b 块位于 0x2000 + b*256
 * 4KB 扇区 = 16 块，即一个扇区存 16*15 = 240 条记录 */
#define RECORD_PER_BLOCK      15u
#define RECORD_BLOCK_BYTES    256u
#define RECORD_BLOCK_BASE     0x2000u   /* Flash 偏移：第 0 块 */
#define RECORD_BLOCK_MAX      4096u     /* 0x2000~0x2FFF 共 4096 块 */
#define RECORD_MAX_TOTAL      (RECORD_BLOCK_MAX * RECORD_PER_BLOCK)  /* 61440 条 */
#define RECORD_SECTOR_BLOCKS  16u       /* 4KB 扇区内的块数 */
#define RECORD_MAX_PER_FRAME  15u

#define RECORD_META_BYTES     4096u     /* sector 0 reserved for config; count at 0..3 */

#define RECORD_META_SLOTS     256u      /* 4096 / 16 count slots */


extern uint8_t  sbufin[RX_BUF_MAX];
extern uint8_t  recnum;
extern uint8_t  Combit;
extern  uint16_t Comdelay;
extern uint8_t  recflag;

extern uint8_t  outnum;
extern uint8_t  txdnumModbus;
extern uint16_t tstsecondcnt;



extern uint8_t  MyADD;


// ������ýṹ�壬����ֻ����
 
 

//typedef struct   EmbCfgVar
	typedef struct __attribute__((packed)) EmbCfgVar
{
    uint8_t  My485ADD[2];
    uint8_t  Baudbit;
    uint8_t  MDC_Range;
 
    int16_t  RH_off;
    int16_t  T_off;
    int16_t  Tf_off;

    int16_t  RH_A;
    int16_t  T_A;
    int16_t  Tf_A;

   

    uint8_t  MyPara_Bit[4];
    uint8_t  TfPara[4];

    uint8_t  T_unit;         /* �¶ȵ�λ: 0=C 1=F */
    uint8_t  RH_unit;        /* ʪ�ȵ�λ: 0=%RH 1=%RH(¶��) 2=g/m3 */
    int16_t  t1_cali;
    int16_t  tfadc_cali[2];
    int16_t  rh_cali;

    uint16_t rh_caliadc[2];

    int16_t  RHI_A;
    int16_t  TI_A;
   

    int8_t   T_Range[2];   //0 TH 1 TL
    int8_t   O_Range[2];   //2 OH 3 OL

    uint16_t Pedge_Num;
 
    int16_t  WPpara[4];
		
    float    RH_K;
    float    T_K;
    float    Tf_K;
    float    RHI_K;
    float    TI_K;
		
    float    TRK_A;
    float    TRA_A;
    float    TRK_K;
    float    TRA_K;

    float    LK_A;
    float    LK_B;
    float    LK_C;

    float    UK_A;
    float    UK_B;
    float    UK_C;

    float    LA_A;
    float    LA_B;
    float    LA_C;

    float    UA_A;
    float    UA_B;
    float    UA_C;
    uint16_t RecIntervalMin;      /* 0 = no record, unit minute, 1..1440 */


} EmbCfgVar;

 
  /*
 * ȫ�ֱ������忪�أ�
 *   main.c �� #define MODBUS_DEF_GLOBALS ���ٰ�����ͷ�ļ�  -> �����ǡ����塱
 *   ���� .c���� lcd.c��ֱ�Ӱ�����ͷ�ļ�                   -> �����ǡ��ⲿ������
 * ������ .c ͬʱ������ͷ�ļ�ʱ�����ظ�����(redefinition)��
 */
#ifdef MODBUS_DEF_GLOBALS

  EmbCfgVar MyEMBcfg;
  EmbCfgVar *EMBcfg_P;

  #define EMB_CFG_SIZE       sizeof(EmbCfgVar)

  int16_t  cntarray[8];            /* �¶�/ʪ�Ⱦ�Ϊ ��10 ֵ��25.3�� = 253�� */
  uint16_t RH_ADC[2];
  uint16_t W_ADCnt;
  uint8_t  SHTERR;
  uint8_t  SHTERR1;
  uint8_t  Parachgbit;
  uint16_t  Parachgdelay;
  uint8_t  Powerupcnt;
  uint8_t  powerbit;
  uint8_t  power_level;
	 uint8_t  usb_online;
	

#else

  extern EmbCfgVar MyEMBcfg;
  extern EmbCfgVar *EMBcfg_P;

  #define EMB_CFG_SIZE       sizeof(EmbCfgVar)

  extern int16_t  cntarray[8];            /* �¶�/ʪ�Ⱦ�Ϊ ��10 ֵ��25.3�� = 253�� */
  extern uint16_t RH_ADC[2];
  extern uint16_t W_ADCnt;
  extern uint8_t  SHTERR;
	  extern uint8_t  SHTERR1;
  extern uint8_t  Parachgbit;
  extern uint16_t  Parachgdelay;
  extern uint8_t  Powerupcnt;
  extern uint8_t  powerbit;
extern	uint8_t  power_level;
	extern  uint8_t  usb_online;

#endif

// ��������
uint16_t crc16_Modbus(uint8_t *buf, uint16_t len);
void receivecommand(void);
void modbus_rx_byte(uint8_t b, uint8_t src);   /* UART/USB CDC 共用 Modbus 字节状态机 */
void allprocess(void);
void proto_reply(uint8_t *buf, uint16_t len);   /* 统一回包：只发回命令来源口 */
void uart_port_sync(void);                      /* 按 MyPara_Bit[2] 的 UART_ENABLE 位开关 USART1 */
void SaveMeAddress(void);
void ReadMeAddress(void);
void ReadRealTH(uint8_t addoffset);
void recorder_init(void);
void recorder_tick_second(void);
void recorder_write_one(void);
void recorder_reset(void);
/* 按记录序号读取一条: temp/hum 为 ×10 定点; 返回 1 成功 0 失败 */
uint8_t recorder_read_idx(uint32_t idx, int16_t *temp, int16_t *hum, uint8_t *hh, uint8_t *mm);
void ReadRecords(void);
void RecorderResetCmd(void);
extern uint32_t g_rec_next;
extern uint32_t g_rec_count;
extern uint8_t  g_rec_full;
extern uint8_t  g_fw_ver[4];    /* 固件版本四段号, 对应读地址 126 返回的四个字节 */
void WPSet(uint8_t addoffset);
void Para_set(uint8_t addoffset);
void Toffset(void);
void RHoffset(void);

// RS485�������
void RS485Rec_en(void);
void RS485Rec_dis(void);

#endif
