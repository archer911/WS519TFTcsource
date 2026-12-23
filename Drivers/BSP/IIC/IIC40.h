#ifndef __SHT40_SW_I2C_H
#define __SHT40_SW_I2C_H

#include "stm32f1xx_hal.h"

#define SCLIO       GPIO_PIN_6
#define SDAIO       GPIO_PIN_7
#define SHT_PORT    GPIOB

#define SHT40_ADDR_WRITE    0x88
#define SHT40_ADDR_READ     0x89
#define SHT40_MEAS_HIGH     0xFD
#define SHT40_RESET_CMD     0x94

#define ACK     1
#define noACK   0

extern uint8_t  Tconvflag;
extern uint8_t  Treadflag;
extern uint16_t W_ADCnt;
extern uint16_t RH_ADC[2];
extern uint8_t  RecSHTBuf[16];
extern uint8_t  SHTERR;

void __delay_us(unsigned char time);
void SHT_DelayScale(uint16_t scale);   /* 主频变化时按比例缩放位时序 */
void SHT_SDA_H(void);
void SHT_SDA_L(void);
void SHT_SCL_H(void);
void SHT_SCL_L(void);
uint8_t SHT_SDA_READ(void);

void I2sta(void);
void I2stop(void);
void I2reset(void);

unsigned char s_write_byte(unsigned char value);
unsigned char s_read_byte(unsigned char ack);
unsigned char MY_CRC8(unsigned char *bytes, unsigned char length);

void StartTConv(void);
void SHT40_PowerDown(void);
void SHT40_PowerDown(void);
void TemRead(void);

#endif
