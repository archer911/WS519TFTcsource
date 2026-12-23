#include "./BSP/IIC/IIC40.h"

uint8_t  Tconvflag = 0;
uint8_t  Treadflag = 0;
//uint16_t W_ADCnt = 0;
//uint16_t RH_ADC[1] = {0};
uint8_t  RecSHTBuf[16] = {0};
//uint8_t  SHTERR = 0;

/* SHT40 位时序按 72MHz 标定。唤醒后跑 8MHz 时把空循环次数按比例放大，
   保证 I2C 实际时序不变（否则一次测量会拖到 150ms 以上）。 */
static uint16_t s_dly_scale = 1;

void SHT_DelayScale(uint16_t scale)
{
    s_dly_scale = (scale < 1u) ? 1u : scale;
}

void __delay_us(unsigned char time)
{
    /* volatile：防止 -O1/-O2 把空循环整体优化掉，SHT40 位时序必须保留 */
    volatile uint16_t i;
    volatile unsigned char j;
    uint16_t n = (uint16_t)time * s_dly_scale;
    for(i = 0; i < n; i++)
    {
        for(j = 0; j < 7; j++)
        {
            __NOP();
            __NOP();
            __NOP();
            __NOP();
        }
    }
}

void SHT_SDA_H(void)
{
    GPIO_InitTypeDef gpio_cfg = {0};
    gpio_cfg.Pin = SDAIO;
    gpio_cfg.Mode = GPIO_MODE_INPUT;
    gpio_cfg.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SHT_PORT, &gpio_cfg);
}

void SHT_SDA_L(void)
{
    GPIO_InitTypeDef gpio_cfg = {0};
    gpio_cfg.Pin = SDAIO;
    gpio_cfg.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SHT_PORT, &gpio_cfg);
    HAL_GPIO_WritePin(SHT_PORT, SDAIO, GPIO_PIN_RESET);
}

void SHT_SCL_H(void)
{
    GPIO_InitTypeDef gpio_cfg = {0};
    gpio_cfg.Pin = SCLIO;
    gpio_cfg.Mode = GPIO_MODE_INPUT;
    gpio_cfg.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(SHT_PORT, &gpio_cfg);
}

void SHT_SCL_L(void)
{
    GPIO_InitTypeDef gpio_cfg = {0};
    gpio_cfg.Pin = SCLIO;
    gpio_cfg.Mode = GPIO_MODE_OUTPUT_PP;
    gpio_cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SHT_PORT, &gpio_cfg);
    HAL_GPIO_WritePin(SHT_PORT, SCLIO, GPIO_PIN_RESET);
}

uint8_t SHT_SDA_READ(void)
{
    return HAL_GPIO_ReadPin(SHT_PORT, SDAIO);
}

void I2sta(void)
{
	SHT_SDA_H();
	__delay_us(10);
	SHT_SCL_H();
	__delay_us(10);
	SHT_SDA_L();
	__delay_us(100);
	SHT_SCL_L();
	__delay_us(100);
}

void I2stop(void)
{
	SHT_SDA_L();
	__delay_us(10);
	SHT_SCL_L();
	__delay_us(10);
	SHT_SCL_H();
	__delay_us(100);
	SHT_SDA_H();
	__delay_us(100);
}

void I2reset(void)
{
	 
	I2sta();
  s_write_byte(0x88);
 s_write_byte(SHT40_RESET_CMD);
	I2stop();
	HAL_Delay(1);
}

unsigned char s_write_byte(unsigned char value)
{
  unsigned char i,error=0;

  for (i=0x80;i>0;i/=2)
  {
	if (i & value)
        SHT_SDA_H();
    else
    {
        SHT_SDA_L();
    }
	__delay_us(20);
	SHT_SCL_H();
    __delay_us(80);
	SHT_SCL_L();
	__delay_us(10);
  }
  SHT_SDA_H();
  __delay_us(10);
  SHT_SCL_H();
  __delay_us(20);
  error = SHT_SDA_READ();
  SHT_SCL_L();
  __delay_us(200);
  return error;
}

unsigned char s_read_byte(unsigned char ack)
{
  unsigned char i,val=0;
  SHT_SDA_H();
  for (i=0x80;i>0;i/=2)
  {
	SHT_SCL_H();
	__delay_us(50);
	if (SHT_SDA_READ())
        val=(val | i);
	SHT_SCL_L();
    __delay_us(20);
  }
  if(ack){
        SHT_SDA_L();
  }
  else{
        SHT_SDA_H();
  }
  __delay_us(10);
  SHT_SCL_H();
  __delay_us(50);
  SHT_SCL_L();
  SHT_SDA_H();
  __delay_us(200);
  return val;
}

unsigned char MY_CRC8(unsigned char *bytes, unsigned char length)
{
    unsigned char result = 0xff;
    unsigned char pDataBuf;
    unsigned char i,byteCtr;
    for(byteCtr = 0; byteCtr<length; byteCtr++)
    {
        pDataBuf = *bytes++;
        result ^= (pDataBuf);
        for(i = 0; i <8; i++)
        {
            if(result& 0x80)
                result = (result<< 1) ^ 0x31;
            else
                result = (result<< 1);
        }
    }
    return  result;
}

void StartTConv(void)
{
	unsigned char i;
	if(!Tconvflag) return;
	I2sta();
	i = s_write_byte(SHT40_ADDR_WRITE);
	SHTERR &= ~0x80;
	if(i) SHTERR |= 0x80;
	i = s_write_byte(0xFD);
	SHTERR &= ~0x40;
	if(i) SHTERR |= 0x40;
	I2stop();                      /* 释放总线：转换这 20ms 里 SCL/SDA 回到空闲高电平 */
	Tconvflag = 0;
}

void TemRead(void)
{
	unsigned char error=0;
	union{
		uint8_t ubyte[6];
	}temp_val;

	if(!Treadflag) return;
	I2sta();
	error = s_write_byte(SHT40_ADDR_READ);
	temp_val.ubyte[0] = s_read_byte(ACK);
	temp_val.ubyte[1] = s_read_byte(ACK);
	temp_val.ubyte[2] = s_read_byte(ACK);
	temp_val.ubyte[3] = s_read_byte(ACK);
	temp_val.ubyte[4] = s_read_byte(ACK);
	temp_val.ubyte[5] = s_read_byte(noACK);
	I2stop();

	SHTERR &= ~0x20;
	if(error) SHTERR |= 0x20;
 	if(error!=0)
 	{
		I2reset();
 	}
 	else
	{
		RecSHTBuf[2] = temp_val.ubyte[0];
		RecSHTBuf[3] = temp_val.ubyte[1] ;
	 	if(MY_CRC8(&RecSHTBuf[2],2)==temp_val.ubyte[2])
 			W_ADCnt = 256*(unsigned int)RecSHTBuf[2]+RecSHTBuf[3];

		RecSHTBuf[0] = temp_val.ubyte[3];
		RecSHTBuf[1] = temp_val.ubyte[4];
	 	if(MY_CRC8(&RecSHTBuf[0],2)==temp_val.ubyte[5])
 			RH_ADC[0] = 256*(unsigned int)RecSHTBuf[0]+RecSHTBuf[1];
	}
	SHT40_PowerDown();             /* 读完归还总线，SHT4x 自动回 idle(约0.2uA) */
	Treadflag = 0;
}

/* SHT4x 没有"深掉电"指令：一次测量结束后自己回 idle(约0.2uA)。
   这里把两根线都交回输入上拉的空闲高电平，避免 MCU 继续拉低 SCL 从外部上拉灌电流。 */
void SHT40_PowerDown(void)
{
	SHT_SCL_H();
	SHT_SDA_H();
}
