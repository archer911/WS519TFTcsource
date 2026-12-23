#ifndef __KEY_H
#define __KEY_H

#include "stm32f1xx_hal.h"

/* 按键引脚: KEY1=PB0(SET), KEY2=PB1(INC), KEY3=PB2(DEC), 按下接地, 内部上拉 */
#define KEY_GPIO_PORT       GPIOB
#define KEY1_PIN            GPIO_PIN_0
#define KEY2_PIN            GPIO_PIN_1
#define KEY3_PIN            GPIO_PIN_2

/* 按键值编码  */
#define Keyset              0x0
#define Keyup               0x1
#define Keydown             0x2
#define Keyno               0x3
#define Keyupdown           0x4

/* 按键时序常量 (TIM4 1ms 调用) */
#define KeyspeedMin         10
#define KeyspeedInt         10
#define KeyspeedDelay       100
#define ResumNormal         1000

/* 菜单闪烁节拍 */
#define Blinkon             500
#define BlinkInt            1000

extern uint8_t keydelaycnt;

void key_init(void);
void key_scan(void);
void KeyDeal(void);

#endif
