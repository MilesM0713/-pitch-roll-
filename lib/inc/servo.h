#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f1xx_hal.h"   // 根据实际芯片修改头文件

/* TIM3_CH1 */
void Servo_Init(void);
void Servo_SetAngle(uint8_t angle);
void Servo_SetPulse(uint16_t pulse_us);
void Servo_Stop(void);

#endif