#ifndef __SERVO_H
#define __SERVO_H

#include "stm32f1xx_hal.h"   // 根据实际芯片修改头文件

/* 通道1（TIM2_CH1） */
void Servo_Init(void);
void Servo_SetAngle(uint8_t angle);
void Servo_SetPulse(uint16_t pulse_us);
void Servo_Stop(void);

/* 新增通道2（TIM2_CH2） */
void Servo2_Init(void);
void Servo2_SetAngle(uint8_t angle);
void Servo2_SetPulse(uint16_t pulse_us);
void Servo2_Stop(void)

#endif