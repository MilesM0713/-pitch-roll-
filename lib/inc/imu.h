#ifndef __IMU_H
#define __IMU_H

#include "stm32f1xx_hal.h"
#include <stdint.h>

/* 协议类型 */
#define IMU_FRAME_IMU      0x03   // 16字节基本协议
#define IMU_FRAME_IMU_RAW  0x04   // 40字节原始数据协议
#define IMU_FRAME_CHAIN    0x05   // 130字节多模块协议

/* 数据有效标记 */
#define IMU_DATA_VALID_ROLL   0x01
#define IMU_DATA_VALID_PITCH  0x02
#define IMU_DATA_VALID_YAW    0x04
#define IMU_DATA_VALID_PRESS  0x08
#define IMU_DATA_VALID_TEMP   0x10
#define IMU_DATA_VALID_ACC    0x20
#define IMU_DATA_VALID_GYRO   0x40
#define IMU_DATA_VALID_MAG    0x80

/* IMU 数据结构体 */
typedef struct {
    float roll;          // 横滚角 (°)
    float pitch;         // 俯仰角 (°)
    float yaw;           // 航向角 (°)
    float pressure;      // 气压 (hPa)
    float temperature;   // 温度 (°C)
    float acc[3];        // 加速度 (g), X/Y/Z
    float gyro[3];       // 角速度 (°/s), X/Y/Z
    float mag[3];        // 磁场 (高斯), X/Y/Z
    uint8_t module_id;   // 模块ID
    uint8_t data_valid;  // 有效数据标志
} IMU_Data_t;

/* 初始化（绑定 USART3） */
void IMU_Init(UART_HandleTypeDef *huart);

/* 在 USART3 接收中断回调中调用，将收到的一字节送入解析器 */
void IMU_RxCallback(uint8_t byte);

/* 主循环中反复调用，尝试从缓冲区解出一帧 */
void IMU_Parse(void);

/* 获取最新解算数据，返回1表示有新数据 */
uint8_t IMU_GetData(IMU_Data_t *data);

/* 将 IMU 数据通过指定串口以文本格式发送（直接调用 HAL_UART_Transmit） */
void IMU_PrintData(IMU_Data_t *data, UART_HandleTypeDef *huart);

#endif