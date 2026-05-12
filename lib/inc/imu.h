#ifndef __IMU_H
#define __IMU_H

#include "stdint.h"

/* 帧类型 */
#define IMU_FRAME_IMU          0x03   // 16字节基本协议
#define IMU_FRAME_IMU_RAW      0x04   // 40字节原始数据协议
#define IMU_FRAME_CHAIN        0x05   // 130字节多模块协议

/* 数据有效标志位 */
#define IMU_DATA_VALID_ROLL    0x01
#define IMU_DATA_VALID_PITCH   0x02
#define IMU_DATA_VALID_YAW     0x04
#define IMU_DATA_VALID_PRESS   0x08
#define IMU_DATA_VALID_TEMP    0x10
#define IMU_DATA_VALID_ACC     0x20
#define IMU_DATA_VALID_GYRO    0x40
#define IMU_DATA_VALID_MAG     0x80

typedef struct {
    float roll;         /* 横滚角，度 */
    float pitch;        /* 俯仰角，度 */
    float yaw;          /* 航向角，度 */
    float pressure;     /* 气压，hPa */
    float temperature;  /* 温度，℃ */
    float acc[3];       /* 加速度 g，顺序 X/Y/Z */
    float gyro[3];      /* 角速度 °/s，顺序 X/Y/Z */
    float mag[3];       /* 磁场强度 高斯，顺序 X/Y/Z */
    uint8_t module_id;  /* 模块ID */
    uint8_t data_valid; /* 有效数据标记（见上宏） */
} IMU_Data_t;

/* 初始化及接收回调 */
void IMU_Init(UART_HandleTypeDef *huart);
void IMU_RxCallback(uint8_t data);   /* 在 USART 中断回调中调用 */

/* 解析函数：在主循环中调用，尝试从缓冲区解出一帧 */
void IMU_Parse(void);

/* 获取最新已解析数据 */
uint8_t IMU_GetData(IMU_Data_t *data);

/* 保留多模块支持（协议0x05暂不处理时可不实现） */

#endif /* __IMU_H */