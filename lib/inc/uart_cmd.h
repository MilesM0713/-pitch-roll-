/**
 * @file    uart_cmd.h
 * @brief   USART1 双向通信 —— DMA 打印 + 中断接收目标朝向
 *
 * TX：通过 DMA 非阻塞发送（printf 风格）
 * RX：中断逐字节接收，解析目标方向命令
 *
 * 协议格式：每行以 'T' 开头，后跟 3 个空格分隔的浮点数，\n 结束
 *           例:  T 0.5 -0.3 0.866\n
 */

#ifndef UART_CMD_H
#define UART_CMD_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

/* ── 初始化 ── */
void UartCmd_Init(UART_HandleTypeDef *huart);

/* ── DMA 发送（非阻塞 printf） ── */
void UartCmd_Printf(const char *fmt, ...);

/* ── 中断回调：将收到的字节送入行缓冲区（字节由 HAL 存入内部变量） ── */
void UartCmd_RxCallback(void);

/* ── 错误回调：UART 出错后重新启动接收 ── */
void UartCmd_RxErrorCallback(void);

/* ── 主循环调用：解析缓冲区内的一行命令 ── */
void UartCmd_ParseLine(void);

/* ── 获取最新的目标朝向（调用后 fresh 标志被清除） ── */
typedef struct {
    float x, y, z;    // 目标方向向量（世界坐标系）
} Target_t;

int UartCmd_GetTarget(Target_t *out);

#endif
