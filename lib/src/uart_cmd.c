/**
 * @file    uart_cmd.c
 * @brief   USART1：DMA 非阻塞发送 + 中断接收目标朝向命令
 *
 * TX: UartCmd_Printf() → vsnprintf → HAL_UART_Transmit_DMA（非阻塞）
 * RX: 中断逐字节 → 9 字节二进制帧 → UartCmd_ParseLine() 主循环解析
 *
 * 二进制协议（9 字节）:
 *   [0]  0xAC       帧头
 *   [1]  0x01       命令字（目标向量）
 *   [2-3] X 坐标    int16 LE, 真实值 = raw / 100
 *   [4-5] Y 坐标    int16 LE, 真实值 = raw / 100
 *   [6-7] Z 坐标    int16 LE, 真实值 = raw / 100
 *   [8]  校验和     sum([0]..[7]) & 0xFF
 */

#include "uart_cmd.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define FRAME_SIZE         9
#define PRINTF_BUF_SIZE  256
#define DEBUG_HEX_DUMP     0   /* 设为 1 开启原始帧 hex 打印 */

extern UART_HandleTypeDef huart2;  /* 调试用 */

static UART_HandleTypeDef *uart1;

/* ── RX 二进制帧缓冲 ── */
static volatile uint8_t rx_byte = 0;
static volatile uint8_t rx_buf[FRAME_SIZE];
static volatile uint8_t rx_idx  = 0;
static volatile uint8_t frame_ready = 0;

/* ── 解析结果 ── */
static Target_t target;
static uint8_t  target_fresh = 0;

/* ── DMA TX 缓冲 ── */
static char tx_buf[PRINTF_BUF_SIZE];

/* ================================================================
 * 初始化
 * ================================================================ */

void UartCmd_Init(UART_HandleTypeDef *huart)
{
    uart1 = huart;
    rx_idx = 0;
    frame_ready = 0;
    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * DMA 非阻塞 printf
 * ================================================================ */

void UartCmd_Printf(const char *fmt, ...)
{
    if (uart1 == NULL) return;

    if (uart1->gState != HAL_UART_STATE_READY) return;
    if (uart1->hdmatx->State != HAL_DMA_STATE_READY) return;

    va_list args;
    va_start(args, fmt);
    int len = vsnprintf(tx_buf, PRINTF_BUF_SIZE, fmt, args);
    va_end(args);

    if (len <= 0) return;
    if ((unsigned)len >= PRINTF_BUF_SIZE) len = PRINTF_BUF_SIZE - 1;

    HAL_UART_Transmit_DMA(uart1, (uint8_t*)tx_buf, len);
}

/* ================================================================
 * 中断回调：状态机搜索 0xAC 帧头并接收完整帧
 * ================================================================ */

void UartCmd_RxCallback(void)
{
    uint8_t byte = rx_byte;

    if (frame_ready) {
        /* 上一帧未被主循环消费 */
        HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
        return;
    }

    if (rx_idx == 0) {
        /* 搜索帧头 0xAC */
        if (byte == 0xAC) {
            rx_buf[0] = byte;
            rx_idx = 1;
        }
    } else {
        rx_buf[rx_idx++] = byte;
        if (rx_idx >= FRAME_SIZE) {
            frame_ready = 1;
            return;  /* 暂停接收，等待主循环消费 */
        }
    }

    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * 主循环解析：校验并提取目标向量
 * ================================================================ */

void UartCmd_ParseLine(void)
{
    if (!frame_ready) return;

    /* ── 调试：USART2 打印原始帧 hex ── */
#if DEBUG_HEX_DUMP
    {
        char dbg[64];
        int len = snprintf(dbg, sizeof(dbg),
                          "[RX] %02X %02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                          rx_buf[0], rx_buf[1], rx_buf[2],
                          rx_buf[3], rx_buf[4], rx_buf[5],
                          rx_buf[6], rx_buf[7], rx_buf[8]);
        HAL_UART_Transmit(&huart2, (uint8_t *)dbg, len, 100);
    }
#endif

    /* 校验帧头与命令字 */
    if (rx_buf[0] != 0xAC || rx_buf[1] != 0x01) {
        goto reset;
    }

    /* 校验和：累加 [0]..[7] */
    {
        uint8_t sum = 0;
        for (int i = 0; i < 8; i++) sum += rx_buf[i];
        if (sum != rx_buf[8]) {
            /* 校验和不匹配，打印期望值 */
            char dbg[32];
            int len = snprintf(dbg, sizeof(dbg), "[RX] checksum fail exp:%02X\r\n", sum);
            HAL_UART_Transmit(&huart2, (uint8_t *)dbg, len, 100);
            goto reset;
        }
    }

    /* 提取 int16 LE → float, /100 */
    target.x = (int16_t)(rx_buf[3] << 8 | rx_buf[2]) / 100.0f;
    target.y = (int16_t)(rx_buf[5] << 8 | rx_buf[4]) / 100.0f;
    target.z = (int16_t)(rx_buf[7] << 8 | rx_buf[6]) / 100.0f;
    target_fresh = 1;

    /* 调试：打印解析成功 */
    {
        char dbg[48];
        int len = snprintf(dbg, sizeof(dbg),
                          "[RX] OK X:%.2f Y:%.2f Z:%.2f\r\n",
                          target.x, target.y, target.z);
        HAL_UART_Transmit(&huart2, (uint8_t *)dbg, len, 100);
    }

reset:
    rx_idx = 0;
    frame_ready = 0;
    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * 错误恢复
 * ================================================================ */

void UartCmd_RxErrorCallback(void)
{
    if (!frame_ready) {
        HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
    }
}

/* ================================================================
 * 获取最新解析到的目标朝向
 * ================================================================ */

int UartCmd_GetTarget(Target_t *out)
{
    if (!target_fresh) return 0;
    *out = target;
    target_fresh = 0;
    return 1;
}
