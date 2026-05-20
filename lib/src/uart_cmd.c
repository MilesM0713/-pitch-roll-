/**
 * @file    uart_cmd.c
 * @brief   USART1：DMA 非阻塞发送 + 中断接收目标朝向命令
 *
 * TX: UartCmd_Printf() → vsnprintf → HAL_UART_Transmit_DMA（非阻塞）
 * RX: 中断逐字节 → 行缓冲 → UartCmd_ParseLine() 主循环解析
 *
 * 协议: T x.xx y.yy z.zz\n
 *       例: T 0.0 1.0 0.0\n    (目标为世界 Y 轴方向)
 */

#include "uart_cmd.h"
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define LINE_BUF_SIZE    64
#define PRINTF_BUF_SIZE 256

static UART_HandleTypeDef *uart1;

/* ── RX 字节接收 ── */
static volatile uint8_t rx_byte = 0;

/* ── RX 行缓冲 ── */
static char    rx_line[LINE_BUF_SIZE];
static volatile uint8_t rx_idx     = 0;
static volatile uint8_t line_ready = 0;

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
    /* 接收目标：内部 rx_byte，与 USART3 + imu_rx_byte 模式一致 */
    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * DMA 非阻塞 printf
 * ================================================================ */

void UartCmd_Printf(const char *fmt, ...)
{
    if (uart1 == NULL) return;

    /* 上一次 DMA 发送未完成则跳过 */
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
 * 中断回调：接收字节 → 行缓冲
 * ================================================================ */

void UartCmd_RxCallback(void)
{
    uint8_t byte = rx_byte;   /* HAL 已将字节存入此处 */

    if (line_ready) {
        /* 上一行未被主循环消费，丢弃当前字节，重新接收 */
        HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
        return;
    }

    if (byte == '\n') {
        if (rx_idx > 0) {
            rx_line[rx_idx] = '\0';
            line_ready = 1;
        }
        /* 已完成一行，暂停接收，等待主循环消费后重启 */
        return;
    }

    if (byte == '\r') {
        HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
        return;
    }

    rx_line[rx_idx++] = byte;
    if (rx_idx >= LINE_BUF_SIZE - 1) {
        rx_line[rx_idx] = '\0';
        line_ready = 1;
        return;
    }

    /* 接收下一个字节到同一位置 */
    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * 主循环解析：从行缓冲中提取目标向量
 * ================================================================ */

void UartCmd_ParseLine(void)
{
    if (!line_ready) return;

    /* 支持的格式: T <x> <y> <z>  (空格分隔，浮点数) */
    if (rx_line[0] == 'T' && rx_idx >= 3) {
        char *p = rx_line + 1;
        float v[3];
        int ok = 1;

        for (int i = 0; i < 3 && ok; i++) {
            /* 跳过前导空格 */
            while (*p == ' ' || *p == ',') p++;
            if (*p == '\0') { ok = 0; break; }

            char *end;
            v[i] = strtof(p, &end);
            if (end == p) { ok = 0; break; }  /* 无有效数字 */
            p = end;
        }

        if (ok) {
            target.x = v[0];
            target.y = v[1];
            target.z = v[2];
            target_fresh = 1;
        }
    }

    /* 重置行缓冲，重启 RX 中断 */
    rx_idx = 0;
    line_ready = 0;
    HAL_UART_Receive_IT(uart1, (uint8_t*)&rx_byte, 1);
}

/* ================================================================
 * 错误恢复
 * ================================================================ */

void UartCmd_RxErrorCallback(void)
{
    if (!line_ready) {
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
