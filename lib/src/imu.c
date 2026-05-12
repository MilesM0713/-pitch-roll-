#include "imu.h"
#include "string.h"

/* 接收环形缓冲区 */
#define RX_BUF_SIZE    512
static uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;   /* 写入位置 */
static volatile uint16_t rx_tail = 0;   /* 读取位置 */

static UART_HandleTypeDef *imu_uart;

/* 解析后的最新数据 */
static IMU_Data_t imu_data;
static uint8_t new_data_ready = 0;

/* 内部函数：从缓冲区读一字节，成功返回1 */
static uint8_t Buf_Read(uint8_t *byte) {
    if (rx_head != rx_tail) {
        *byte = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
        return 1;
    }
    return 0;
}

/* 内部函数：查看缓冲区中从当前 tail 开始的偏移字节（不取走） */
static uint8_t Buf_Peek(uint16_t offset, uint8_t *byte) {
    uint16_t pos = (rx_tail + offset) % RX_BUF_SIZE;
    uint16_t head = rx_head;
    /* 判断是否有足够数据 */
    if (head >= rx_tail) {
        if (pos >= head) return 0;
    } else {
        if (pos >= head && pos < rx_tail) return 0;
    }
    *byte = rx_buf[pos];
    return 1;
}

/* 内部函数：跳过缓冲区中若干字节 */
static void Buf_Skip(uint16_t len) {
    rx_tail = (rx_tail + len) % RX_BUF_SIZE;
}

/* 初始化 */
void IMU_Init(UART_HandleTypeDef *huart) {
    imu_uart = huart;
    rx_head = 0;
    rx_tail = 0;
    memset(&imu_data, 0, sizeof(imu_data));
    new_data_ready = 0;
    /* 启动中断接收一个字节 */
    uint8_t dummy;
    HAL_UART_Receive_IT(imu_uart, &dummy, 1);
}

/* USART 接收中断回调（需在 HAL_UART_RxCpltCallback 中调用） */
void IMU_RxCallback(uint8_t data) {
    uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
    if (next != rx_tail) { /* 未满 */
        rx_buf[rx_head] = data;
        rx_head = next;
    }
    /* 重新启动中断接收 */
    HAL_UART_Receive_IT(imu_uart, &data, 1);
}

/* 计算校验和并验证 */
static uint8_t VerifyChecksum(uint8_t *frame, uint8_t len) {
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len - 1; i++) {
        sum += frame[i];
    }
    return (sum == frame[len - 1]);
}

/* 解析帧数据 */
static void ParseFrame(uint8_t *frame, uint8_t cmd) {
    switch (cmd) {
        case IMU_FRAME_IMU: /* 16字节 */
        {
            imu_data.module_id = frame[2];
            imu_data.roll   = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch  = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw    = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            int32_t p; memcpy(&p, &frame[9], 4);
            imu_data.pressure = p / 100.0f;
            imu_data.temperature = (int16_t)(frame[14] << 8 | frame[13]) / 10.0f;
            imu_data.data_valid = IMU_DATA_VALID_ROLL |
                                  IMU_DATA_VALID_PITCH |
                                  IMU_DATA_VALID_YAW |
                                  IMU_DATA_VALID_PRESS |
                                  IMU_DATA_VALID_TEMP;
            new_data_ready = 1;
            break;
        }
        case IMU_FRAME_IMU_RAW: /* 40字节 */
        {
            imu_data.module_id = frame[2];
            imu_data.roll   = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch  = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw    = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            int32_t p; memcpy(&p, &frame[9], 4);
            imu_data.pressure = p / 100.0f;
            imu_data.temperature = (int16_t)(frame[14] << 8 | frame[13]) / 10.0f;
            imu_data.acc[0] = (int16_t)(frame[16] << 8 | frame[15]) / 100.0f;
            imu_data.acc[1] = (int16_t)(frame[18] << 8 | frame[17]) / 100.0f;
            imu_data.acc[2] = (int16_t)(frame[20] << 8 | frame[19]) / 100.0f;
            imu_data.gyro[0]= (int16_t)(frame[22] << 8 | frame[21]) / 100.0f;
            imu_data.gyro[1]= (int16_t)(frame[24] << 8 | frame[23]) / 100.0f;
            imu_data.gyro[2]= (int16_t)(frame[26] << 8 | frame[25]) / 100.0f;
            imu_data.mag[0] = (int16_t)(frame[28] << 8 | frame[27]) / 100.0f;
            imu_data.mag[1] = (int16_t)(frame[30] << 8 | frame[29]) / 100.0f;
            imu_data.mag[2] = (int16_t)(frame[32] << 8 | frame[31]) / 100.0f;
            imu_data.data_valid = IMU_DATA_VALID_ROLL |
                                  IMU_DATA_VALID_PITCH |
                                  IMU_DATA_VALID_YAW |
                                  IMU_DATA_VALID_PRESS |
                                  IMU_DATA_VALID_TEMP |
                                  IMU_DATA_VALID_ACC |
                                  IMU_DATA_VALID_GYRO |
                                  IMU_DATA_VALID_MAG;
            new_data_ready = 1;
            break;
        }
        case IMU_FRAME_CHAIN: /* 130字节，本例暂仅解析模块0，可自行扩展 */
        {
            /* 简单提取第一个模块的姿态 */
            imu_data.module_id = frame[2];
            imu_data.roll  = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw   = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            imu_data.data_valid = IMU_DATA_VALID_ROLL |
                                  IMU_DATA_VALID_PITCH |
                                  IMU_DATA_VALID_YAW;
            new_data_ready = 1;
            break;
        }
        default:
            break;
    }
}

/* 主解析函数 */
void IMU_Parse(void) {
    uint8_t byte;
    /* 搜索帧头 0xAB */
    while (1) {
        if (!Buf_Peek(0, &byte)) return;
        if (byte == 0xAB) break;
        /* 不是帧头则丢弃1字节 */
        Buf_Read(&byte);
    }
    /* 查看第二个字节 */
    if (!Buf_Peek(1, &byte)) return;
    uint8_t cmd = byte;
    uint8_t frame_len = 0;
    if (cmd == IMU_FRAME_IMU)      frame_len = 16;
    else if (cmd == IMU_FRAME_IMU_RAW) frame_len = 40;
    else if (cmd == IMU_FRAME_CHAIN)   frame_len = 130;
    else {
        /* 未知协议，丢弃帧头后重新搜索 */
        Buf_Read(&byte); /* 丢弃 0xAB */
        return;
    }
    /* 检查缓冲区数据是否够一帧 */
    if ((rx_head - rx_tail + RX_BUF_SIZE) % RX_BUF_SIZE < frame_len) {
        return; /* 数据不足，等待 */
    }
    /* 读出整帧到临时数组 */
    uint8_t frame[130]; /* 按最大长度 */
    for (uint8_t i = 0; i < frame_len; i++) {
        Buf_Read(&frame[i]);
    }
    /* 再次确认帧头（因为 Buf_Peek 后数据可能已变化） */
    if (frame[0] != 0xAB || frame[1] != cmd) {
        return; /* 舍弃 */
    }
    /* 校验 */
    if (!VerifyChecksum(frame, frame_len)) {
        return; /* 校验错误 */
    }
    /* 解析 */
    ParseFrame(frame, cmd);
}

/* 获取最新数据 */
uint8_t IMU_GetData(IMU_Data_t *data) {
    if (new_data_ready) {
        *data = imu_data;
        new_data_ready = 0;
        return 1;
    }
    return 0;
}