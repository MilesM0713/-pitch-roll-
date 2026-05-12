#include "imu.h"
#include <string.h>
#include <stdio.h>   // snprintf

/* 接收环形缓冲区 */
#define RX_BUF_SIZE  512
static uint8_t rx_buf[RX_BUF_SIZE];
static volatile uint16_t rx_head = 0;
static volatile uint16_t rx_tail = 0;

static UART_HandleTypeDef *imu_uart;

/* 解析后的最新数据 */
static IMU_Data_t imu_data;
static uint8_t new_data_ready = 0;

/* ---------- 环形缓冲区操作 ---------- */
static inline uint8_t Buf_Read(uint8_t *byte) {
    if (rx_head != rx_tail) {
        *byte = rx_buf[rx_tail];
        rx_tail = (rx_tail + 1) % RX_BUF_SIZE;
        return 1;
    }
    return 0;
}

static inline void Buf_Write(uint8_t byte) {
    uint16_t next = (rx_head + 1) % RX_BUF_SIZE;
    if (next != rx_tail) {
        rx_buf[rx_head] = byte;
        rx_head = next;
    }
}

static inline uint8_t Buf_Available(void) {
    return (rx_head - rx_tail + RX_BUF_SIZE) % RX_BUF_SIZE;
}

/* ---------- 初始化 ---------- */
void IMU_Init(UART_HandleTypeDef *huart) {
    imu_uart = huart;
    rx_head = 0;
    rx_tail = 0;
    memset(&imu_data, 0, sizeof(imu_data));
    new_data_ready = 0;
    // 启动单字节中断接收
    uint8_t dummy;
    HAL_UART_Receive_IT(imu_uart, &dummy, 1);
}

/* ---------- 中断回调：将收到的字节送入缓冲区 ---------- */
void IMU_RxCallback(uint8_t byte) {
    Buf_Write(byte);
    // 重新使能中断（用静态变量保存接收缓冲指针）
    static uint8_t rx_byte;
    HAL_UART_Receive_IT(imu_uart, &rx_byte, 1);
}

/* ---------- 累加校验 ---------- */
static uint8_t VerifyChecksum(uint8_t *frame, uint8_t len) {
    uint8_t sum = 0;
    for (uint8_t i = 0; i < len - 1; i++) sum += frame[i];
    return (sum == frame[len - 1]);
}

/* ---------- 解析一帧数据 ---------- */
static void ParseFrame(uint8_t *frame, uint8_t cmd) {
    switch (cmd) {
        case IMU_FRAME_IMU: {   // 16字节
            imu_data.module_id = frame[2];
            imu_data.roll   = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch  = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw    = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            int32_t p; memcpy(&p, &frame[9], 4);
            imu_data.pressure = p / 100.0f;
            imu_data.temperature = (int16_t)(frame[14] << 8 | frame[13]) / 10.0f;
            imu_data.data_valid =
                IMU_DATA_VALID_ROLL | IMU_DATA_VALID_PITCH | IMU_DATA_VALID_YAW |
                IMU_DATA_VALID_PRESS | IMU_DATA_VALID_TEMP;
            new_data_ready = 1;
            break;
        }
        case IMU_FRAME_IMU_RAW: {   // 40字节
            imu_data.module_id = frame[2];
            imu_data.roll   = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch  = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw    = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            int32_t p; memcpy(&p, &frame[9], 4);
            imu_data.pressure = p / 100.0f;
            imu_data.temperature = (int16_t)(frame[14] << 8 | frame[13]) / 10.0f;
            imu_data.acc[0]  = (int16_t)(frame[16] << 8 | frame[15]) / 100.0f;
            imu_data.acc[1]  = (int16_t)(frame[18] << 8 | frame[17]) / 100.0f;
            imu_data.acc[2]  = (int16_t)(frame[20] << 8 | frame[19]) / 100.0f;
            imu_data.gyro[0] = (int16_t)(frame[22] << 8 | frame[21]) / 100.0f;
            imu_data.gyro[1] = (int16_t)(frame[24] << 8 | frame[23]) / 100.0f;
            imu_data.gyro[2] = (int16_t)(frame[26] << 8 | frame[25]) / 100.0f;
            imu_data.mag[0]  = (int16_t)(frame[28] << 8 | frame[27]) / 100.0f;
            imu_data.mag[1]  = (int16_t)(frame[30] << 8 | frame[29]) / 100.0f;
            imu_data.mag[2]  = (int16_t)(frame[32] << 8 | frame[31]) / 100.0f;
            imu_data.data_valid =
                IMU_DATA_VALID_ROLL | IMU_DATA_VALID_PITCH | IMU_DATA_VALID_YAW |
                IMU_DATA_VALID_PRESS | IMU_DATA_VALID_TEMP |
                IMU_DATA_VALID_ACC | IMU_DATA_VALID_GYRO | IMU_DATA_VALID_MAG;
            new_data_ready = 1;
            break;
        }
        case IMU_FRAME_CHAIN: {   // 130字节（仅取模块0的姿态）
            imu_data.module_id = frame[2];
            imu_data.roll  = (int16_t)(frame[4] << 8 | frame[3]) / 100.0f;
            imu_data.pitch = (int16_t)(frame[6] << 8 | frame[5]) / 100.0f;
            imu_data.yaw   = (int16_t)(frame[8] << 8 | frame[7]) / 100.0f;
            imu_data.data_valid =
                IMU_DATA_VALID_ROLL | IMU_DATA_VALID_PITCH | IMU_DATA_VALID_YAW;
            new_data_ready = 1;
            break;
        }
    }
}

/* ---------- 主解析函数 ---------- */
void IMU_Parse(void) {
    uint8_t byte;
    while (1) {
        if (Buf_Available() < 2) return;   // 至少需要帧头+命令
        // 搜索帧头 0xAB
        if (rx_buf[rx_tail] != 0xAB) {
            Buf_Read(&byte);   // 丢弃
            continue;
        }
        // 查看命令字（第二个字节）
        uint16_t pos = (rx_tail + 1) % RX_BUF_SIZE;
        uint8_t cmd = rx_buf[pos];
        uint8_t len = 0;
        if (cmd == IMU_FRAME_IMU)      len = 16;
        else if (cmd == IMU_FRAME_IMU_RAW) len = 40;
        else if (cmd == IMU_FRAME_CHAIN)   len = 130;
        else {
            Buf_Read(&byte);   // 未知协议，跳过0xAB
            continue;
        }
        // 数据是否够一帧
        if (Buf_Available() < len) return;
        // 读出帧到临时数组
        uint8_t frame[130];
        for (uint8_t i = 0; i < len; i++) {
            Buf_Read(&frame[i]);
        }
        // 再次验证帧头
        if (frame[0] != 0xAB || frame[1] != cmd) continue;
        // 校验
        if (!VerifyChecksum(frame, len)) continue;
        // 解析
        ParseFrame(frame, cmd);
    }
}

/* ---------- 获取数据 ---------- */
uint8_t IMU_GetData(IMU_Data_t *data) {
    if (new_data_ready) {
        *data = imu_data;
        new_data_ready = 0;
        return 1;
    }
    return 0;
}

/* ---------- 格式化打印到串口 ---------- */
void IMU_PrintData(IMU_Data_t *data, UART_HandleTypeDef *huart) {
    char buf[256];
    int len = 0;
    // 基础数据总是有效（如果协议包含的话）
    if (data->data_valid & IMU_DATA_VALID_ROLL) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Roll:%.2f Pitch:%.2f Yaw:%.2f ",
                       data->roll, data->pitch, data->yaw);
    }
    if (data->data_valid & IMU_DATA_VALID_PRESS) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Press:%.2fhPa ", data->pressure);
    }
    if (data->data_valid & IMU_DATA_VALID_TEMP) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Temp:%.1fC ", data->temperature);
    }
    if (data->data_valid & IMU_DATA_VALID_ACC) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Acc:%.3f,%.3f,%.3fg ",
                       data->acc[0], data->acc[1], data->acc[2]);
    }
    if (data->data_valid & IMU_DATA_VALID_GYRO) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Gyro:%.2f,%.2f,%.2f°/s ",
                       data->gyro[0], data->gyro[1], data->gyro[2]);
    }
    if (data->data_valid & IMU_DATA_VALID_MAG) {
        len += snprintf(buf + len, sizeof(buf) - len,
                       "Mag:%.4f,%.4f,%.4fGs ",
                       data->mag[0], data->mag[1], data->mag[2]);
    }
    len += snprintf(buf + len, sizeof(buf) - len, "\r\n");
    
    // 发送
    HAL_UART_Transmit(huart, (uint8_t *)buf, len, 100);
}