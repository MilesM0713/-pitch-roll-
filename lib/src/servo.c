/**
 * @file    servo.c
 * @brief   PWM舵机驱动（基于HAL库）
 * @note    定时器时钟频率 = 72MHz (默认)
 *          舵机信号周期: 20ms (50Hz)
 *          脉宽映射: 0.5ms(0°) ~ 2.5ms(180°)
 */

#include "../inc/servo.h"

/* 全局句柄，需在 main.c 中通过 MX_TIMx_Init() 初始化 */
extern TIM_HandleTypeDef htim2; // 使用TIM2_CH1，根据实际硬件修改

/* 定时器参数（根据定时器时钟频率调整） */
#define TIM_CLK             72000000  // 72MHz (默认STM32F1/F4主频)
#define PWM_FREQ            50        // 舵机频率50Hz (周期20ms)
/*
 * ARR值计算：ARR = (TIM_CLK / (PSC + 1) / PWM_FREQ) - 1
 * 若 PSC = 72-1，则 ARR = (72M / 72 / 50) - 1 = 20000 - 1 = 19999
 * 一个计数值对应 1us
 */
#define PSC_VALUE           (72 - 1)
#define ARR_VALUE           (20000 - 1)

/* 脉宽边界(单位：us) */
#define MIN_PULSE_WIDTH     500   // 0.5ms -> 0°
#define MAX_PULSE_WIDTH     2500  // 2.5ms -> 180°

/* 对应比较寄存器的边界值（等于脉宽us值，因为1计数值=1us） */
#define CCR_MIN             500
#define CCR_MAX             2500

/**
 * @brief  初始化PWM输出（需在main函数初始化阶段调用）
 * @param  无
 * @retval 无
 * @note   请确保对应GPIO和定时器时钟已使能，并正确配置了 MX_TIM2_Init()
 *         本函数仅用于设置参数，实际操作在 HAL_TIM_PWM_Start() 时生效
 */
void Servo_Init(void)
{
    // 建议在main.c的初始化部分调用，或直接在此处开启PWM
    // 开启PWM输出通道
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
}

/**
 * @brief  设置舵机角度 (0° ~ 180°)
 * @param  angle: 目标角度，范围0~180
 * @retval 无
 * @note   超出范围将被限制到边界值
 */
void Servo_SetAngle(uint8_t angle)
{
    uint32_t pulse;

    // 限制角度范围
    if (angle > 180) angle = 180;

    // 线性映射：pulse = MIN + (MAX - MIN) * angle / 180
    pulse = CCR_MIN + (uint32_t)(CCR_MAX - CCR_MIN) * angle / 180;

    // 设置比较值
    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse);
}

/**
 * @brief  直接设置脉宽（微秒）
 * @param  pulse_us: 脉宽，单位微秒，有效范围500~2500
 * @retval 无
 * @note   可精细控制，超限会被强制限制
 */
void Servo_SetPulse(uint16_t pulse_us)
{
    if (pulse_us < MIN_PULSE_WIDTH) pulse_us = MIN_PULSE_WIDTH;
    if (pulse_us > MAX_PULSE_WIDTH) pulse_us = MAX_PULSE_WIDTH;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, pulse_us);
}

/**
 * @brief  停止PWM输出
 * @param  无
 */
void Servo_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_1);
}

/* 新增通道2（TIM2_CH2） */
void Servo2_Init(void)
{
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
}

void Servo2_SetAngle(uint8_t angle)
{
    uint32_t pulse;

    if (angle > 180) angle = 180;

    pulse = CCR_MIN + (uint32_t)(CCR_MAX - CCR_MIN) * angle / 180;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse);
}

void Servo2_SetPulse(uint16_t pulse_us)
{
    if (pulse_us < MIN_PULSE_WIDTH) pulse_us = MIN_PULSE_WIDTH;
    if (pulse_us > MAX_PULSE_WIDTH) pulse_us = MAX_PULSE_WIDTH;

    __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_2, pulse_us);
}

void Servo2_Stop(void)
{
    HAL_TIM_PWM_Stop(&htim2, TIM_CHANNEL_2);
}