#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* ================================================================
 * PID 控制器 —— 用于二轴云台自稳
 *
 * 使用方式（在 main.c 主循环中调用）：
 *
 *   #include "pid.h"
 *   #include "imu.h"
 *   #include "servo.h"
 *
 *   IMU_Data_t imu;
 *   uint32_t last_tick = HAL_GetTick();
 *
 *   while (1) {
 *       IMU_Parse();
 *       if (IMU_GetData(&imu)) {
 *           uint32_t now = HAL_GetTick();
 *           float dt = (now - last_tick) / 1000.0f;
 *           last_tick = now;
 *
 *           uint8_t roll_servo, pitch_servo;
 *           Gimbal_Stabilize(imu.roll, imu.pitch, dt,
 *                            &roll_servo, &pitch_servo);
 *           Servo_SetAngle(pitch_servo);   // CH1 → pitch 舵机（绕世界Y轴）
 *           Servo2_SetAngle(roll_servo);   // CH2 → roll  舵机（绕世界X轴）
 *       }
 *   }
 * ================================================================ */

/**
 * PID 控制器结构体
 * 支持比例、积分（带抗饱和）、微分
 */
typedef struct {
    /* ── 用户可调参数 ── */
    float kp;           /* 比例增益 */
    float ki;           /* 积分增益 */
    float kd;           /* 微分增益 */

    /* ── 内部状态 ── */
    float integral;     /* 积分累加值 */
    float prev_error;   /* 上一次误差（用于微分计算） */

    /* ── 限幅 ── */
    float out_min;      /* 输出下限 */
    float out_max;      /* 输出上限 */
    float integral_max; /* 积分限幅（抗饱和） */

    float output;       /* 最近一次输出值（只读） */
} PID_t;

/* ── PID 基础操作 ── */

void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max);
void PID_Reset(PID_t *pid);
float PID_Update(PID_t *pid, float error, float dt);

/* ── 云台自稳控制 ── */

/**
 * 云台自稳：根据 IMU 实测 roll/pitch 计算出舵机角度
 *
 * @param roll_meas    IMU 实测 roll 角（度）
 * @param pitch_meas   IMU 实测 pitch 角（度）
 * @param dt           距离上次调用的时间间隔（秒）
 * @param roll_servo   输出：roll 舵机目标角度（0~180）
 * @param pitch_servo  输出：pitch 舵机目标角度（0~180）
 */
void Gimbal_Stabilize(float roll_meas, float pitch_meas, float dt,
                      uint8_t *roll_servo, uint8_t *pitch_servo);

/**
 * 获取内部 PID 实例指针，用于运行时调整 PID 参数
 */
PID_t* Gimbal_GetRollPID(void);
PID_t* Gimbal_GetPitchPID(void);

#endif /* __PID_H */
