#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* ================================================================
 * PID 控制器 —— 用于二轴云台自稳
 *
 * 控制目标：驱动云台使 IMU 机体 Z 轴指向世界坐标系中的目标方向向量 T。
 * 原理：将目标向量 T 变换到机体坐标系，用旋转矩阵求误差角，
 *       两独立 PID 分别控制 roll 和 pitch 舵机，使误差收敛到 0。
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
 *           Gimbal_Stabilize(TARGET_X, TARGET_Y, TARGET_Z,
 *                            imu.roll, imu.pitch, imu.yaw, dt,
 *                            &roll_servo, &pitch_servo);
 *           Servo_SetAngle(pitch_servo);
 *           Servo2_SetAngle(roll_servo);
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
 * 二轴云台自稳：驱动机体 Z 轴指向目标向量
 *
 * 将世界坐标系中的目标方向向量 T，通过旋转矩阵变换到机体坐标系，
 * 用精确公式算出绕 body-x 和 body-y 所需旋转角作为误差，
 * 经 PID 输出后映射到舵机角度。
 *
 * @param target_x/y/z  世界坐标系中的目标方向向量（无需归一化，自动处理）
 * @param roll/pitch/yaw_deg  IMU 实测欧拉角（度）
 * @param dt            距离上次调用的时间间隔（秒）
 * @param roll_servo    输出：roll 舵机目标角度（0~180）
 * @param pitch_servo   输出：pitch 舵机目标角度（0~180）
 */
void Gimbal_Stabilize(float target_x, float target_y, float target_z,
                      float roll_deg, float pitch_deg, float yaw_deg,
                      float dt,
                      uint8_t *roll_servo, uint8_t *pitch_servo);

/**
 * 获取内部 PID 实例指针，用于运行时调整 PID 参数
 */
PID_t* Gimbal_GetRollPID(void);
PID_t* Gimbal_GetPitchPID(void);

/**
 * 在 main 初始化阶段调用，确保 PID 在首次 PID_Reset 前已初始化
 */
void Gimbal_Init(void);

/**
 * 重置滞回控制状态（目标切换时调用，防止短暂输出旧舵机角度）
 */
void Gimbal_ResetHysteresis(void);

#endif /* __PID_H */
