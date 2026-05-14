/**
 * @file    pid.c
 * @brief   PID 控制器及二轴云台自稳控制
 *
 * 控制策略：
 *   目标：IMU 机体 Z 轴始终朝上 → IMU roll = 0°, pitch = 0°
 *   方法：以 IMU 实测 roll/pitch 为反馈，两个独立 PID 分别驱动
 *         roll 舵机（绕世界X轴）和 pitch 舵机（绕世界Y轴）
 *   原理：当云台绕世界 X/Y 轴旋转时，IMU 的 roll/pitch 读数
 *         与舵机角度之间存在单调对应关系，闭环 PID 可直接收敛。
 */

#include "pid.h"

/* ================================================================
 * PID 参数（请根据实际机械特性调整）
 * ================================================================ */

/* roll 通道 PID（绕世界X轴） */
#define ROLL_KP         2.0f    /* 比例：越大响应越快，过大会震荡 */
#define ROLL_KI         0.05f   /* 积分：消除静差，过大会超调 */
#define ROLL_KD         0.1f    /* 微分：抑制震荡，过大会引入噪声 */

/* pitch 通道 PID（绕世界Y轴） */
#define PITCH_KP        2.0f
#define PITCH_KI        0.05f
#define PITCH_KD        0.1f

/* ── 限幅参数 ── */

#define SERVO_CENTER     90     /* 舵机中位（机械零位） */
#define SERVO_MIN         0     /* 舵机行程下限 */
#define SERVO_MAX       180     /* 舵机行程上限 */
#define OUTPUT_LIMIT     60     /* PID 最大纠偏角度（度），防止突变 */

#define INTEGRAL_LIMIT  200     /* 积分限幅，防饱和积分深度过大 */

/* ================================================================
 * 内部状态
 * ================================================================ */

static PID_t pid_roll;      /* roll 通道 PID */
static PID_t pid_pitch;     /* pitch 通道 PID */
static uint8_t initialized = 0;

/* ================================================================
 * PID 基础操作实现
 * ================================================================ */

/**
 * PID_Init — 初始化 PID 参数并清零内部状态
 */
void PID_Init(PID_t *pid, float kp, float ki, float kd,
              float out_min, float out_max)
{
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    pid->integral_max = INTEGRAL_LIMIT;

    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

/**
 * PID_Reset — 清零积分和微分缓存，不改变参数
 */
void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->output = 0.0f;
}

/**
 * PID_Update — 执行一次 PID 计算
 *
 *   u(t) = Kp * e(t) + Ki * ∫e(t)dt + Kd * de(t)/dt
 *
 *   - 积分项带抗饱和限幅（integral_max）
 *   - 输出限幅到 [out_min, out_max]
 *
 * @param error  目标值 - 测量值
 * @param dt     采样间隔（秒），必须 > 0
 * @return       控制输出量
 */
float PID_Update(PID_t *pid, float error, float dt)
{
    if (dt <= 0.0f)
        return pid->output;

    /* ── 比例项 ── */
    float p_term = pid->kp * error;

    /* ── 积分项（带抗饱和限幅） ── */
    pid->integral += error * dt;
    if (pid->integral >  pid->integral_max)
        pid->integral =  pid->integral_max;
    if (pid->integral < -pid->integral_max)
        pid->integral = -pid->integral_max;
    float i_term = pid->ki * pid->integral;

    /* ── 微分项 ── */
    float d_term = pid->kd * (error - pid->prev_error) / dt;
    pid->prev_error = error;

    /* ── 合成输出 ── */
    float output = p_term + i_term + d_term;

    /* ── 输出限幅 ── */
    if (output > pid->out_max) output = pid->out_max;
    if (output < pid->out_min) output = pid->out_min;

    pid->output = output;
    return output;
}

/* ================================================================
 * 云台自稳控制
 * ================================================================ */

/**
 * Gimbal_Stabilize — 由 IMU 角度算出舵机角度
 *
 * 控制律：
 *   误差 = 0° - 实测角度 （目标 Z 朝上时 roll = pitch = 0）
 *   PID 输出后叠加到舵机中位（90°）
 *
 *        舵机角度 = 90° + PID(误差)
 *
 * 由于 roll 舵机绕世界 X 轴旋转、pitch 舵机绕世界 Y 轴旋转，
 * 与 IMU 欧拉角的 roll/pitch 定义方向一致，因此直接纠偏即可收敛。
 */
void Gimbal_Stabilize(float roll_meas, float pitch_meas, float dt,
                      uint8_t *roll_servo, uint8_t *pitch_servo)
{
    /* 首次调用时初始化 PID */
    if (!initialized) {
        PID_Init(&pid_roll,  ROLL_KP,  ROLL_KI,  ROLL_KD,
                 -OUTPUT_LIMIT, OUTPUT_LIMIT);
        PID_Init(&pid_pitch, PITCH_KP, PITCH_KI, PITCH_KD,
                 -OUTPUT_LIMIT, OUTPUT_LIMIT);
        initialized = 1;
    }

    /* ── 计算误差 ──
     * 目标：roll = 0, pitch = 0（Z 轴朝上）
     * 误差 = 目标 - 测量 = -测量值          */
    float roll_err  = -roll_meas;
    float pitch_err = -pitch_meas;

    /* ── PID 计算 ──
     * 输出范围 [-OUTPUT_LIMIT, +OUTPUT_LIMIT] 度            */
    float roll_out  = PID_Update(&pid_roll,  roll_err,  dt);
    float pitch_out = PID_Update(&pid_pitch, pitch_err, dt);

    /* ── 映射到舵机角度 ──
     * 舵机中位 90° 对应机械零位（云台水平）
     * PID 输出为正 → 舵机向正角度方向转动                 */
    int r = (int)(SERVO_CENTER + roll_out);
    int p = (int)(SERVO_CENTER + pitch_out);

    /* ── 限幅到舵机行程 ── */
    if (r < SERVO_MIN) r = SERVO_MIN;
    if (r > SERVO_MAX) r = SERVO_MAX;
    if (p < SERVO_MIN) p = SERVO_MIN;
    if (p > SERVO_MAX) p = SERVO_MAX;

    *roll_servo  = (uint8_t)r;
    *pitch_servo = (uint8_t)p;
}

/* ── 获取内部 PID 指针，用于运行时调参 ── */

PID_t* Gimbal_GetRollPID(void)
{
    return &pid_roll;
}

PID_t* Gimbal_GetPitchPID(void)
{
    return &pid_pitch;
}
