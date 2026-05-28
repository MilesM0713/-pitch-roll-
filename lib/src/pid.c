/**
 * @file    pid.c
 * @brief   PID 控制器及二轴云台自稳控制
 *
 * 控制目标：让 IMU 机体 Z 轴指向世界坐标系中的目标向量 T。
 *
 * 方法：
 *   1. 由 IMU 欧拉角 (ψ, θ, φ) 计算旋转矩阵 R (body → world)
 *   2. 将目标向量 T̂ 变换到机体坐标系: T_body = Rᵀ · T̂ = [a, b, c]ᵀ
 *   3. 对当前 Z 轴 [0,0,1]ᵀ 施加小校正 R_x(α)·R_y(β)，令其等于 [a,b,c]ᵀ:
 *        β = arcsin(a)           绕 body-y → pitch 舵机
 *        α = atan2(-b, c)        绕 body-x → roll  舵机
 *   4. 两独立 PID 分别驱动误差到 0，输出映射到舵机角度
 *
 * 限制：
 *   - 二轴云台无法通过 X/Y 旋转达到仰角 >±90° 的目标，此时产生万向锁
 *   - 绕 Z 轴（偏航）完全自由不受控
 */

#include "pid.h"
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif
#define DEG_TO_RAD (M_PI / 180.0f)
#define RAD_TO_DEG (180.0f / M_PI)

/* ================================================================
 * PID 参数（请根据实际机械特性调整）
 * ================================================================ */

/* roll 通道 PID（绕 body-x 轴） */
#define ROLL_KP         2.0f    /* 比例：越大响应越快，过大会震荡 */
#define ROLL_KI         0.05f   /* 积分：消除静差，过大会超调 */
#define ROLL_KD         0.1f    /* 微分：抑制震荡，过大会引入噪声 */

/* pitch 通道 PID（绕 body-y 轴） */
#define PITCH_KP        2.0f
#define PITCH_KI        0.05f
#define PITCH_KD        0.1f

/* ── 限幅参数 ── */

#define SERVO_CENTER     90     /* 舵机中位（机械零位） */
#define SERVO_MIN         0     /* 舵机行程下限 */
#define SERVO_MAX       180     /* 舵机行程上限 */
#define OUTPUT_LIMIT     60     /* PID 最大纠偏角度（度），防止突变 */

#define INTEGRAL_LIMIT  200     /* 积分限幅，防饱和积分深度过大 */

/* ── 滞回控制 ── */

#define HYST_FREEZE_THRESH   1.0f   /* 冻结阈值（度）：误差幅值低于此值时冻结舵机 */
#define HYST_RELEASE_THRESH  2.0f   /* 释放阈值（度）：误差幅值超过此值恢复控制 */
                                     /* 双阈值防止临界点反复切换 */

#define IMU_PITCH_180_CORRECTION  1   /* 1=IMU 绕 pitch 轴翻转 180°, 0=正常安装 */

/* ================================================================
 * 内部状态
 * ================================================================ */

static PID_t pid_roll;      /* roll 通道 PID */
static PID_t pid_pitch;     /* pitch 通道 PID */
static uint8_t initialized = 0;

/* ── 滞回控制内部状态 ── */
static uint8_t  hyst_active = 0;          /* 1=正在冻结舵机输出 */
static uint8_t  last_roll_servo  = SERVO_CENTER;   /* 上次实际输出的舵机角度 */
static uint8_t  last_pitch_servo = SERVO_CENTER;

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
 * Gimbal_Stabilize — 驱动 Z 轴指向世界坐标系中的目标向量
 *
 * 对二轴云台（roll 绕 body-x, pitch 绕 body-y）给定任意目标方向，
 * 通过旋转矩阵将目标变换到机体坐标系，算出误差角闭环收敛。
 *
 * @param target_x/y/z  目标方向向量（世界坐标系，无需归一化）
 * @param roll/pitch/yaw_deg  IMU 实测欧拉角（度）
 * @param dt            采样间隔（秒）
 * @param roll_servo    输出 roll 舵机角度 0~180
 * @param pitch_servo   输出 pitch 舵机角度 0~180
 */
void Gimbal_Stabilize(float target_x, float target_y, float target_z,
                      float roll_deg, float pitch_deg, float yaw_deg,
                      float dt,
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

    /* ── 1. 归一化目标向量 ── */
    float len = sqrtf(target_x*target_x + target_y*target_y + target_z*target_z);
    if (len < 1e-6f) return;              /* 零向量，无法对齐 */
    float tx = target_x / len;
    float ty = target_y / len;
    float tz = target_z / len;

    /* ── 2. 欧拉角 → 弧度 ── */
    float r = roll_deg  * DEG_TO_RAD;
    float p = pitch_deg * DEG_TO_RAD;
    float y = yaw_deg  * DEG_TO_RAD;

    float cr = cosf(r), sr = sinf(r);
    float cp = cosf(p), sp = sinf(p);
    float cy = cosf(y), sy = sinf(y);

    /* ── 3. T_body = Rᵀ · T̂ ──
     *    R = R_z(y) · R_y(p) · R_x(r)
     *    Rᵀ 的三行 = R 的三列
     *
     *    a = R[0][0]·tx + R[1][0]·ty + R[2][0]·tz    (body-x 分量)
     *    b = R[0][1]·tx + R[1][1]·ty + R[2][1]·tz    (body-y 分量)
     *    c = R[0][2]·tx + R[1][2]·ty + R[2][2]·tz    (body-z 分量)
     *
     *    当 Z 已指向目标: T_body = [0, 0, 1]ᵀ        */
    float a = cy*cp * tx + sy*cp * ty + (-sp) * tz;
    float b = (cy*sp*sr - sy*cr) * tx
            + (sy*sp*sr + cy*cr) * ty
            + (cp*sr) * tz;
    float c = (cy*sp*cr + sy*sr) * tx
            + (sy*sp*cr - cy*sr) * ty
            + (cp*cr) * tz;

#if IMU_PITCH_180_CORRECTION
    /* 补偿 IMU 绕 pitch 轴 180° 物理旋转:
       R_body→world = R_imu→world · Ry(180°)
       T_body = Ry(180°) · [a,b,c]ᵀ = [-a, b, -c]ᵀ   */
    a = -a;
    c = -c;
#endif

    /* ── 4. 误差角 ──
     *    对 Z 轴施加 R_x(α)·R_y(β) 后应指向 T_body:
     *      [sinβ, -sinα·cosβ, cosα·cosβ]ᵀ = [a, b, c]ᵀ
     *    →
     *      β = arcsin(a)            绕 body-y（pitch 舵机）
     *      α = atan2(-b, c)         绕 body-x（roll  舵机）
     *
     *    转换为度，保持与 PID 参数（度域调优）兼容      */
    /* 钳位 a 到 [-1,1]，防止浮点累积误差导致 asinf 返回 NaN */
    if (a > 1.0f) a = 1.0f;
    else if (a < -1.0f) a = -1.0f;
    float pitch_err = asinf(a) * RAD_TO_DEG;
    float roll_err  =  atan2f(-b, c) * RAD_TO_DEG;

    /* ── 4a. 滞回控制 ──
     *    当误差幅值很小时冻结舵机输出，避免天线板微小抖动。
     *    双阈值设计：进入冻结后需误差超过释放阈值才恢复，
     *    防止在临界点反复切换。
     *    退出滞回时重置 PID 微分缓存，防止导数突变。     */
    {
        float err_mag = sqrtf(roll_err * roll_err + pitch_err * pitch_err);

        if (hyst_active) {
            if (err_mag > HYST_RELEASE_THRESH) {
                hyst_active = 0;
                /* 重置微分缓存，避免恢复瞬间的导数尖峰 */
                pid_roll.prev_error  = roll_err;
                pid_pitch.prev_error = pitch_err;
            } else {
                *roll_servo  = last_roll_servo;
                *pitch_servo = last_pitch_servo;
                return;
            }
        } else {
            if (err_mag < HYST_FREEZE_THRESH) {
                hyst_active = 1;
                *roll_servo  = last_roll_servo;
                *pitch_servo = last_pitch_servo;
                return;
            }
        }
    }

    /* ── 5. PID 计算 ── */
    float roll_out  = PID_Update(&pid_roll,  roll_err,  dt);
    float pitch_out = PID_Update(&pid_pitch, pitch_err, dt);

    /* ── 6. 映射到舵机角度 ──
     *    舵机中位 90° 对应机械零位                        */
    int r_servo = (int)(SERVO_CENTER + roll_out);
    int p_servo = (int)(SERVO_CENTER + pitch_out);

    /* ── 7. 限幅到舵机行程 ── */
    if (r_servo < SERVO_MIN) r_servo = SERVO_MIN;
    if (r_servo > SERVO_MAX) r_servo = SERVO_MAX;
    if (p_servo < SERVO_MIN) p_servo = SERVO_MIN;
    if (p_servo > SERVO_MAX) p_servo = SERVO_MAX;

    /* ── 保存供滞回冻结时使用 ── */
    last_roll_servo  = (uint8_t)r_servo;
    last_pitch_servo = (uint8_t)p_servo;

    *roll_servo  = (uint8_t)r_servo;
    *pitch_servo = (uint8_t)p_servo;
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

void Gimbal_ResetHysteresis(void)
{
    hyst_active = 0;
    last_roll_servo  = SERVO_CENTER;
    last_pitch_servo = SERVO_CENTER;
}

void Gimbal_Init(void)
{
    if (initialized) return;
    PID_Init(&pid_roll,  ROLL_KP,  ROLL_KI,  ROLL_KD,
             -OUTPUT_LIMIT, OUTPUT_LIMIT);
    PID_Init(&pid_pitch, PITCH_KP, PITCH_KI, PITCH_KD,
             -OUTPUT_LIMIT, OUTPUT_LIMIT);
    initialized = 1;
}
