#ifndef __PID_H
#define __PID_H

#include <stdint.h>

/* ============================== 通用 PID 模块 ==============================
 * 写法与江协科技《PID入门教程》一致：
 *   1. 在结构体中填写 Target（目标值）、Actual（实际值）、Kp/Ki/Kd、OutMax/OutMin；
 *   2. 每个控制周期调用一次 PID_Update(&pid)；
 *   3. 计算结果直接取 pid.Out。
 *
 * 基本公式（位置式）：
 *   Error0  = Target - Actual
 *   Out     = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1)
 *
 * 视频里的位置式、增量式以及各种改进都可以用这一个模块完成：
 *   - 只设 Kp                 -> P
 *   - 设 Kp、Ki，Kd 为 0      -> PI
 *   - 设 Kp、Kd，Ki 为 0      -> PD
 *   - Kp、Ki、Kd 都设          -> PID
 *   - 默认                     -> 位置式 PID
 *   - 打开 PID_OPT_INCREMENTAL -> 增量式 PID
 *   - 打开下面的其它选项位     -> 积分限幅、积分分离、变速积分、微分先行、
 *                                不完全微分、输出偏移、输入死区
 *   - 多个 PID_t 独立使用       -> 单环、双环（串级）或多环控制
 *
 * 注意：PID_Update 使用的是视频中的离散公式，没有在公式里乘除采样周期。
 *       如果参数是按连续域整定的，应换算为：Ki = Ki连续 * T，Kd = Kd连续 / T。
 *       另外，进阶选项只作用于位置式；增量式直接使用当前误差和历史误差计算。
 * ========================================================================= */

/* --------------------------- 算法选项（Option） --------------------------- */
#define PID_OPT_INTEGRAL_LIMIT          (1u << 0)  /* 积分限幅：ErrorInt 限制在 [IntegralMin, IntegralMax] */
#define PID_OPT_INTEGRAL_SEPARATION     (1u << 1)  /* 积分分离：|Error0| > IntegralSeparation 时清零积分 */
#define PID_OPT_VARIABLE_INTEGRAL       (1u << 2)  /* 变速积分：积分速度 k = 1 / (VariableIntegralC*|e| + 1) */
#define PID_OPT_DERIVATIVE_FIRST        (1u << 3)  /* 微分先行：D = -Kd * (Actual - ActualLast) */
#define PID_OPT_INCOMPLETE_DERIVATIVE   (1u << 4)  /* 不完全微分：D = α*D本次 + (1-α)*D上次 */
#define PID_OPT_OUTPUT_OFFSET           (1u << 5)  /* 输出偏移：输出不为 0 时叠加固定偏移，克服静摩擦 */
#define PID_OPT_INPUT_DEADBAND          (1u << 6)  /* 输入死区：|Error0| < InputDeadband 时输出 0 */
#define PID_OPT_INCREMENTAL             (1u << 7)  /* 增量式：Out 累加增量，本周期增量见 OutDelta */

/* ------------------------------ PID 结构体 -------------------------------- */
typedef struct
{
    /* ---- 以下字段与江协教程中的 PID 结构体保持一致的写法 ---- */
    float Target;          /* 目标值 */
    float Actual;          /* 实际值（反馈值） */
    float Out;             /* PID 输出（增量式时为累加后的控制量） */

    float Kp;              /* 比例系数 */
    float Ki;              /* 积分系数 */
    float Kd;              /* 微分系数 */

    float Error0;          /* 本次误差 */
    float Error1;          /* 上次误差 */
    float ErrorInt;        /* 误差积分（累加值，还没有乘 Ki） */

    float OutMax;          /* 输出上限 */
    float OutMin;          /* 输出下限 */

    /* ---- 扩展状态与进阶算法参数 ---- */
    float Error2;          /* 上上次误差（增量式需要） */
    float ActualLast;      /* 上次实际值（微分先行需要） */
    float DiffOut;         /* 本次微分项输出（调试观察用） */
    float DiffOutLast;     /* 上次微分项输出（不完全微分需要） */
    float OutDelta;        /* 增量式本周期的增量 ΔOut */

    uint8_t Option;        /* 算法选项：PID_OPT_xxx 按位或 */
    uint8_t Started;       /* 是否已经执行过至少一次计算（用于微分先行首拍） */

    float IntegralMax;     /* 积分上限，配合 PID_OPT_INTEGRAL_LIMIT */
    float IntegralMin;     /* 积分下限，配合 PID_OPT_INTEGRAL_LIMIT */
    float IntegralSeparation; /* 积分分离阈值，配合 PID_OPT_INTEGRAL_SEPARATION */
    float VariableIntegralC;  /* 变速积分系数 C，配合 PID_OPT_VARIABLE_INTEGRAL */

    float DifferentialAlpha;  /* 不完全微分系数 α，0~1，越小滤波越强 */
    float OutputOffsetUp;     /* 正向输出偏移量 */
    float OutputOffsetDown;   /* 反向输出偏移量 */
    float OutputOffsetThreshold; /* 输出偏移的零点阈值，|Out| 不超过它时输出按 0 处理 */
    float InputDeadband;      /* 输入死区阈值 */
} PID_t;

/* -------------------------------- 接口 ----------------------------------- */
/* 初始化：清零结构体并设置默认限幅（输出和积分默认不限幅） */
void PID_Init(PID_t *pid);

/* 清除历史状态和输出：不清除 Kp/Ki/Kd、限幅值、Target、Option 等配置 */
void PID_Clear(PID_t *pid);

/* 打开 / 关闭某个（或某几个）算法选项，可一次传入多个 PID_OPT_xxx 的按位或 */
void PID_EnableOpt(PID_t *pid, uint8_t opt);
void PID_DisableOpt(PID_t *pid, uint8_t opt);

/* 执行一次 PID 计算：先填好 Target 和 Actual，再调用；结果在 Out（及 OutDelta）中 */
void PID_Update(PID_t *pid);

#endif
