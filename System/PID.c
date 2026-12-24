#include "PID.h"
#include <string.h>
#include <float.h>

/* 自己实现绝对值，避免额外依赖数学库 */
static float PID_Abs(float x)
{
    return (x < 0.0f) ? -x : x;
}

/* 初始化结构体：全部清零，输出/积分默认不限幅，并给可选参数一个可用初值 */
void PID_Init(PID_t *pid)
{
    memset(pid, 0, sizeof(PID_t));
    pid->OutMax = FLT_MAX;
    pid->OutMin = -FLT_MAX;
    pid->IntegralMax = FLT_MAX;
    pid->IntegralMin = -FLT_MAX;
    pid->DifferentialAlpha = 0.5f;
    pid->OutputOffsetThreshold = 0.5f;
}

/* 清除历史状态和输出，保留参数和配置 */
void PID_Clear(PID_t *pid)
{
    pid->Out = 0.0f;
    pid->Error0 = 0.0f;
    pid->Error1 = 0.0f;
    pid->Error2 = 0.0f;
    pid->ErrorInt = 0.0f;
    pid->DiffOut = 0.0f;
    pid->DiffOutLast = 0.0f;
    pid->OutDelta = 0.0f;
    pid->ActualLast = pid->Actual;
    pid->Started = 0u;
}

void PID_EnableOpt(PID_t *pid, uint8_t opt)
{
    pid->Option |= opt;
}

void PID_DisableOpt(PID_t *pid, uint8_t opt)
{
    pid->Option &= (uint8_t)(~opt);
}

/* ------------------------------ PID 计算 -------------------------------
 * 位置式默认公式与江协教程一致：
 *   Error1 = Error0;
 *   Error0 = Target - Actual;
 *   if (Ki != 0) ErrorInt += Error0; else ErrorInt = 0;
 *   Out = Kp * Error0 + Ki * ErrorInt + Kd * (Error0 - Error1);
 *   输出限幅
 * 在此基础上，可通过 Option 打开视频中的各项改进。
 * ---------------------------------------------------------------------- */
void PID_Update(PID_t *pid)
{
    float integral_rate = 1.0f;
    float previous_actual;

    /* 保存两次误差，供微分和增量式计算使用 */
    pid->Error2 = pid->Error1;
    pid->Error1 = pid->Error0;
    pid->Error0 = pid->Target - pid->Actual;

    previous_actual = pid->ActualLast;

    /* ========================= 增量式 PID ========================= */
    if ((pid->Option & PID_OPT_INCREMENTAL) != 0u)
    {
        /* ΔOut = Kp(e0-e1) + Ki*e0 + Kd(e0-2e1+e2) */
        pid->OutDelta = pid->Kp * (pid->Error0 - pid->Error1)
                      + pid->Ki * pid->Error0
                      + pid->Kd * (pid->Error0 - 2.0f * pid->Error1 + pid->Error2);

        /* 视频中增量式的 Out 是增量的累加；要纯增量直接读 OutDelta 即可 */
        pid->Out += pid->OutDelta;

        if (pid->Out > pid->OutMax) pid->Out = pid->OutMax;
        if (pid->Out < pid->OutMin) pid->Out = pid->OutMin;

        pid->ActualLast = pid->Actual;
        pid->Started = 1u;
        return;
    }

    /* ====================== 位置式 PID：积分 ====================== */
    if (pid->Ki != 0.0f)
    {
        /* 积分分离：误差过大时直接把积分清零（与视频中级联用法一致） */
        if (((pid->Option & PID_OPT_INTEGRAL_SEPARATION) != 0u) &&
            (PID_Abs(pid->Error0) > pid->IntegralSeparation))
        {
            pid->ErrorInt = 0.0f;
        }
        else
        {
            /* 变速积分：误差越大，积分累加得越慢 */
            if ((pid->Option & PID_OPT_VARIABLE_INTEGRAL) != 0u)
            {
                integral_rate = 1.0f / (pid->VariableIntegralC * PID_Abs(pid->Error0) + 1.0f);
            }
            pid->ErrorInt += integral_rate * pid->Error0;
        }
    }
    else
    {
        /* 不使用积分时清零，防止切换 Ki 时产生突变 */
        pid->ErrorInt = 0.0f;
    }

    /* 积分限幅：直接限制误差累加值 ErrorInt 的范围 */
    if ((pid->Option & PID_OPT_INTEGRAL_LIMIT) != 0u)
    {
        if (pid->ErrorInt > pid->IntegralMax) pid->ErrorInt = pid->IntegralMax;
        if (pid->ErrorInt < pid->IntegralMin) pid->ErrorInt = pid->IntegralMin;
    }

    /* ====================== 位置式 PID：微分 ====================== */
    pid->DiffOutLast = pid->DiffOut;

    if ((pid->Option & PID_OPT_DERIVATIVE_FIRST) != 0u)
    {
        /* 微分先行：只对实际值求微分，取负号抵消误差与实际值相反的斜率方向；
           第一次计算没有上一次实际值，微分项给 0，避免启动冲击 */
        if (pid->Started != 0u)
        {
            pid->DiffOut = -pid->Kd * (pid->Actual - previous_actual);
        }
        else
        {
            pid->DiffOut = 0.0f;
        }
    }
    else
    {
        pid->DiffOut = pid->Kd * (pid->Error0 - pid->Error1);
    }

    /* 不完全微分：一阶低通滤波，α 越小滤波越强 */
    if ((pid->Option & PID_OPT_INCOMPLETE_DERIVATIVE) != 0u)
    {
        pid->DiffOut = pid->DifferentialAlpha * pid->DiffOut
                     + (1.0f - pid->DifferentialAlpha) * pid->DiffOutLast;
    }

    /* ====================== 位置式 PID：求和 ====================== */
    pid->Out = pid->Kp * pid->Error0 + pid->Ki * pid->ErrorInt + pid->DiffOut;

    /* 输入死区：误差很小时不调控 */
    if (((pid->Option & PID_OPT_INPUT_DEADBAND) != 0u) &&
        (PID_Abs(pid->Error0) < pid->InputDeadband))
    {
        pid->Out = 0.0f;
    }

    /* 输出偏移：只要 PID 要求输出，就叠加一个固定量去跨过执行器死区 */
    if ((pid->Option & PID_OPT_OUTPUT_OFFSET) != 0u)
    {
        if (pid->Out > pid->OutputOffsetThreshold)
        {
            pid->Out += pid->OutputOffsetUp;
        }
        else if (pid->Out < -pid->OutputOffsetThreshold)
        {
            pid->Out -= pid->OutputOffsetDown;
        }
        else
        {
            pid->Out = 0.0f;
        }
    }

    /* 输出限幅：与视频一致，放在所有运算的最后 */
    if (pid->Out > pid->OutMax) pid->Out = pid->OutMax;
    if (pid->Out < pid->OutMin) pid->Out = pid->OutMin;

    pid->ActualLast = pid->Actual;
    pid->Started = 1u;
}
