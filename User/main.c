#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Key.h"
#include "openmv.h"
#include "Servo.h"
#include "PID.h"

/* ============================== 串级 PID 说明 ==============================
 *
 *                      像素偏差 pos_error
 *                              |
 *                   +----------v----------+
 *                   |  外环：位置环       |  输出：目标角速度 vel_ref (deg/s)
 *                   |  PID_t pos          |
 *                   +----------+----------+
 *                              |
 *                   +----------v----------+
 *                   |  内环：速度环       |  输出：舵机角速度指令 speed_cmd (deg/s)
 *                   |  PID_t vel          |
 *                   +----------+----------+
 *                              |
 *                     角度积分：angle += speed_cmd * dt
 *                              |
 *                         Servo_SetAngle
 *
 * 外环用通用 PID 计算时取 Target = 0、Actual = -pos_error，于是
 * Error0 = Target - Actual = pos_error，与原来“x_err > 0 时 Servo1 角度增大”
 * 的方向保持一致。
 * 内环的速度反馈用“上一周期舵机角度指令的变化率”估算（舵机没有编码器）。
 * 两个环各是一个独立的 PID_t，PID 算法、参数和选项全部在 System/PID.c 中。
 * ========================================================================= */

/* ---------------------------- 控制周期 ---------------------------- */
/* 沿用原工程的 0.005f；当前 main 循环里是 Delay_ms(3)。
   如果按实际 3ms 计算，可改为 0.003f（Ki、Kd 和速度反馈都会随 dt 换算）。 */
#define CTRL_DT_S                 0.005f

/* 连续这么多控制周期没有收到 OpenMV 帧，就认为相机离线/休眠，停止转动 */
#define VISION_TIMEOUT_TICKS      20u      /* 20 * 5ms = 100ms */

/* ------------------------- 外环：位置环参数 ------------------------ */
/* PID_Update 采用视频中的离散公式，参数已换算为离散系数：
 *   Ki离散 = Ki连续 * T，Kd离散 = Kd连续 / T；Kp 不变。 */
#define POS_KP_X                  0.40f    /* [deg/s] / 像素 */
#define POS_KI_X                  (0.05f * CTRL_DT_S)   /* 连续域为 0.05 [deg/s]/(像素*s) */
#define POS_KD_X                  0.0f
#define POS_KP_Y                  0.40f
#define POS_KI_Y                  (0.05f * CTRL_DT_S)
#define POS_KD_Y                  0.0f

/* 位置死区：偏差在这个范围内认为已对准中心（与原代码相同） */
#define POS_DEADBAND_X            5.0f
#define POS_DEADBAND_Y            5.0f

/* 外环输出（目标角速度）上限，同时也是内环输出上限 */
#define VEL_MAX_X                 60.0f    /* deg/s */
#define VEL_MAX_Y                 40.0f    /* deg/s */

/* ------------------------- 内环：速度环参数 ------------------------ */
#define VEL_KP_X                  0.50f
#define VEL_KI_X                  (20.0f * CTRL_DT_S)   /* 连续域为 20 (deg/s)/deg */
#define VEL_KD_X                  0.0f
#define VEL_KP_Y                  0.50f
#define VEL_KI_Y                  (20.0f * CTRL_DT_S)
#define VEL_KD_Y                  0.0f

/* 舵机角度限幅，与改动前的运动范围一致 */
#define ANGLE_X_MIN               0.0f
#define ANGLE_X_MAX               180.0f
#define ANGLE_Y_MIN               0.0f
#define ANGLE_Y_MAX               80.0f

/* 单个云台轴的串级控制状态（应用层数据，PID 算法本身在 System/PID.c） */
typedef struct
{
    PID_t pos;             /* 外环：位置环 */
    PID_t vel;             /* 内环：速度环 */

    float angle;           /* 当前下发给舵机的角度 (deg) */
    float prev_angle;      /* 上一周期下发的角度 (deg)，用于估算角速度 */

    float angle_min;
    float angle_max;
    float vel_max;
    float deadband;
} Gimbal_Axis_t;

/* 全局变量，方便在调试器里观察（不参与外部模块调用） */
int16_t x_err = 0;         /* 横向像素偏差：中心 X - 目标 X */
int16_t y_err = 0;         /* 纵向像素偏差：目标 Y - 中心 Y */

static Gimbal_Axis_t axis_x;
static Gimbal_Axis_t axis_y;

/* 配置一个轴的两个 PID。积分限幅取“积分项最大不超过最大角速度”，
   与原代码中把积分项限制在 ±vel_max 的抗饱和思路一致。 */
static void Gimbal_Axis_Init(Gimbal_Axis_t *axis,
                             float angle, float angle_min, float angle_max,
                             float vel_max, float deadband,
                             float pos_kp, float pos_ki, float pos_kd,
                             float vel_kp, float vel_ki, float vel_kd)
{
    axis->angle = angle;
    axis->prev_angle = angle;
    axis->angle_min = angle_min;
    axis->angle_max = angle_max;
    axis->vel_max = vel_max;
    axis->deadband = deadband;

    /* 外环：输入像素偏差，输出目标角速度 */
    PID_Init(&axis->pos);
    axis->pos.Kp = pos_kp;
    axis->pos.Ki = pos_ki;
    axis->pos.Kd = pos_kd;
    axis->pos.OutMin = -vel_max;
    axis->pos.OutMax = vel_max;
    if (pos_ki != 0.0f)
    {
        axis->pos.IntegralMax = vel_max / pos_ki;
        axis->pos.IntegralMin = -axis->pos.IntegralMax;
        PID_EnableOpt(&axis->pos, PID_OPT_INTEGRAL_LIMIT);
    }

    /* 内环：输入角速度误差，输出舵机角速度指令 */
    PID_Init(&axis->vel);
    axis->vel.Kp = vel_kp;
    axis->vel.Ki = vel_ki;
    axis->vel.Kd = vel_kd;
    axis->vel.OutMin = -vel_max;
    axis->vel.OutMax = vel_max;
    if (vel_ki != 0.0f)
    {
        axis->vel.IntegralMax = vel_max / vel_ki;
        axis->vel.IntegralMin = -axis->vel.IntegralMax;
        PID_EnableOpt(&axis->vel, PID_OPT_INTEGRAL_LIMIT);
    }
}

/* ------------------- 单个轴的串级 PID 计算（每周期调用） -------------------
 * pos_error : 该轴的目标像素偏差（已经带好方向符号）
 * dt        : 控制周期 (s)
 * 返回值    : 本周期应下发给舵机的角度 (deg)
 * ------------------------------------------------------------------------ */
static float Gimbal_Axis_Update(Gimbal_Axis_t *axis, float pos_error, float dt)
{
    float vel_ref;
    float speed_cmd;
    float next_angle;
    uint8_t at_limit = 0u;

    /* ===================== 外环：位置环 ===================== */
    if (pos_error >= -axis->deadband && pos_error <= axis->deadband)
    {
        /* 目标已在中心死区内：清外环积分并把目标速度设为 0，防止来回抖 */
        PID_Clear(&axis->pos);
        vel_ref = 0.0f;
    }
    else
    {
        /* 让 Error0 = Target - Actual = 0 - (-pos_error) = pos_error */
        axis->pos.Target = 0.0f;
        axis->pos.Actual = -pos_error;
        PID_Update(&axis->pos);
        vel_ref = axis->pos.Out;
    }

    /* 外环输出已在 PID 中限幅为 ±vel_max */
    axis->vel.Target = vel_ref;

    /* ===================== 内环：速度环 ===================== */
    /* 没有编码器：用上一周期舵机角度指令的变化率作为速度反馈 (deg/s)。
       以后有编码器/陀螺仪时，把这里替换成实测角速度即可。 */
    axis->vel.Actual = (axis->angle - axis->prev_angle) / dt;
    PID_Update(&axis->vel);
    speed_cmd = axis->vel.Out;

    /* 舵机本质上是位置执行器：对角速度指令积分得到角度指令，
       通过不断更新角度指令让舵机按目标速度平滑转动 */
    next_angle = axis->angle + speed_cmd * dt;

    if (next_angle > axis->angle_max)
    {
        next_angle = axis->angle_max;
        at_limit = 1u;
    }
    else if (next_angle < axis->angle_min)
    {
        next_angle = axis->angle_min;
        at_limit = 1u;
    }

    if (at_limit != 0u)
    {
        /* 到达限位：清两个环的积分和历史状态，防止继续向限位方向累积 */
        PID_Clear(&axis->vel);
        PID_Clear(&axis->pos);
    }

    axis->prev_angle = axis->angle;
    axis->angle = next_angle;
    return axis->angle;
}

int main(void)
{
    uint16_t last_key;
    uint16_t vision_timeout = VISION_TIMEOUT_TICKS + 1u;   /* 初始认为没有目标 */

    Key_Init();
    Servo1_Init();
    Servo2_Init();

    /* X 轴（Servo1，水平）：初始 90°，范围 0~180° */
    Gimbal_Axis_Init(&axis_x, 90.0f, ANGLE_X_MIN, ANGLE_X_MAX,
                     VEL_MAX_X, POS_DEADBAND_X,
                     POS_KP_X, POS_KI_X, POS_KD_X,
                     VEL_KP_X, VEL_KI_X, VEL_KD_X);
    /* Y 轴（Servo2，俯仰）：初始 40°，范围 0~80° */
    Gimbal_Axis_Init(&axis_y, 40.0f, ANGLE_Y_MIN, ANGLE_Y_MAX,
                     VEL_MAX_Y, POS_DEADBAND_Y,
                     POS_KP_Y, POS_KI_Y, POS_KD_Y,
                     VEL_KP_Y, VEL_KI_Y, VEL_KD_Y);

    Servo1_SetAngle(axis_x.angle);
    Servo2_SetAngle(axis_y.angle);
    Openmv_Serial_Init();

    Openmv_Serial_SendPacket(0x02);

    last_key = Key_GetNum();

    while (1)
    {
        uint16_t now_key = Key_GetNum();

        /* ---------- 按键切换 OpenMV 休眠 / 唤醒（保持原逻辑） ---------- */
        if (now_key != last_key)
        {
            Openmv_Serial_SendPacket((now_key % 2) ? 0x01 : 0x02);
            last_key = now_key;
        }

        /* ---------- 接收一帧 OpenMV 数据 ---------- */
        if (Openmv_Serial_GetRxFlag() == 1)
        {
            vision_timeout = 0u;

            /* 0xFF,0xFF 表示本帧未检测到目标 */
            if (Openmv_Serial_RxPacket[2] != 0xFF && Openmv_Serial_RxPacket[3] != 0xFF)
            {
                /* 方向符号与改动前保持一致：
                   x_err > 0（目标在画面左侧）时 Servo1 角度增大
                   y_err > 0（目标在画面下方）时 Servo2 角度增大 */
                x_err = (int16_t)Openmv_Serial_RxPacket[0] - (int16_t)Openmv_Serial_RxPacket[2];
                y_err = (int16_t)Openmv_Serial_RxPacket[3] - (int16_t)Openmv_Serial_RxPacket[1];
            }
            else
            {
                /* 丢目标：位置偏差清零，外环归零，内环让云台平滑减速停止 */
                x_err = 0;
                y_err = 0;
            }
        }
        else if (vision_timeout < 0xFFFFu)
        {
            vision_timeout++;
        }

        /* 超过 100ms 没收到任何帧（相机休眠/掉线）：不再追旧目标，减速停止 */
        if (vision_timeout > VISION_TIMEOUT_TICKS)
        {
            x_err = 0;
            y_err = 0;
        }

        /* ---------- 串级 PID：每个控制周期都执行 ---------- */
        Servo1_SetAngle(Gimbal_Axis_Update(&axis_x, (float)x_err, CTRL_DT_S));
        Servo2_SetAngle(Gimbal_Axis_Update(&axis_y, (float)y_err, CTRL_DT_S));

        Delay_ms(3);
    }
}
