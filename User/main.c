#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Key.h"
#include "openmv.h"
#include "Servo.h"

/* ============================== 串级 PID 说明 ==============================
 *
 *                      OpenMV 目标像素偏差
 *                              |
 *                   +----------v----------+
 *                   |  外环：位置环       |  输出：目标角速度 (deg/s)
 *                   |  PID(pos)           |
 *                   +----------+----------+
 *                              | vel_ref
 *                   +----------v----------+
 *                   |  内环：速度环       |  输出：舵机角速度指令 (deg/s)
 *                   |  PID(vel)           |
 *                   +----------+----------+
 *                              | speed_cmd
 *                     角度积分：angle += speed_cmd * dt
 *                              |
 *                         Servo_SetAngle
 *
 * 外环位置环：反馈量是 OpenMV 给出的目标相对画面中心的像素偏差（图像位置）。
 *             偏差为 0 表示目标已在画面中心。
 * 内环速度环：反馈量是舵机的角速度，让云台按外环要求的速度平滑转动。
 *
 * 注意：当前硬件的舵机没有编码器，无法直接测量真实角速度，所以内环的速度
 *       反馈用“上一周期下发给舵机的角度变化率”来估算。若以后加了编码器或
 *       陀螺仪，只需修改 Axis_Update 里的 speed_fb 计算，外环不用动。
 *
 * 调参顺序：先把 VEL_KP/VEL_KI 调好（速度环响应快、无抖动），
 *           再调 POS_KP/POS_KI（外环先只给 Kp，再少量加 Ki）。
 * ========================================================================= */

/* ---------------------------- 控制周期 ---------------------------- */
/* 必须与 main 循环里的 Delay_ms(5) 保持一致，改周期时这里要同步改 */
#define CTRL_DT_S                 0.005f

/* 连续这么多控制周期没有收到 OpenMV 帧，就认为相机离线/休眠，停止转动 */
#define VISION_TIMEOUT_TICKS      20u      /* 20 * 5ms = 100ms */

/* ------------------------- 外环：位置环参数 ------------------------ */
/* 输入：像素偏差（0~254 压缩坐标），输出：目标角速度 deg/s */
#define POS_KP_X                  0.40f    /* [deg/s] / 像素 */
#define POS_KI_X                  0.05f    /* [deg/s] / (像素*s) */
#define POS_KD_X                  0.0f
#define POS_KP_Y                  0.40f
#define POS_KI_Y                  0.05f
#define POS_KD_Y                  0.0f

/* 位置死区（与原代码相同）：偏差在这个范围内认为已对准中心 */
#define POS_DEADBAND_X            5.0f
#define POS_DEADBAND_Y            5.0f

/* 外环输出（目标角速度）上限，同时也是内环输出上限 */
#define VEL_MAX_X                 60.0f    /* deg/s */
#define VEL_MAX_Y                 40.0f    /* deg/s */

/* ------------------------- 内环：速度环参数 ------------------------ */
/* 输入：角速度误差 deg/s，输出：舵机角速度指令 deg/s */
#define VEL_KP_X                  0.50f
#define VEL_KI_X                  20.0f
#define VEL_KD_X                  0.0f
#define VEL_KP_Y                  0.50f
#define VEL_KI_Y                  20.0f
#define VEL_KD_Y                  0.0f

/* 舵机角度限幅，与改动前的运动范围一致 */
#define ANGLE_X_MIN               0.0f
#define ANGLE_X_MAX               180.0f
#define ANGLE_Y_MIN               0.0f
#define ANGLE_Y_MAX               80.0f

/* ---------------------------- PID 结构体 --------------------------- */
typedef struct
{
    float kp;
    float ki;
    float kd;
    float integral;        /* 积分项累计值（已乘 ki，单位与输出相同） */
    float prev_error;      /* 上一次误差，用于微分 */
    float out_min;         /* 输出下限，同时用于积分限幅 */
    float out_max;         /* 输出上限 */
    uint8_t started;       /* 0：第一次计算不做微分，避免启动冲击 */
} PID_t;

/* 单个云台轴的串级控制状态 */
typedef struct
{
    PID_t pos;             /* 外环：位置环 */
    PID_t vel;             /* 内环：速度环 */

    float angle;           /* 当前下发给舵机的角度 (deg) */
    float prev_angle;      /* 上一周期下发的角度 (deg)，用于估算角速度 */
    float speed_fb;        /* 速度反馈 (deg/s) */
    float vel_ref;         /* 外环输出的目标角速度 (deg/s) */

    float angle_min;
    float angle_max;
    float vel_max;
    float deadband;
} Axis_Ctrl_t;

/* 全局变量，方便在调试器里观察（不参与外部模块调用） */
int16_t x_err = 0;         /* 横向像素偏差：中心 X - 目标 X */
int16_t y_err = 0;         /* 纵向像素偏差：目标 Y - 中心 Y */

static Axis_Ctrl_t axis_x;
static Axis_Ctrl_t axis_y;

/* ------------------------------ PID 计算 --------------------------- */
static void PID_Reset(PID_t *pid)
{
    pid->integral = 0.0f;
    pid->prev_error = 0.0f;
    pid->started = 0u;
}

/* 位置式 PID，输出带限幅 + 抗积分饱和（条件积分） */
static float PID_Update(PID_t *pid, float error, float dt)
{
    float p_term = pid->kp * error;
    float d_term = 0.0f;
    float i_new;
    float out;

    if (pid->started != 0u)
    {
        d_term = pid->kd * (error - pid->prev_error) / dt;
    }

    i_new = pid->integral + pid->ki * error * dt;
    if (i_new > pid->out_max) i_new = pid->out_max;
    else if (i_new < pid->out_min) i_new = pid->out_min;

    out = p_term + i_new + d_term;

    if (out > pid->out_max)
    {
        out = pid->out_max;
        /* 已饱和且误差还在把输出往外推：不积分；误差反向时允许退饱和 */
        if (error < 0.0f) pid->integral = i_new;
    }
    else if (out < pid->out_min)
    {
        out = pid->out_min;
        if (error > 0.0f) pid->integral = i_new;
    }
    else
    {
        pid->integral = i_new;
    }

    pid->prev_error = error;
    pid->started = 1u;
    return out;
}

/* --------------------------- 轴控制器初始化 ------------------------- */
static void Axis_Init(Axis_Ctrl_t *axis,
                      float angle, float angle_min, float angle_max,
                      float vel_max, float deadband,
                      float pos_kp, float pos_ki, float pos_kd,
                      float vel_kp, float vel_ki, float vel_kd)
{
    axis->angle = angle;
    axis->prev_angle = angle;
    axis->speed_fb = 0.0f;
    axis->vel_ref = 0.0f;
    axis->angle_min = angle_min;
    axis->angle_max = angle_max;
    axis->vel_max = vel_max;
    axis->deadband = deadband;

    axis->pos.kp = pos_kp;
    axis->pos.ki = pos_ki;
    axis->pos.kd = pos_kd;
    axis->pos.out_min = -vel_max;
    axis->pos.out_max = vel_max;
    PID_Reset(&axis->pos);

    axis->vel.kp = vel_kp;
    axis->vel.ki = vel_ki;
    axis->vel.kd = vel_kd;
    axis->vel.out_min = -vel_max;
    axis->vel.out_max = vel_max;
    PID_Reset(&axis->vel);
}

/* ------------------- 单个轴的串级 PID 计算（每周期调用） -------------------
 * pos_error : 该轴的目标像素偏差（已经带好方向符号）
 * dt        : 控制周期 (s)
 * 返回值    : 本周期应下发给舵机的角度 (deg)
 * ------------------------------------------------------------------------ */
static float Axis_Update(Axis_Ctrl_t *axis, float pos_error, float dt)
{
    float speed_cmd;
    float next_angle;
    uint8_t at_limit = 0u;

    /* ===================== 外环：位置环 ===================== */
    if (pos_error >= -axis->deadband && pos_error <= axis->deadband)
    {
        /* 目标已在中心死区内：清外环积分并把目标速度设为 0，防止来回抖 */
        PID_Reset(&axis->pos);
        axis->vel_ref = 0.0f;
    }
    else
    {
        axis->vel_ref = PID_Update(&axis->pos, pos_error, dt);
    }

    /* 兜底限幅，保证速度给定不超过最大角速度 */
    if (axis->vel_ref > axis->vel_max) axis->vel_ref = axis->vel_max;
    else if (axis->vel_ref < -axis->vel_max) axis->vel_ref = -axis->vel_max;

    /* ===================== 内环：速度环 ===================== */
    /* 没有编码器：用上一周期舵机角度指令的变化率作为速度反馈 (deg/s)。
       以后有编码器/陀螺仪时，把这里替换成实测角速度即可。 */
    axis->speed_fb = (axis->angle - axis->prev_angle) / dt;

    speed_cmd = PID_Update(&axis->vel, axis->vel_ref - axis->speed_fb, dt);

    if (speed_cmd > axis->vel_max) speed_cmd = axis->vel_max;
    else if (speed_cmd < -axis->vel_max) speed_cmd = -axis->vel_max;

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
        /* 到达限位：清积分，防止继续向限位方向累积（抗积分饱和） */
        PID_Reset(&axis->vel);
        PID_Reset(&axis->pos);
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
    Axis_Init(&axis_x, 90.0f, ANGLE_X_MIN, ANGLE_X_MAX,
              VEL_MAX_X, POS_DEADBAND_X,
              POS_KP_X, POS_KI_X, POS_KD_X,
              VEL_KP_X, VEL_KI_X, VEL_KD_X);
    /* Y 轴（Servo2，俯仰）：初始 40°，范围 0~80° */
    Axis_Init(&axis_y, 40.0f, ANGLE_Y_MIN, ANGLE_Y_MAX,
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
        Servo1_SetAngle(Axis_Update(&axis_x, (float)x_err, CTRL_DT_S));
        Servo2_SetAngle(Axis_Update(&axis_y, (float)y_err, CTRL_DT_S));

        Delay_ms(3);
    }
}
