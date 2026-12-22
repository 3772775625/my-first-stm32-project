#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Key.h"
#include "openmv.h"
#include "Servo.h"


int16_t x;   // 目标相对画面中心的横向偏差（有符号，可能为负）
int16_t y;   // 目标相对画面中心的纵向偏差
float x_target = 90.0f, y_target = 40.0f;  // 视觉算出的目标角
float x_cmd = 90.0f, y_cmd = 40.0f;        // 实际下发给舵机的角
float p = 0.03f;

int main(void)
{
    Key_Init();
    Servo1_Init();
    Servo2_Init();
    Servo1_SetAngle(90);
    Servo2_SetAngle(40);
    Openmv_Serial_Init();

    Openmv_Serial_SendPacket(0x02);

    uint16_t last = Key_GetNum();

    while (1)
    {
        uint16_t now = Key_GetNum();
        if (now != last)
        {
            Openmv_Serial_SendPacket((now % 2) ? 0x01 : 0x02);
            last = now;
        }

        if (Openmv_Serial_GetRxFlag() == 1)
        {
            // 0xFF 表示 OpenMV 本帧未检测到目标，保持上一次的偏差值
            if (Openmv_Serial_RxPacket[2] != 0xFF && Openmv_Serial_RxPacket[3] != 0xFF)
            {
                x = (int16_t)Openmv_Serial_RxPacket[0] - (int16_t)Openmv_Serial_RxPacket[2];
                y = (int16_t)Openmv_Serial_RxPacket[3] - (int16_t)Openmv_Serial_RxPacket[1];

                if (x > 5 || x < -5)              // 死区，防止中心附近抖
                {      
                    x_target += p * x;
                    if (x_target > 180.0f) x_target = 180.0f;
                    else if (x_target < 0.0f) x_target = 0.0f;
                }

                if (y > 5 || y < -5)
                {
                    y_target += p * y;
                    if (y_target > 80.0f) y_target = 80.0f;
                    else if (y_target < 0.0f) y_target = 0.0f;
                }
            }
        }

        x_cmd += (x_target - x_cmd) * 0.2f;
        y_cmd += (y_target - y_cmd) * 0.2f;
        Servo1_SetAngle(x_cmd);
        Servo2_SetAngle(y_cmd);

        Delay_ms(5);
    }
}
