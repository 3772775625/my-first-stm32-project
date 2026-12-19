#include<stdint.h>
#ifndef __PWM_H
#define __PWM_H

void PWM1_Init(void);
void PWM2_Init(void);
void PWM_SetCompare1(uint16_t Compare);
void PWM_SetCompare2(uint16_t Compare);
void PWM_SetPrescaler(uint16_t Prescaler);


#endif
