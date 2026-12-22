#include<stdint.h>
#ifndef __OPENMV_H
#define __OPENMV_H

extern uint8_t Openmv_Serial_RxPacket[4];
extern uint8_t Openmv_Serial_RxFlag;

void Openmv_Serial_Init(void);
void Openmv_Serial_SendByte(uint8_t Byte);
void Openmv_Serial_SendPacket(uint8_t Byte);
uint8_t Openmv_Serial_GetRxFlag(void);

#endif
