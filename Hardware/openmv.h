#include<stdint.h>
#ifndef __OPENMV_H
#define __OPENMV_H

void Openmv_Serial_Init(void);
void Openmv_Serial_SendByte(uint8_t Byte);
void Openmv_Serial_SendPacket(void);
uint8_t Openmv_Serial_GetRxFlag(void);

#endif
