#include<stdint.h>
#ifndef __SERIAL_H
#define __SERIAL_H

extern uint8_t Serial_TxPacket[];
extern uint8_t Serial_RxPacket[];

void Serial_Init(void);
void Serial_SendByte(uint8_t Byte);
void Serial_SendArray(uint8_t *Array,uint16_t Length);
void Serial_SendString(uint8_t *String);
void Serial_SendNumber(uint32_t Numbre,uint8_t Length);

void Serial_SendPacket(void);

uint8_t Serial_GetRxFlag(void);

#endif
