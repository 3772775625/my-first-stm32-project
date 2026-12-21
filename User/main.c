#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Key.h"
#include "openmv.h"


int main(void)
{
	Key_Init();
	Openmv_Serial_Init();
	
	uint16_t last = Key_GetNum();
	Openmv_Serial_SendPacket(0x02);
	
    while (1) 
		{
          uint16_t now = Key_GetNum();
          if (now != last) 
			  {
                  Openmv_Serial_SendPacket((now % 2) ? 0x01 : 0x02);
                  last = now;
               }
        }
} 
