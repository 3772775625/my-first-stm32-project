#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "OLED.h"
#include "Servo.h"


int main(void)
{
	uint16_t i;
	Servo1_Init();
	
	
	while (1)
	{		
		
		for(i=1;i<=180;i++)
	        {
	        Servo1_SetAngle(i);
				Delay_ms(10);
	        }
		for(i=180;i>=1;i--)
	        {
	        Servo1_SetAngle(i);
					Delay_ms(10);
	        }
	}	
} 
