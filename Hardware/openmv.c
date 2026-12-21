#include "stm32f10x.h"                  // Device header

uint8_t Openmv_Serial_TxPacket;
uint8_t Openmv_Serial_RxPacket[4];
uint8_t Openmv_Serial_RxFlag;

void Openmv_Serial_Init(void)
{
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	
	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
	
	USART_InitTypeDef USART_InitStructure;
	USART_InitStructure.USART_BaudRate = 115200;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_Init(USART3, &USART_InitStructure);
	
	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);
	
	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
	
	NVIC_InitTypeDef NVIC_InitStructure;
	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_Init(&NVIC_InitStructure);
	
	USART_Cmd(USART3, ENABLE);
}

void Openmv_Serial_SendByte(uint8_t Byte)
{
	USART_SendData(USART3, Byte);
	while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
}

void Openmv_Serial_SendPacket(void)
{
	Openmv_Serial_SendByte(0xAA);	
	Openmv_Serial_SendByte(0x55);
	Openmv_Serial_SendByte(Openmv_Serial_TxPacket);	
	Openmv_Serial_SendByte(0x5A);
}

uint8_t Openmv_Serial_GetRxFlag(void)
{
	if (Openmv_Serial_RxFlag == 1)
	{
		Openmv_Serial_RxFlag = 0;
		return 1;
	}
	return 0;
}

void USART3_IRQHandler(void)
{
	static uint8_t RxState=0;
	static uint8_t pRxState=0;
	if (USART_GetITStatus(USART3, USART_IT_RXNE) == SET)
	{
		uint8_t RxData=USART_ReceiveData(USART3);
		if(RxState==0)
		{
			if(RxData==0xAA)
			{	
               RxState=1;		
			}
		}
		else if(RxState==1)
		{
			if(RxData==0x55)
			{	
               RxState=2;		
			}
			else
			{
				RxState=0;
			}
		}
		else if(RxState==2)
		{
			Openmv_Serial_RxPacket[pRxState]=RxData;
			pRxState++;
			if(pRxState==4)
			{	
               RxState=3;	
			   pRxState=0;
			}
		}
		else if(RxState==3)
		{
			if(RxData==0x5A)
			{	
               RxState=0;		
		       Openmv_Serial_RxFlag =1;
			}
			else
			{
				RxState=0;
			}
		}
		USART_ClearITPendingBit(USART3, USART_IT_RXNE);
	}
}
