#include "stm32f10x.h"                  // Device header

/* 绿灯 PA0, 红灯 PA1, 高电平点亮 */
#define GREEN_PIN   GPIO_Pin_0
#define RED_PIN     GPIO_Pin_1

void LED_Init(void)
{
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

	GPIO_InitTypeDef GPIO_InitStructure;
	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin   = GREEN_PIN | RED_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	GPIO_ResetBits(GPIOA, GREEN_PIN | RED_PIN);	/* 上电都灭 */
}

void Green_ON(void)  { GPIO_SetBits(GPIOA, GREEN_PIN);   }
void Green_OFF(void) { GPIO_ResetBits(GPIOA, GREEN_PIN); }
void Red_ON(void)    { GPIO_SetBits(GPIOA, RED_PIN);     }
void Red_OFF(void)   { GPIO_ResetBits(GPIOA, RED_PIN);   }
