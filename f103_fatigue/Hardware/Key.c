#include "stm32f10x.h"                  // Device header
#include "Delay.h"
#include "Key.h"

/* 4 个按键: PB12~PB15, 按下接 GND, 内部上拉, 低有效 */
#define KEY1_PIN    GPIO_Pin_12
#define KEY2_PIN    GPIO_Pin_13
#define KEY3_PIN    GPIO_Pin_14
#define KEY4_PIN    GPIO_Pin_15

void Key_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

	GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;		/* 上拉输入 */
	GPIO_InitStructure.GPIO_Pin   = KEY1_PIN | KEY2_PIN | KEY3_PIN | KEY4_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
}

uint8_t Key_GetNum(void)
{
	const uint16_t pin[4] = {KEY1_PIN, KEY2_PIN, KEY3_PIN, KEY4_PIN};
	static uint8_t last[4] = {1, 1, 1, 1};
	uint8_t i, now, key = 0;

	for (i = 0; i < 4; i++)
	{
		now = GPIO_ReadInputDataBit(GPIOB, pin[i]);

		/* 下降沿(按下)才触发, 20ms 消抖 */
		if (last[i] == 1 && now == 0)
		{
			Delay_ms(20);
			if (GPIO_ReadInputDataBit(GPIOB, pin[i]) == 0) key = i + 1;
		}

		last[i] = now;
	}

	return key;
}
