#include "Hall.h"

/*
 * Hall Sensor Pin Allocation:
 *   Left  Wheel: PA4 (pull-up input)
 *   Right Wheel: PA5 (pull-up input)
 *
 * Sensor: 1 = no magnet, 0 = magnet near (active low)
 */

void Hall_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStructure;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA, ENABLE);

    /* PA4, PA5: pull-up input (idle HIGH, sensor pulls LOW on magnet) */
    GPIO_InitStructure.GPIO_Mode  = GPIO_Mode_IPU;
    GPIO_InitStructure.GPIO_Pin   = GPIO_Pin_4 | GPIO_Pin_5;
    GPIO_Init(GPIOA, &GPIO_InitStructure);
}

uint8_t Hall_Left(void)
{
    return GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_4) ? 1 : 0;
}

uint8_t Hall_Right(void)
{
    return GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_5) ? 1 : 0;
}
