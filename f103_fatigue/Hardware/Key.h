#ifndef __KEY_H
#define __KEY_H

/* KEY1 = PB12 (启动/复位), KEY2 = PB13 (解除), KEY3 = PB14, KEY4 = PB15
 * 按下接 GND, 内部上拉, 低有效 */

void Key_Init(void);

/* 非阻塞扫描: 有新按下返回 1~4, 无按下返回 0 */
uint8_t Key_GetNum(void);

#endif
