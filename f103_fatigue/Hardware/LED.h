#ifndef __LED_H
#define __LED_H

/* 绿灯 = 正常/监控 (PA0) */
/* 红灯 = 报警      (PA1) */
/* 接线: 模块 GND->GND, VCC->3.3V, IN->PA0/PA1 (高电平点亮) */

void LED_Init(void);

void Green_ON(void);
void Green_OFF(void);
void Red_ON(void);
void Red_OFF(void);

#endif
