#ifndef __SERIAL_H
#define __SERIAL_H

/* USART1: PA9=TX, PA10=RX, 115200 8N1, 连接 OpenMV P5(RX)/P4(TX) */

void Serial_Init(void);

void Serial_SendByte(uint8_t byte);

/* 从接收缓冲取一个字节: 有数据返回 1 并写入 *byte, 无数据返回 0 */
uint8_t Serial_ReadByte(uint8_t *byte);

#endif
