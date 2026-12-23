#ifndef __HALL_H
#define __HALL_H

#include "stm32f10x.h"

void Hall_Init(void);
uint8_t Hall_Left(void);   /* returns 0 or 1 */
uint8_t Hall_Right(void);  /* returns 0 or 1 */

#endif
