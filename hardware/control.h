      
#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"
#include <stdint.h>

void Control_Init(void);
void Control_Update(int16_t error, uint8_t line_lost);
void Control_ResetHistory(void);

#endif

    