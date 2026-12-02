      
#ifndef __TRACK_H
#define __TRACK_H

#include "stm32f10x.h"
#include <stdint.h>

void Track_Init(void);
uint8_t Track_IsLineLost(void);
int16_t Track_GetError(void);
uint8_t Track_GetSensorState(void);
void Track_ResetErrorHold(void);

#endif

    