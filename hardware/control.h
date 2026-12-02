      
#ifndef __CONTROL_H
#define __CONTROL_H

#include "stm32f10x.h"
#include <stdint.h>

void Control_Init(void);
void Control_Update(int16_t error, uint8_t line_lost);
/* 带增益的纠偏：gain=1 时等同于 Control_Update。
   左大环段用 RING_GAIN > 1 调用，只在这段放大纠偏，不影响普通直道。 */
void Control_UpdateWithGain(int16_t error, uint8_t line_lost, float gain);
void Control_ResetHistory(void);

#endif

    