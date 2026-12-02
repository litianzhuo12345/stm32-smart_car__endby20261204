      
#ifndef __PID_PARAM_H
#define __PID_PARAM_H

#include "stm32f10x.h"
#include <stdint.h>

extern float PID_Kp;
extern float PID_Ki;
extern float PID_Kd;

extern int16_t PID_BaseSpeed;
extern int16_t PID_MaxCorrection;

extern int16_t PID_LineError;
extern uint8_t PID_LineLost;
extern uint8_t PID_SensorState;

#endif

    