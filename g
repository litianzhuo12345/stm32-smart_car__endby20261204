      
#ifndef __PID_PARAM_H
#define __PID_PARAM_H
#include "stm32f10x.h"
extern float PID_Kp, PID_Ki, PID_Kd;
extern int16_t PID_BaseSpeed, PID_MaxCorrection;
extern int16_t PID_LineError;
extern uint8_t PID_LineLost, PID_SensorState;
#endif

    