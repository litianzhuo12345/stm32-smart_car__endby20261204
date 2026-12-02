      
#ifndef __PID_MENU_H
#define __PID_MENU_H
#include "stm32f10x.h"
void PID_Menu_Init(void);
void PID_Menu_Task(void);
uint8_t PID_Menu_IsRunning(void);
#endif

    