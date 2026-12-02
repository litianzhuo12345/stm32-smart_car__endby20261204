      
#ifndef __GIMBAL_H
#define __GIMBAL_H

#include "stm32f10x.h"

void Gimbal_Init(void);
void Gimbal_SetPulse(uint16_t servo1_us, uint16_t servo2_us);
void Gimbal_SetCenter(void);

/* 兼容旧接口；当前版本不根据MPU自动控制云台 */
void Gimbal_Update(float yaw_delta);

#endif

    