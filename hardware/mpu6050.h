      
#ifndef __MPU6050_H
#define __MPU6050_H

#include "stm32f10x.h"
#include <stdint.h>

#define MPU6050_CAR_ADDR       0x68
#define MPU6050_GIMBAL_ADDR    0x69

uint8_t MPU6050_Init(void);
void MPU6050_Calibrate(void);
void MPU6050_Update(float dt);
float MPU6050_GetYaw(void);

/* 兼容保留的第二块MPU接口；本工程主程序不调用 */
uint8_t MPU6050_InitAll(void);
uint8_t MPU6050_GimbalInit(void);
void MPU6050_GimbalCalibrate(void);
void MPU6050_GimbalUpdate(float dt);
float MPU6050_GimbalGetYaw(void);

#endif

    