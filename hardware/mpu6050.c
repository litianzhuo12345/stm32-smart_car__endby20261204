      
#include "mpu6050.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"

#define MPU_GPIO       GPIOB
#define MPU_SCL_PIN    GPIO_Pin_6
#define MPU_SDA_PIN    GPIO_Pin_7

#define MPU_REG_PWR_MGMT_1   0x6B
#define MPU_REG_SMPLRT_DIV   0x19
#define MPU_REG_CONFIG       0x1A
#define MPU_REG_GYRO_CONFIG  0x1B
#define MPU_REG_ACCEL_CONFIG 0x1C
#define MPU_REG_WHO_AM_I     0x75
#define MPU_REG_GYRO_ZOUT_H  0x47

static uint8_t car_ready = 0;
static uint8_t gimbal_ready = 0;
static int32_t car_gyro_offset = 0;
static int32_t gimbal_gyro_offset = 0;
static float car_yaw = 0.0f;
static float gimbal_yaw = 0.0f;

static void MPU_Delay(void)
{
    volatile uint16_t i;
    for(i = 0; i < 25; i++) { __NOP(); }
}

static void SCL_H(void) { GPIO_SetBits(MPU_GPIO, MPU_SCL_PIN); }
static void SCL_L(void) { GPIO_ResetBits(MPU_GPIO, MPU_SCL_PIN); }
static void SDA_H(void) { GPIO_SetBits(MPU_GPIO, MPU_SDA_PIN); }
static void SDA_L(void) { GPIO_ResetBits(MPU_GPIO, MPU_SDA_PIN); }

static uint8_t SDA_Read(void)
{
    return (uint8_t)GPIO_ReadInputDataBit(MPU_GPIO, MPU_SDA_PIN);
}

static void MPU_I2C_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin = MPU_SCL_PIN | MPU_SDA_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_OD;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MPU_GPIO, &gpio);

    SCL_H();
    SDA_H();
}

static void I2C_Start(void)
{
    SDA_H();
    SCL_H();
    MPU_Delay();
    SDA_L();
    MPU_Delay();
    SCL_L();
}

static void I2C_Stop(void)
{
    SDA_L();
    MPU_Delay();
    SCL_H();
    MPU_Delay();
    SDA_H();
    MPU_Delay();
}

static uint8_t I2C_WaitAck(void)
{
    uint16_t timeout = 0;

    SDA_H();
    MPU_Delay();
    SCL_H();
    MPU_Delay();

    while(SDA_Read())
    {
        timeout++;
        if(timeout > 200)
        {
            SCL_L();
            I2C_Stop();
            return 0;
        }
    }

    SCL_L();
    return 1;
}

static void I2C_Ack(void)
{
    SDA_L();
    MPU_Delay();
    SCL_H();
    MPU_Delay();
    SCL_L();
    SDA_H();
}

static void I2C_NAck(void)
{
    SDA_H();
    MPU_Delay();
    SCL_H();
    MPU_Delay();
    SCL_L();
}

static uint8_t I2C_SendByte(uint8_t data)
{
    uint8_t i;

    for(i = 0; i < 8; i++)
    {
        if(data & 0x80) SDA_H();
        else SDA_L();

        MPU_Delay();
        SCL_H();
        MPU_Delay();
        SCL_L();
        data <<= 1;
    }

    return I2C_WaitAck();
}

static uint8_t I2C_ReadByte(uint8_t ack)
{
    uint8_t i;
    uint8_t data = 0;

    SDA_H();

    for(i = 0; i < 8; i++)
    {
        data <<= 1;
        SCL_H();
        MPU_Delay();

        if(SDA_Read()) data |= 1;

        SCL_L();
        MPU_Delay();
    }

    if(ack) I2C_Ack();
    else I2C_NAck();

    return data;
}

static uint8_t MPU_WriteReg(uint8_t address, uint8_t reg, uint8_t value)
{
    I2C_Start();

    if(!I2C_SendByte((uint8_t)(address << 1))) { I2C_Stop(); return 0; }
    if(!I2C_SendByte(reg))                     { I2C_Stop(); return 0; }
    if(!I2C_SendByte(value))                   { I2C_Stop(); return 0; }

    I2C_Stop();
    return 1;
}

/* 成功返回1，失败返回0；data通过指针返回 */
static uint8_t MPU_ReadReg(uint8_t address, uint8_t reg, uint8_t *data)
{
    I2C_Start();

    if(!I2C_SendByte((uint8_t)(address << 1))) { I2C_Stop(); return 0; }
    if(!I2C_SendByte(reg))                     { I2C_Stop(); return 0; }

    I2C_Start();

    if(!I2C_SendByte((uint8_t)((address << 1) | 1U))) { I2C_Stop(); return 0; }

    *data = I2C_ReadByte(0);
    I2C_Stop();
    return 1;
}

static uint8_t MPU_ReadGyroZ(uint8_t address, int16_t *gyro_z)
{
    uint8_t high, low;

    if(!MPU_ReadReg(address, MPU_REG_GYRO_ZOUT_H, &high)) return 0;
    if(!MPU_ReadReg(address, MPU_REG_GYRO_ZOUT_H + 1, &low)) return 0;

    *gyro_z = (int16_t)(((uint16_t)high << 8) | low);
    return 1;
}

static uint8_t MPU_InitOne(uint8_t address)
{
    uint8_t id;

    if(!MPU_ReadReg(address, MPU_REG_WHO_AM_I, &id)) return 0;
    if(id != 0x68) return 0;

    if(!MPU_WriteReg(address, MPU_REG_PWR_MGMT_1, 0x00)) return 0;
    if(!MPU_WriteReg(address, MPU_REG_SMPLRT_DIV, 0x07)) return 0;
    if(!MPU_WriteReg(address, MPU_REG_CONFIG, 0x06)) return 0;
    if(!MPU_WriteReg(address, MPU_REG_GYRO_CONFIG, 0x00)) return 0;
    if(!MPU_WriteReg(address, MPU_REG_ACCEL_CONFIG, 0x00)) return 0;

    return 1;
}

uint8_t MPU6050_Init(void)
{
    MPU_I2C_Init();
    car_ready = MPU_InitOne(MPU6050_CAR_ADDR);
    return car_ready;
}

uint8_t MPU6050_GimbalInit(void)
{
    MPU_I2C_Init();
    gimbal_ready = MPU_InitOne(MPU6050_GIMBAL_ADDR);
    return gimbal_ready;
}

uint8_t MPU6050_InitAll(void)
{
    uint8_t result;
    MPU_I2C_Init();
    result = MPU6050_Init();
    (void)MPU6050_GimbalInit();
    return result;
}

void MPU6050_Calibrate(void)
{
    uint16_t i;
    int32_t sum = 0;
    int16_t sample;

    if(!car_ready) return;

    car_yaw = 0.0f;

    for(i = 0; i < 300; i++)
    {
        if(MPU_ReadGyroZ(MPU6050_CAR_ADDR, &sample))
            sum += sample;

        for(volatile uint16_t j = 0; j < 3000; j++) { __NOP(); }
    }

    car_gyro_offset = sum / 300;
}

void MPU6050_GimbalCalibrate(void)
{
    uint16_t i;
    int32_t sum = 0;
    int16_t sample;

    if(!gimbal_ready) return;

    gimbal_yaw = 0.0f;

    for(i = 0; i < 300; i++)
    {
        if(MPU_ReadGyroZ(MPU6050_GIMBAL_ADDR, &sample))
            sum += sample;

        for(volatile uint16_t j = 0; j < 3000; j++) { __NOP(); }
    }

    gimbal_gyro_offset = sum / 300;
}

void MPU6050_Update(float dt)
{
    int16_t gyro_z;

    if(!car_ready || dt <= 0.0f || dt > 0.2f) return;

    if(MPU_ReadGyroZ(MPU6050_CAR_ADDR, &gyro_z))
        car_yaw += ((float)gyro_z - (float)car_gyro_offset) / 131.0f * dt;
}

void MPU6050_GimbalUpdate(float dt)
{
    int16_t gyro_z;

    if(!gimbal_ready || dt <= 0.0f || dt > 0.2f) return;

    if(MPU_ReadGyroZ(MPU6050_GIMBAL_ADDR, &gyro_z))
        gimbal_yaw += ((float)gyro_z - (float)gimbal_gyro_offset) / 131.0f * dt;
}

float MPU6050_GetYaw(void) { return car_yaw; }
float MPU6050_GimbalGetYaw(void) { return gimbal_yaw; }

    