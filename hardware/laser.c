      
#include "laser.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"

/* PB1只控制外部三极管/MOS，不可直接给激光供电 */
#define LASER_GPIO GPIOB
#define LASER_PIN  GPIO_Pin_1

void Laser_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin = LASER_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_2MHz;
    GPIO_Init(LASER_GPIO, &gpio);

    Laser_Off();
}

void Laser_On(void)
{
    GPIO_SetBits(LASER_GPIO, LASER_PIN);
}

void Laser_Off(void)
{
    GPIO_ResetBits(LASER_GPIO, LASER_PIN);
}

    