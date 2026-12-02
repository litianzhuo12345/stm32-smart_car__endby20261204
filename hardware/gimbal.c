      
#include "gimbal.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_tim.h"

/* PA8=TIM1_CH1，PA9=TIM1_CH2；50Hz舵机PWM */
static uint16_t ClampPulse(uint16_t pulse)
{
    if(pulse < 500) pulse = 500;
    if(pulse > 2500) pulse = 2500;
    return pulse;
}

void Gimbal_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim_base;
    TIM_OCInitTypeDef tim_oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA |
                           RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_TIM1, ENABLE);

    gpio.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    /* 72MHz/(72)=1MHz计数，20000计数=20ms */
    TIM_TimeBaseStructInit(&tim_base);
    tim_base.TIM_Prescaler = 71;
    tim_base.TIM_Period = 19999;
    tim_base.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM1, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse = 1500;
    tim_oc.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM1, &tim_oc);
    TIM_OC1PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_OC2Init(TIM1, &tim_oc);
    TIM_OC2PreloadConfig(TIM1, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM1, ENABLE);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);

    Gimbal_SetCenter();
}

void Gimbal_SetPulse(uint16_t servo1_us, uint16_t servo2_us)
{
    TIM_SetCompare1(TIM1, ClampPulse(servo1_us));
    TIM_SetCompare2(TIM1, ClampPulse(servo2_us));
}

void Gimbal_SetCenter(void)
{
    Gimbal_SetPulse(1500, 1500);
}

void Gimbal_Update(float yaw_delta)
{
    /* 当前设计：云台不自动跟随航向，舵机保持上一次设定位置 */
    (void)yaw_delta;
}

    