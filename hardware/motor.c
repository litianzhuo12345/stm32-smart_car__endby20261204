      
#include "motor.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"
#include "stm32f10x_tim.h"

/* TB6612引脚：PA0/PA1 PWM，PA4~PA7方向，PB0=STBY */
#define MOTOR_PWM_MAX       1000
#define LEFT_MOTOR_REVERSE  1
#define RIGHT_MOTOR_REVERSE 1

#define LEFT_IN1_PIN        GPIO_Pin_4
#define LEFT_IN2_PIN        GPIO_Pin_5
#define RIGHT_IN1_PIN       GPIO_Pin_6
#define RIGHT_IN2_PIN       GPIO_Pin_7
#define MOTOR_DIR_GPIO      GPIOA
#define MOTOR_STBY_PIN      GPIO_Pin_0
#define MOTOR_STBY_GPIO     GPIOB

static int16_t ClampPWM(int16_t value)
{
    if(value > MOTOR_PWM_MAX) value = MOTOR_PWM_MAX;
    if(value < -MOTOR_PWM_MAX) value = -MOTOR_PWM_MAX;
    return value;
}

static void Motor_SetLeftDirection(int16_t speed)
{
#if LEFT_MOTOR_REVERSE
    speed = -speed;
#endif

    if(speed > 0)
    {
        GPIO_SetBits(MOTOR_DIR_GPIO, LEFT_IN1_PIN);
        GPIO_ResetBits(MOTOR_DIR_GPIO, LEFT_IN2_PIN);
    }
    else if(speed < 0)
    {
        GPIO_ResetBits(MOTOR_DIR_GPIO, LEFT_IN1_PIN);
        GPIO_SetBits(MOTOR_DIR_GPIO, LEFT_IN2_PIN);
    }
    else
    {
        GPIO_ResetBits(MOTOR_DIR_GPIO, LEFT_IN1_PIN | LEFT_IN2_PIN);
    }
}

static void Motor_SetRightDirection(int16_t speed)
{
#if RIGHT_MOTOR_REVERSE
    speed = -speed;
#endif

    if(speed > 0)
    {
        GPIO_SetBits(MOTOR_DIR_GPIO, RIGHT_IN1_PIN);
        GPIO_ResetBits(MOTOR_DIR_GPIO, RIGHT_IN2_PIN);
    }
    else if(speed < 0)
    {
        GPIO_ResetBits(MOTOR_DIR_GPIO, RIGHT_IN1_PIN);
        GPIO_SetBits(MOTOR_DIR_GPIO, RIGHT_IN2_PIN);
    }
    else
    {
        GPIO_ResetBits(MOTOR_DIR_GPIO, RIGHT_IN1_PIN | RIGHT_IN2_PIN);
    }
}

void Motor_Init(void)
{
    GPIO_InitTypeDef gpio;
    TIM_TimeBaseInitTypeDef tim_base;
    TIM_OCInitTypeDef tim_oc;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);

    /* 方向和STBY */
    gpio.GPIO_Pin = LEFT_IN1_PIN | LEFT_IN2_PIN |
                    RIGHT_IN1_PIN | RIGHT_IN2_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin = MOTOR_STBY_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(MOTOR_STBY_GPIO, &gpio);

    /* PWM PA0=TIM2_CH1, PA1=TIM2_CH2 */
    gpio.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(GPIOA, &gpio);

    TIM_TimeBaseStructInit(&tim_base);
    tim_base.TIM_Prescaler = 0;
    tim_base.TIM_Period = 3599;       /* 72MHz/(3600)=20kHz */
    tim_base.TIM_CounterMode = TIM_CounterMode_Up;
    tim_base.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &tim_base);

    TIM_OCStructInit(&tim_oc);
    tim_oc.TIM_OCMode = TIM_OCMode_PWM1;
    tim_oc.TIM_OutputState = TIM_OutputState_Enable;
    tim_oc.TIM_Pulse = 0;
    tim_oc.TIM_OCPolarity = TIM_OCPolarity_High;

    TIM_OC1Init(TIM2, &tim_oc);
    TIM_OC1PreloadConfig(TIM2, TIM_OCPreload_Enable);
    TIM_OC2Init(TIM2, &tim_oc);
    TIM_OC2PreloadConfig(TIM2, TIM_OCPreload_Enable);

    TIM_ARRPreloadConfig(TIM2, ENABLE);
    TIM_Cmd(TIM2, ENABLE);

    GPIO_ResetBits(MOTOR_STBY_GPIO, MOTOR_STBY_PIN);
    GPIO_ResetBits(MOTOR_DIR_GPIO, LEFT_IN1_PIN | LEFT_IN2_PIN |
                   RIGHT_IN1_PIN | RIGHT_IN2_PIN);
    TIM_SetCompare1(TIM2, 0);
    TIM_SetCompare2(TIM2, 0);

    /* 初始化完成后使能驱动 */
    GPIO_SetBits(MOTOR_STBY_GPIO, MOTOR_STBY_PIN);
}

/* 电机最低有效占空比（0~1000）。
   TB6612 输出线性占空比，低于这个值电机克服不了静摩擦：
   轮子不转，但线圈里有电流，表现就是"滋滋啸叫 + 一侧不动"。
   这里在出口统一夹住：只要命令是非零，就至少给到这个值。
   真正的"停"必须走 Motor_Stop()（占空比 0），不受本下限影响。 */
#define MOTOR_MIN_PWM       200

static uint16_t ApplyMinPWM(uint16_t pwm)
{
    if(pwm == 0U) return 0U;              /* 0 = 真停，不抬升 */
    if(pwm < MOTOR_MIN_PWM) return MOTOR_MIN_PWM;
    return pwm;
}

void Motor_Set(int16_t left, int16_t right)
{
    uint16_t left_pwm;
    uint16_t right_pwm;

    left = ClampPWM(left);
    right = ClampPWM(right);

    Motor_SetLeftDirection(left);
    Motor_SetRightDirection(right);

    left_pwm = (uint16_t)((left >= 0) ? left : -left);
    right_pwm = (uint16_t)((right >= 0) ? right : -right);

    left_pwm = ApplyMinPWM(left_pwm);
    right_pwm = ApplyMinPWM(right_pwm);

    TIM_SetCompare1(TIM2, (uint16_t)((uint32_t)left_pwm * 3599U / 1000U));
    TIM_SetCompare2(TIM2, (uint16_t)((uint32_t)right_pwm * 3599U / 1000U));
}

void Motor_Stop(void)
{
    TIM_SetCompare1(TIM2, 0);
    TIM_SetCompare2(TIM2, 0);
    GPIO_ResetBits(MOTOR_DIR_GPIO, LEFT_IN1_PIN | LEFT_IN2_PIN |
                   RIGHT_IN1_PIN | RIGHT_IN2_PIN);
}

    