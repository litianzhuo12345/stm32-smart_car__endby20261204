#include "track.h"
#include "stm32f10x_rcc.h"
#include "stm32f10x_gpio.h"

/* 从左到右：PB12、PB13、PB14、PB15 */
#define TRACK_GPIO          GPIOB
#define TRACK_LEFT_PIN      GPIO_Pin_12
#define TRACK_LEFT_MID_PIN  GPIO_Pin_13
#define TRACK_RIGHT_MID_PIN GPIO_Pin_14
#define TRACK_RIGHT_PIN     GPIO_Pin_15

/* DO低电平表示检测到黑线；若实测相反，改为 Bit_SET */
#define TRACK_BLACK_LEVEL   Bit_SET

static uint8_t track_state = 1;

void Track_Init(void)
{
    GPIO_InitTypeDef gpio;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);

    gpio.GPIO_Pin = TRACK_LEFT_PIN | TRACK_LEFT_MID_PIN |
                    TRACK_RIGHT_MID_PIN | TRACK_RIGHT_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(TRACK_GPIO, &gpio);
}

uint8_t Track_GetSensorState(void)
{
    uint8_t state = 0;

    if(GPIO_ReadInputDataBit(TRACK_GPIO, TRACK_LEFT_PIN) == TRACK_BLACK_LEVEL)
        state |= 0x01;
    if(GPIO_ReadInputDataBit(TRACK_GPIO, TRACK_LEFT_MID_PIN) == TRACK_BLACK_LEVEL)
        state |= 0x02;
    if(GPIO_ReadInputDataBit(TRACK_GPIO, TRACK_RIGHT_MID_PIN) == TRACK_BLACK_LEVEL)
        state |= 0x04;
    if(GPIO_ReadInputDataBit(TRACK_GPIO, TRACK_RIGHT_PIN) == TRACK_BLACK_LEVEL)
        state |= 0x08;

    track_state = state;
    return state;
}

uint8_t Track_IsLineLost(void)
{
    return (Track_GetSensorState() == 0) ? 1 : 0;
}

/* 记忆上一次有意义的偏差方向。
   用途：中间两路都读不到线时，误差不能算成 0。
   典型情况 0x09 = 只有左外 + 右外压线，
   sum = -3000 + 3000 = 0，平均后误差为 0，
   PID 以为"车头正压在线中央"于是完全不纠偏 -> 直行 -> 越偏越多。
   这种状态其实说明线正从两个内侧探头之间滑过去（弯道中最常见），
   正确做法是保持上一帧的偏差方向继续转，而不是当成居中。 */
static int16_t track_hold_error = 0;

int16_t Track_GetError(void)
{
    uint8_t state = Track_GetSensorState();
    int32_t sum = 0;
    int16_t count = 0;

    if(state & 0x01) { sum += -3000; count++; }
    if(state & 0x02) { sum += -1000; count++; }
    if(state & 0x04) { sum +=  1000; count++; }
    if(state & 0x08) { sum +=  3000; count++; }

    /* 全白（丢线）：没有新信息，保持上次偏差方向延续 */
    if(count == 0)
        return track_hold_error;

    /* 只有两侧压线（0x09）：算出来是 0，但不代表居中 */
    if(state == 0x09)
        return track_hold_error;

    /* 四路全黑（0x0F）= 宽横线压在整排探头上，此时车确实在黑的正中间，
       保持 0（直行）才对；全黑的处理交给主程序的黑计数状态机。
       注意这里不能沿用记忆值，否则刚压到横线就会误判成"还在往一侧转"。 */
    if(state == 0x0FU)
        return 0;

    sum = sum / count;

    /* 只有 0x06（中间两路同时压线）才是真正居中，清空记忆 */
    if(sum == 0)
    {
        track_hold_error = 0;
        return 0;
    }

    track_hold_error = (int16_t)sum;
    return (int16_t)sum;
}

/* 需要强制清空偏差记忆时调用（例如开始一次新的接管动作） */
void Track_ResetErrorHold(void)
{
    track_hold_error = 0;
}

// 新增：判断当前帧是不是3传感器拐点特征
uint8_t Track_IsTripleCorner(void)
{
    uint8_t s = Track_GetSensorState();
    if(s == 0x07 || s == 0x0E)
    {
        return 1;
    }
    return 0;
}
// 新增：获取拐点方向 -1左，1右，0无
int8_t Track_GetTripleCornerDir(void)
{
    uint8_t s = Track_GetSensorState();
    if(s == 0x07) return -1;
    if(s == 0x0E) return 1;
    return 0;
}