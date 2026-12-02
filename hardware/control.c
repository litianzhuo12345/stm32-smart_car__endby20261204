
#include "control.h"
#include "motor.h"
#include "pid_param.h"

#define LEFT_SPEED_OFFSET   0
#define RIGHT_SPEED_OFFSET  0

/* D 项单独限幅。
   误差权重是 ±3000 量级，传感器状态一次跳变就可能让
   (error - last_error) 达到 ±2000 以上。D 项若不单独夹住，
   会瞬间比 P 项还大，把总输出直接顶到限幅上限，
   表现就是过弯后反向猛甩、连续弯来回画龙。
   这里让 D 只做"阻尼"，方向仍由 P 决定。 */
/* 与 PID_Kd 同比放大 1.3 倍：120 -> 156。
   否则 Kd 增大后仍会被旧限幅卡住，D 项实际作用没变大。 */
#define D_TERM_LIMIT        156.0f

/* 积分上限（Ki=0 时不起作用，保留给以后微调） */
#define INTEGRAL_LIMIT      1000.0f

static float integral = 0.0f;
static int16_t last_error = 0;

static float LimitFloat(float value, float min_value, float max_value)
{
    if(value > max_value) value = max_value;
    if(value < min_value) value = min_value;
    return value;
}

static int16_t LimitSpeed(int32_t value)
{
    if(value < 0) return 0;
    if(value > 1000) return 1000;
    return (int16_t)value;
}

void Control_ResetHistory(void)
{
    integral = 0.0f;
    last_error = 0;
    PID_LineError = 0;
    PID_LineLost = 0;
}

void Control_Init(void)
{
    Control_ResetHistory();
    Motor_Stop();
}

void Control_UpdateWithGain(int16_t error, uint8_t line_lost, float gain)
{
    float output;
    float d_term;
    int16_t left;
    int16_t right;

    if(gain <= 0.0f) gain = 1.0f;

    PID_LineError = error;
    PID_LineLost = line_lost;

    if(line_lost)
    {
        Control_ResetHistory();
        Motor_Stop();
        return;
    }

    integral += error;
    integral = LimitFloat(integral, -INTEGRAL_LIMIT, INTEGRAL_LIMIT);

    /* D 项先夹住再参与求和，保证它不会盖过 P 项 */
    d_term = PID_Kd * (float)(error - last_error);
    d_term = LimitFloat(d_term, -D_TERM_LIMIT, D_TERM_LIMIT);

    /* gain 只在左大环这类需要"纠偏再大一点"的特征段里 > 1，
       普通路段仍用 Control_Update（gain=1），行为不变。 */
    output = (PID_Kp * (float)error
           + PID_Ki * integral
           + d_term) * gain;

    output = LimitFloat(output,
                        -(float)PID_MaxCorrection,
                         (float)PID_MaxCorrection);

    left = LimitSpeed((int32_t)(PID_BaseSpeed + LEFT_SPEED_OFFSET + output));
    right = LimitSpeed((int32_t)(PID_BaseSpeed + RIGHT_SPEED_OFFSET - output));

    Motor_Set(left, right);
    last_error = error;
}

void Control_Update(int16_t error, uint8_t line_lost)
{
    Control_UpdateWithGain(error, line_lost, 1.0f);
}

