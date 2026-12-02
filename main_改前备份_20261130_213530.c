#include "stm32f10x.h"
#include <stdint.h>
#include "delay.h"
#include "motor.h"
#include "track.h"
#include "control.h"
#include "pid_param.h"
#include "mpu6050.h"
#include "gimbal.h"
#include "laser.h"

/*============================================================================
  巡线主控（状态机全部集中在主函数内，按优先级仲裁）

  传感器：4 路 DO，PB12/PB13/PB14/PB15  = bit0(左外)/bit1(左内)/bit2(右内)/bit3(右外)
          Track_GetError() 返回 -3000(线在最左) ~ +3000(线在最右)，0 表示丢线

  每帧只走一条分支，优先级从高到低：
    P1  特殊情况正在接管  -> 继续执行该特殊情况，直到完成或超时（超时强制交还）
    P2  丢线保护          -> 带记忆的单向搜索，找不回就反向再搜，仍无则停
    P3  特殊事件检测      -> 直角弯 > 环岛 > 斑马线，命中即接管
    P4  基础层            -> 硬弯强差速（基础转弯） + PID 循迹（基础循迹）

  设计原则：
    1) 基础循迹和基础转弯是底盘，永远保底执行；
    2) 直角弯/环岛/斑马线只是"临时接管"，一律带超时上限，到点必回基础层，
       绝不因为识别错误而把车永久卡死；
    3) 接管结束后有冷却时间，避免同一特征反复触发接管。
============================================================================*/

/*---------------- 循环节拍 ----------------*/
#define LOOP_MS                     10U
#define LOOP_DT                     0.01f

/*---------------- P4 基础循迹 ----------------*/
#define HARD_TURN_ERROR             2500        /* 只剩外侧一路压线 => 急弯 */
#define HARD_TURN_CONFIRM           2U          /* 急弯需连续帧数，滤单帧抖动 */
#define HARD_TURN_FAST_PWM          520
#define HARD_TURN_SLOW_PWM          150

/*---------------- P2 丢线搜索 ----------------*/
#define SEARCH_TIME_MS              1500U
#define STOP_WAIT_MS                60U
#define REACQUIRE_COUNT             2U
#define LOST_SEARCH_PWM_L           300
#define LOST_SEARCH_PWM_R           120

/*---------------- P3 特殊情况：直角弯 ----------------*/
#define CORNER_ENABLE               1
#define CORNER_CONFIRM              2U          /* 0x07/0x0E 连续帧数 */
#define CORNER_COOL_MS              500U        /* 触发后冷却，防抖 */
#define CORNER_MIN_TIME_MS          450U
#define CORNER_MAX_TIME_MS          1500U       /* 接管硬超时，必须交还控制权 */
#define CORNER_TARGET_ANGLE         90.0f
#define CORNER_ANGLE_TOL            5.0f
#define CORNER_EXTRA_ANGLE          25.0f       /* 定角完成后继续多找的余量 */
#define CORNER_TURN_FAST            480
#define CORNER_TURN_SLOW            170
#define CORNER_FIND_FAST            400
#define CORNER_FIND_SLOW            150

/*---------------- P3 特殊情况：环岛 ----------------*/
#define ROUND_ENABLE                1
#define ARC_ERROR_TH                1000     /* 持续偏向一侧判定为弧线 */
#define ARC_CONFIRM_FRAME           45U         /* 连续弧线帧数 => 判定进环岛 */
#define ROUND_SLOW_PWM              170
#define ROUND_FAST_PWM              380
#define ROUND_MAX_TIME_MS           6000U       /* 超时退出，回基础层 */
#define ROUND_EXIT_STRAIGHT         3U          /* 车头回中连续帧数 => 出环岛 */
#define ROUND_COOL_MS               800U

/*---------------- P3 特殊情况：斑马线 ----------------*/
#define ZEBRA_ENABLE                1
#define ZEBRA_CONFIRM               3U          /* 0x0F 连续确认帧数 */
#define ZEBRA_STRIPE_MIN            2U          /* 进线前需见过的条纹切换次数 */
#define ZEBRA_SPEED_PWM             500
#define ZEBRA_PASS_TIME_MS          900U        /* 直行通过时长 */
#define ZEBRA_MAX_TIME_MS           2000U       /* 超时兜底 */
#define ZEBRA_COOL_MS               1000U
#define ZEBRA_WINDOW_MS             700U        /* 条纹特征有效时间窗，超时作废 */

/*---------------- 姿态定角 ----------------*/
/* 车体左转时 yaw 增加则 LEFT=+1，实测反了改成 -1（只能填 ±1，这里是乘数） */
#define LEFT_YAW_SIGN               1.0f
#define RIGHT_YAW_SIGN              (-1.0f)

/* 直角弯以外的定角目标默认值（当前只有直角弯使用定角） */
#define DEFAULT_TARGET_ANGLE        CORNER_TARGET_ANGLE

/*---------------- 接管类型 ----------------*/
#define OV_NONE                     0
#define OV_CORNER                   1
#define OV_ROUNDABOUT               2
#define OV_ZEBRA                    3

/*---------------- 丢线搜索方向 ----------------*/
#define DIR_LEFT                    (-1)
#define DIR_RIGHT                   1

int main(void)
{
    /*====== 初始化用的临时量 ======*/
    uint8_t  mpu_ok;

    /*====== 每帧采样 ======*/
    uint8_t  sensor;
    int16_t  error;
    int16_t  abs_error;

    /*====== 接管仲裁（P1/P3） ======*/
    uint8_t  takeover;             /* 当前接管类型 OV_xxx */
    uint16_t take_time_ms;         /* 本次接管已用时间 */
    uint16_t cool_corner_ms;       /* 直角弯冷却剩余 */
    uint16_t cool_round_ms;        /* 环岛冷却剩余 */
    uint16_t cool_zebra_ms;        /* 斑马线冷却剩余 */

    /*====== 直角弯（接管 1） ======*/
    uint8_t  corner_cnt;           /* 拐点特征连续帧数 */
    int8_t   corner_dir;           /* -1 左拐 / +1 右拐 */
    uint8_t  corner_phase;         /* 0 定角转 / 1 定角后找线 */
    float    corner_start_yaw;
    float    corner_progress;

    /*====== 环岛（接管 2） ======*/
    uint8_t  arc_cnt;              /* 连续单侧弧线帧数 */
    int8_t   arc_dir;              /* 绕行方向 */
    uint8_t  round_exit_cnt;       /* 回中连续帧数 */

    /*====== 斑马线（接管 3） ======*/
    uint8_t  zebra_full_cnt;       /* 全亮连续帧数 */
    uint8_t  zebra_stripe_cnt;     /* 条纹切换次数 */
    uint8_t  zebra_prev_full;

    /*====== 基础转弯（P4） ======*/
    uint8_t  hard_cnt;             /* 急弯方向连续帧数 */
    int8_t   hard_dir;

    /*====== 丢线搜索（P2） ======*/
    uint8_t  lost_cnt;             /* 重新压线连续帧数 */
    int8_t   search_dir;           /* 当前搜索方向 */
    uint8_t  last_sensor;          /* 丢线前最后一次的传感器组合 */
    uint8_t  memo_sensor;          /* 记忆：上次丢线时的组合 */
    uint8_t  memo_valid;
    uint8_t  memo_same_cnt;        /* 同一位置反复丢线次数 */
    uint8_t  search_stage;         /* 0 正向搜 1 停一下 2 反向搜 3 彻底停 */

    /*---------------- 上电初始化 ----------------*/
    SystemCoreClockUpdate();
    Delay_Init();
    Motor_Init();
    Motor_Stop();
    Track_Init();
    Gimbal_Init();
    Laser_Init();
    Laser_Off();
    Control_Init();

    mpu_ok = MPU6050_Init();
    if(mpu_ok)
    {
        Delay_ms(30);
        MPU6050_Calibrate();          /* 校准期间车体必须保持静止 */
    }

    Delay_ms(500);

    /*---------------- 状态变量复位 ----------------*/
    takeover       = OV_NONE;
    take_time_ms   = 0;
    cool_corner_ms = 0;
    cool_round_ms  = 0;
    cool_zebra_ms  = 0;

    corner_cnt        = 0;
    corner_dir        = 0;
    corner_phase      = 0;
    corner_start_yaw  = 0.0f;
    corner_progress   = 0.0f;

    arc_cnt        = 0;
    arc_dir        = 0;
    round_exit_cnt = 0;

    zebra_full_cnt   = 0;
    zebra_stripe_cnt = 0;
    zebra_prev_full  = 0;

    hard_cnt = 0;
    hard_dir = 0;

    lost_cnt     = 0;
    search_dir   = DIR_RIGHT;
    last_sensor  = 0;
    memo_sensor  = 0;
    memo_valid   = 0;
    memo_same_cnt = 0;
    search_stage = 0;

    /*================ 主控循环 ================*/
    while(1)
    {
        if(mpu_ok)
            MPU6050_Update(LOOP_DT);

        sensor = Track_GetSensorState();
        error  = Track_GetError();

        if(sensor != 0)
            last_sensor = sensor;

        /* 冷却计时只减不增 */
        if(cool_corner_ms >= LOOP_MS) cool_corner_ms -= LOOP_MS; else cool_corner_ms = 0;
        if(cool_round_ms  >= LOOP_MS) cool_round_ms  -= LOOP_MS; else cool_round_ms  = 0;
        if(cool_zebra_ms  >= LOOP_MS) cool_zebra_ms  -= LOOP_MS; else cool_zebra_ms  = 0;

        /*=========================================================
          P1 特殊情况正在接管：优先执行完毕，保证动作不被打断
        =========================================================*/
        if(takeover != OV_NONE)
        {
            take_time_ms += LOOP_MS;

            /*---------- 直角弯：定角 90 度 ----------*/
            if(takeover == OV_CORNER)
            {
                if(corner_phase == 0U)
                {
                    if(corner_dir < 0) Motor_Set(CORNER_TURN_SLOW, CORNER_TURN_FAST);
                    else                Motor_Set(CORNER_TURN_FAST, CORNER_TURN_SLOW);

                    if(mpu_ok)
                    {
                        if(corner_dir < 0)
                            corner_progress = (MPU6050_GetYaw() - corner_start_yaw) * LEFT_YAW_SIGN;
                        else
                            corner_progress = (MPU6050_GetYaw() - corner_start_yaw) * RIGHT_YAW_SIGN;

                        if(corner_progress < 0.0f) corner_progress = 0.0f;
                    }

                    /* 到位（且超过最短时间）转找线；没到位绝不退出 */
                    if(take_time_ms >= CORNER_MIN_TIME_MS &&
                       take_time_ms <  CORNER_MAX_TIME_MS)
                    {
                        if(!mpu_ok && sensor != 0)
                        {
                            /* 无姿态传感器：压到线就进入找线阶段 */
                            corner_phase = 1U;
                        }
                        else if(mpu_ok && corner_progress >= (CORNER_TARGET_ANGLE - CORNER_ANGLE_TOL))
                        {
                            corner_phase = 1U;
                        }
                    }
                }
                else
                {
                    /* 定角完成后继续低速找线 */
                    if(corner_dir < 0) Motor_Set(CORNER_FIND_SLOW, CORNER_FIND_FAST);
                    else                Motor_Set(CORNER_FIND_FAST, CORNER_FIND_SLOW);

                    if(sensor != 0)
                    {
                        if(lost_cnt < REACQUIRE_COUNT) lost_cnt++;
                    }
                    else lost_cnt = 0;

                    if(lost_cnt >= REACQUIRE_COUNT)
                    {
                        /* 交还控制权给基础层 */
                        takeover = OV_NONE;
                        corner_cnt = 0;
                        corner_dir = 0;
                        hard_cnt   = 0;
                        Control_ResetHistory();
                        cool_corner_ms = CORNER_COOL_MS;
                        continue;
                    }

                    /* 过了目标角还找不到线：换丢线记忆搜索兜底 */
                    if(mpu_ok && corner_progress >= (CORNER_TARGET_ANGLE + CORNER_EXTRA_ANGLE))
                    {
                        search_dir = (corner_dir < 0) ? DIR_RIGHT : DIR_LEFT;
                        takeover   = OV_NONE;
                        corner_cnt = 0;
                        search_stage = 0;
                        Control_ResetHistory();
                        cool_corner_ms = CORNER_COOL_MS;
                        continue;
                    }
                }

                /* 直角弯硬超时：强制交还，按丢线处理，绝不卡死 */
                if(take_time_ms >= CORNER_MAX_TIME_MS)
                {
                    search_dir = (corner_dir < 0) ? DIR_RIGHT : DIR_LEFT;
                    takeover   = OV_NONE;
                    corner_cnt = 0;
                    search_stage = 0;
                    Control_ResetHistory();
                    cool_corner_ms = CORNER_COOL_MS;
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            /*---------- 环岛：持续固定弧线绕行 ----------*/
            if(takeover == OV_ROUNDABOUT)
            {
                if(arc_dir < 0) Motor_Set(ROUND_SLOW_PWM, ROUND_FAST_PWM);
                else            Motor_Set(ROUND_FAST_PWM, ROUND_SLOW_PWM);

                /* 出环岛判据：车头回到接近居中并保持几帧 */
                if(sensor != 0 && error > -ARC_ERROR_TH && error < ARC_ERROR_TH)
                {
                    if(round_exit_cnt < 250U) round_exit_cnt++;
                }
                else round_exit_cnt = 0;

                if(round_exit_cnt >= ROUND_EXIT_STRAIGHT || take_time_ms >= ROUND_MAX_TIME_MS)
                {
                    takeover = OV_NONE;
                    arc_cnt  = 0;
                    arc_dir  = 0;
                    round_exit_cnt = 0;
                    hard_cnt = 0;
                    Control_ResetHistory();
                    cool_round_ms = ROUND_COOL_MS;
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            /*---------- 斑马线：锁直行冲过去，忽略所有转向 ----------*/
            if(takeover == OV_ZEBRA)
            {
                Motor_Set(ZEBRA_SPEED_PWM, ZEBRA_SPEED_PWM);

                if(take_time_ms >= ZEBRA_PASS_TIME_MS ||
                   take_time_ms >= ZEBRA_MAX_TIME_MS)
                {
                    takeover = OV_NONE;
                    zebra_full_cnt   = 0;
                    zebra_stripe_cnt = 0;
                    hard_cnt = 0;
                    Control_ResetHistory();
                    cool_zebra_ms = ZEBRA_COOL_MS;
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            takeover = OV_NONE;   /* 未知接管类型，复位回基础层 */
        }

        /*=========================================================
          P2 丢线保护：全白没线，先按记忆方向找线，不判特殊事件
        =========================================================*/
        if(sensor == 0)
        {
            if(search_stage == 3U)
            {
                Motor_Stop();
                Delay_ms(LOOP_MS);
                continue;
            }

            /* 丢线瞬间：记录/比对特征，决定是否反向找 */
            if(lost_cnt == 0U)
            {
                uint8_t sig = last_sensor;

                if(sig != 0)
                {
                    if(memo_valid && sig == memo_sensor)
                    {
                        memo_same_cnt++;
                        if((memo_same_cnt & 1U) != 0U)
                            search_dir = (int8_t)(-search_dir);
                    }
                    else
                    {
                        memo_sensor = sig;
                        memo_valid  = 1;
                        memo_same_cnt = 0;
                        if(error < 0)               search_dir = DIR_LEFT;
                        else if(error > 0)          search_dir = DIR_RIGHT;
                        else if(sig & 0x03U)        search_dir = DIR_RIGHT;
                        else if(sig & 0x0CU)        search_dir = DIR_LEFT;
                    }
                }
                lost_cnt = 1U;
            }

            if(search_stage == 1U)
            {
                Motor_Stop();
                take_time_ms += LOOP_MS;
                if(take_time_ms >= STOP_WAIT_MS)
                {
                    search_dir = (int8_t)(-search_dir);
                    search_stage = 2U;
                    take_time_ms = 0;
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            /* 单向低速巡找 */
            if(search_dir < 0) Motor_Set(LOST_SEARCH_PWM_R, LOST_SEARCH_PWM_L);
            else               Motor_Set(LOST_SEARCH_PWM_L, LOST_SEARCH_PWM_R);

            take_time_ms += LOOP_MS;
            if(take_time_ms >= SEARCH_TIME_MS)
            {
                if(search_stage == 0U)
                {
                    Motor_Stop();
                    search_stage = 1U;
                    take_time_ms = 0;
                }
                else
                {
                    Motor_Stop();
                    search_stage = 3U;
                    Control_ResetHistory();
                }
            }
            Delay_ms(LOOP_MS);
            continue;
        }

        /* 重新压线：清空丢线搜索状态，回到正常处理 */
        if(search_stage != 0U)
        {
            search_stage = 0;
            take_time_ms = 0;
            Control_ResetHistory();
        }
        lost_cnt = 0;
        take_time_ms = 0;

        /*=========================================================
          P3 特殊事件检测（命中即接管）：直角弯 > 环岛 > 斑马线
        =========================================================*/

        /*---------- 特征 A：直角弯（三路透黑 0x07 / 0x0E） ----------*/
#if CORNER_ENABLE
        if(sensor == 0x07U || sensor == 0x0EU)
        {
            int8_t cd = (sensor == 0x07U) ? -1 : 1;

            if(cd == corner_dir) corner_cnt++;
            else
            {
                corner_dir = cd;
                corner_cnt = 1U;
            }

            if(cool_corner_ms == 0U && corner_cnt >= CORNER_CONFIRM)
            {
                takeover       = OV_CORNER;
                take_time_ms   = 0;
                corner_phase   = 0U;
                corner_progress = 0.0f;
                corner_start_yaw = MPU6050_GetYaw();
                lost_cnt       = 0;
                hard_cnt       = 0;
                corner_cnt     = 0;
                arc_cnt        = 0;
                Control_ResetHistory();
                continue;
            }
        }
        else corner_cnt = 0;
#endif

        /*---------- 特征 B：斑马线（全亮连续 + 之前有条纹切换） ----------*/
#if ZEBRA_ENABLE
        if(sensor == 0x0FU)
        {
            if(zebra_prev_full == 0U && zebra_full_cnt < 250U) zebra_full_cnt++;

            if(cool_zebra_ms == 0U &&
               zebra_full_cnt >= ZEBRA_CONFIRM &&
               zebra_stripe_cnt >= ZEBRA_STRIPE_MIN)
            {
                takeover = OV_ZEBRA;
                take_time_ms = 0;
                zebra_full_cnt = 0;
                zebra_stripe_cnt = 0;
                corner_cnt = 0;
                arc_cnt = 0;
                Control_ResetHistory();
                continue;
            }
            zebra_prev_full = 1U;
        }
        else
        {
            /* 全亮 <-> 全灭 交替 = 斑马线条纹特征 */
            if(zebra_prev_full == 1U && sensor != 0U && zebra_stripe_cnt < 250U)
                zebra_stripe_cnt++;

            zebra_prev_full = 0U;
            zebra_full_cnt = 0;
        }
#endif

        /*---------- 特征 C：环岛（长时间单侧弧线） ----------*/
#if ROUND_ENABLE
        if(error <= (int16_t)(-ARC_ERROR_TH))
        {
            if(arc_dir < 0) arc_cnt++;
            else { arc_dir = -1; arc_cnt = 1U; }
        }
        else if(error >= (int16_t)ARC_ERROR_TH)
        {
            if(arc_dir > 0) arc_cnt++;
            else { arc_dir = 1; arc_cnt = 1U; }
        }
        else arc_cnt = 0;

        if(cool_round_ms == 0U && arc_cnt >= ARC_CONFIRM_FRAME)
        {
            takeover = OV_ROUNDABOUT;
            take_time_ms = 0;
            round_exit_cnt = 0;
            arc_cnt = 0;
            Control_ResetHistory();
            continue;
        }
#endif

        /*=========================================================
          P4 基础层：急弯强差速（基础转弯） / PID 循迹（基础循迹）
        =========================================================*/
        abs_error = (error < 0) ? (int16_t)(-error) : error;

        if(abs_error >= HARD_TURN_ERROR)
        {
            int8_t hd = (error < 0) ? -1 : 1;

            if(hd == hard_dir) hard_cnt++;
            else
            {
                hard_dir = hd;
                hard_cnt = 1U;
            }

            if(hard_cnt >= HARD_TURN_CONFIRM)
            {
                if(hd < 0) Motor_Set(HARD_TURN_SLOW_PWM, HARD_TURN_FAST_PWM);
                else       Motor_Set(HARD_TURN_FAST_PWM, HARD_TURN_SLOW_PWM);

                Control_ResetHistory();
                Delay_ms(LOOP_MS);
                continue;
            }
        }
        else
        {
            hard_cnt = 0;
            hard_dir = 0;
        }

        /* 基础循迹：PID 差速（参数在 pid_param.c 里调） */
        Control_Update(error, 0U);

        Delay_ms(LOOP_MS);
    }
}
