#include "stm32f10x.h"
#include <stdint.h>
#include "delay.h"
#include "motor.h"
#include "track.h"
#include "control.h"
#include "pid_param.h"
#include "mpu6050.h"

/*============================================================================
  巡线主控 = 基础层（循迹+急弯+丢线找回） + 分区层（按赛道分段管控）

  硬件：
    STM32F103C8T6 + TB6612(PWM 0~1000, PA0/PA1, 方向 PA4~PA7, STBY PB0)
    4 路 DO 灰度：PB12/PB13/PB14/PB15 = bit0(左外)/bit1(左内)/bit2(右内)/bit3(右外)
    MPU6050：软件 I2C，PB6=SCL PB7=SDA，地址 0x68，只用 Z 轴航向角
    激光(PB1)与云台舵机(TIM1/PA8,PA9)已从本程序移除，不再初始化，
    gimbal.c / laser.c 仍在工程里但主程序不调用，需要时再加回来。

  当前方案（按道路特征逐步推进，不再按时间分区）：
    1) ZONE_ENABLE=0，旧的时间/转角分区表保留备查，但不参与控制；
    2) 第一段：向左大圆环——只用中间两路 S2/S3 循迹，RING_GAIN 加大纠偏；
    3) 全黑计数：第 1、2 次正常循迹；第 2~3 次之间丢线则前冲并带中间两路循迹；
    4) 第 3 次全黑：以 20% 速度向左转 0.5s，之后只用中间两路循迹直行，直到重新上电；
    5) 直行途中若外侧探头出现短时间黑白不断交替（斑马线/条纹），自动屏蔽 S1/S4，
       只用中间两路 S2/S3 循迹，条纹结束后恢复；
    6) 直角弯/环岛/斑马线检测本阶段关闭，后续再按特征逐段开启。
============================================================================*/

/*---------------- 循环节拍 ----------------*/
#define LOOP_MS                     10U
#define LOOP_DT                     0.01f

/*---------------- 分区层总开关 ----------------*/
/* 0 = 关闭按【时间/转角】切分区的老办法，改由道路特征逐步推进（当前选择）
   1 = 启用旧分区表（保留备查，不再使用） */
#define ZONE_ENABLE                 0

/*---------------- 上电宽限期（ms）----------------*/
/* 通电后保持停转的时间，用来：摆正车辆、手离开车身、让陀螺仪在
   完全静止下完成零偏采样。设 0 表示取消，一上电立即开始循迹。
   注意 MPU6050_Calibrate() 已在初始化里采样 300 次，这段是额外余量。 */
#define START_GRACE_MS              1000U

/*================ 分区配置表（你需要标定的就是这里的数字） ================*/

/* 该区怎么玩 */
#define ZM_TRACK                    0   /* 正常循迹（含基础急弯/丢线找回） */
#define ZM_STRAIGHT                 1   /* 开环直行：陀螺仪纠偏硬冲过去 */
#define ZM_LOOP                     2   /* 强制绕行：岔口不许直行，累计转角出区 */
#define ZM_STOP                     3   /* 停车 */

/* 怎么离开这个区 */
#define ZE_TIME                     0   /* 时间到 t_ms */
#define ZE_ANGLE                    1   /* 累计转角到 ang */
#define ZE_TIME_OR_LINE             2   /* 时间到，或重新看到居中黑线（开环段兜底） */
#define ZE_ANGLE_OR_TIME            3   /* 转角到 或 时间到，先到为准（防卡死） */

/* 允许在本区自动触发的特征（不写就等于关掉，避免误判） */
#define F_ZEBRA                     0x01U   /* 斑马线冲刺 */
#define F_ROUND                     0x02U   /* 事件式环岛 */
#define F_CORNER                    0x04U   /* 直角弯原地转 */

/* 分区数量固定 9 段，名字见下表注释，不需要的段直接填 ZM_TRACK 即可 */
#define ZONE_A                      0       /* 起点 -> 大环（螺旋），必须绕完 */
#define ZONE_B                      1       /* 斜斑马线 + 点阵区，开环直冲 */
#define ZONE_C                      2       /* 八边形环：必须进环，禁止抄近道 */
#define ZONE_D                      3       /* 锯齿线：低速循迹硬扛 */
#define ZONE_E                      4       /* 螺旋圈：连续绕多圈 */
#define ZONE_F                      5       /* 虚线段：开环直行 + 纠偏 */
#define ZONE_G                      6       /* 迷宫：靠直角弯原地转 */
#define ZONE_H                      7       /* 抄近道：强制走直线，不跟弯道 */
#define ZONE_I                      8       /* 终点：停车 */
#define ZONE_NUM                    9

typedef struct
{
    uint8_t  mode;      /* 运行模式 ZM_xxx */
    uint8_t  exit;      /* 退出方式 ZE_xxx */
    uint16_t t_ms;      /* 标定：本区持续时长(ms) */
    float    ang;       /* 标定：本区累计转角(度) */
    uint16_t speed;     /* 循迹基础速度 / 直行速度(0~1000) */
    uint16_t fast;      /* 绕行时快轮 PWM */
    uint16_t slow;      /* 绕行时慢轮 PWM */
    uint8_t  feat;      /* 允许的特征位 F_xxx */
    int8_t   dir;       /* 绕行方向：-1 左，1 右，0 由本区首帧偏差自动判 */
} ZoneCfg;

/* 注意：下面所有 t_ms / ang 都是【占位初值】，必须用实车跑几圈标定后才能填真值。
   未标定时请把 ZONE_ENABLE 保持为 0。 */
static const ZoneCfg g_zone[ZONE_NUM] =
{
    /* mode         exit              t_ms    ang    speed fast slow  feat              dir */
    { ZM_LOOP,      ZE_ANGLE_OR_TIME, 9000U,  350.0f,  0,   380, 170,  F_CORNER,          0 }, /* A 大环 */
    { ZM_STRAIGHT,  ZE_TIME,          1200U,    0.0f, 520,   0,   0,   0,                 0 }, /* B 斑马线+点阵 */
    { ZM_LOOP,      ZE_ANGLE_OR_TIME, 9000U,  350.0f,  0,   380, 170,  F_CORNER,          0 }, /* C 八边形环 */
    { ZM_TRACK,     ZE_TIME,          2500U,    0.0f, 380,   0,   0,   0,                 0 }, /* D 锯齿线 */
    { ZM_LOOP,      ZE_ANGLE_OR_TIME, 12000U, 720.0f,  0,   360, 150,  F_CORNER,          0 }, /* E 螺旋圈 */
    { ZM_STRAIGHT,  ZE_TIME_OR_LINE,  1500U,    0.0f, 560,   0,   0,   0,                 0 }, /* F 虚线段 */
    { ZM_TRACK,     ZE_TIME,          6000U,    0.0f, 360,   0,   0,   F_CORNER,          0 }, /* G 迷宫 */
    { ZM_STRAIGHT,  ZE_TIME,          1000U,    0.0f, 560,   0,   0,   0,                 0 }, /* H 抄近道 */
    { ZM_STOP,      ZE_TIME,          0U,       0.0f,  0,    0,   0,   0,                 0 }  /* I 终点 */
};

/*---------------- 直行纠偏参数（可调） ----------------*/
#define STRAIGHT_KP                 30.0f    /* 每偏 1 度，修正多少 PWM */
#define STRAIGHT_MAX_FIX            160     /* 纠偏量上限，防止猛打 */
#define STRAIGHT_LINE_FRAME         4U      /* 开环段"提前见线"需连续帧数 */

/*---------------- 姿态定角 ----------------*/
/* 车体左转时 yaw 增加则填 +1，实测反了就改成 -1（只能填 ±1，这里是乘数） */
#define LEFT_YAW_SIGN               1.0f
#define RIGHT_YAW_SIGN              (-1.0f)

/*---------------- 回显标定数据（OLED 飞线接 PB8=SCL / PB9=SDA） ----------------*/
/* 1 = 跑完分区停车后，在 OLED 上循环显示每区实测耗时和转角，方便回填配置表 */
#define DEBUG_SHOW_ZONE             0

/* 1 = 基础循迹阶段实时显示传感器/误差/航向/接管状态。
   调基础循迹时非常有用：能直接看到拐角时读到的是 0x0F 还是 0x07、
   误差跳变有多大、有没有被拐角逻辑接管。
   注意：软件 I2C 刷一屏约 1~2ms，会偶发拖慢循环节拍，
   正式跑圈计时前请改回 0。 */
#define DEBUG_LIVE                  1

#if DEBUG_SHOW_ZONE || DEBUG_LIVE
#include "OLED.h"
#endif

#if DEBUG_SHOW_ZONE
static const char *const g_zone_name[ZONE_NUM] =
{
    "A", "B", "C", "D", "E", "F", "G", "H", "END"
};
#endif

/*---------------- P4 基础循迹 ----------------*/
/* 门槛从 2500 降到 1800，是为了接住 ±2000 这一档：
   0x03（左外+左内）和 0x0C（右内+右外）时误差正好是 ±2000，
   也就是"中间两个探头都没读到线、线已经滑到一侧"的典型弯道状态。
   原来门槛 2500 卡在它上面，这一档只能交给 PID 慢慢纠，
   表现就是"转弯不及时、基础弯道循迹变差"。
   降到 1800 后 ±2000 由强差速直接接管，转得果断。 */
#define HARD_TURN_ERROR             1800
#define HARD_TURN_CONFIRM           2U          /* 急弯需连续帧数，滤单帧抖动 */
#define HARD_TURN_FAST_PWM          520
#define HARD_TURN_SLOW_PWM          200         /* 与电机最低占空比一致，避免只响不转 */

/*---------------- P2 丢线找回（不停车） ----------------*/
#define REACQUIRE_COUNT             3U          /* 重新压线需连续帧数 */

/* 原地转改用"单侧转"（绕静止内轮），不再后退，见 Motor_Pivot()：
   外轮 = LOST_PIVOT_PWM + LOST_CREEP_PWM，内轮 = LOST_CREEP_PWM。
   内轮给 0 = 真正停住，转向半径约半个轮距，视觉上就是原地转。
   注意：内轮只要是非零，就会被 motor.c 的 MOTOR_MIN_PWM(200) 抬上去，
   变成"内轮也在慢慢前进"，转得没那么锐。想要最锐的就保持 0。 */
#define LOST_PIVOT_PWM              320         /* 外轮转速 */
#define LOST_CREEP_PWM              0           /* 内轮分量：0=真停(原地转)，>0=带前进 */
#define LOST_HALF_TURN_MS           900U        /* 同方向找够仍未找到 => 换另一侧 */

/* 以下三项已停用（丢线不再先弧线前进），保留备查，改回时取消注释 */
/* #define LOST_ARC_MS         400U */
/* #define LOST_ARC_FAST_PWM   320  */
/* #define LOST_ARC_SLOW_PWM   200  */

/*---------------- P1 特殊情况：直角弯（原地旋转找线） ----------------*/
/* 三个特征检测都可以单独关成 0。
   调基础循迹阶段建议先全关（都填 0），确认车能纯靠循迹+急弯跑通，
   再一个、一个地打开——一次开一个，否则出问题不知道是谁干的。

   为什么默认把直角弯判据收紧到 6 帧：
   0x07(左外+左内+右内) / 0x0E(左内+右内+右外) 这两种"三路透黑"
   在【普通弯道】上也很常见（线粗 + 探头间距小 时更频繁）。
   原来只要连续 2 帧（20ms）就判定直角弯并原地转，最长转 3.5 秒，
   表现就是"正常弯道突然原地打转"——这不是循迹不行，是被误接管了。
   真正的直角弯横线会持续压住探头几十毫秒以上，所以用 6 帧(60ms)过滤。*/
/* 本阶段先只验证"左大环 + 全黑规则"，直角弯暂关，避免环内 0x07 被误判成直角弯。
   下一步确认左大环跑顺后再改回 1。 */
#define CORNER_ENABLE               0
#define CORNER_CONFIRM              1U          /* 三路同时压黑线即触发（不再等6帧） */
#define CORNER_COOL_MS              500U        /* 转完冷却，防回头线重复触发 */
#define CORNER_STOP_MS              120U        /* 先停车：进入后两轮全停这么久，再开始原地转 */
#define CORNER_MIN_TIME_MS          150U        /* 原地转最短时间，滤掉 yaw 抖动误判到位 */
#define CORNER_TARGET_ANGLE         90.0f       /* 原地转角目标 */
#define CORNER_ANGLE_TOL            5.0f        /* 到位容差：转到 90±5° 即停 */
#define CORNER_SPIN_PWM             380         /* 两轮反向等速原地转占空比，必须 > 电机死区 200 */
#define CORNER_SPIN_FALLBACK_MS     700U        /* 无 MPU 时按时间近似 90°，需实车微调 */
#define CORNER_ABS_MS               2000U       /* 硬超时（含停车120ms），到点必定交还基础层，绝不卡死 */

/*--- 说明 ---
   直角弯改为：三路同时压黑线 -> 停车 -> 两轮反向纯原地转 90° -> 回基础巡线。
   不再"先弧线前进再搜线"，也不再靠看到居中线才退出。
   下面的弧线/单侧转参数已停用，保留仅作备查，当前代码不再引用。 */
#define CORNER_PIVOT_PWM            430         /* 停用备查 */
#define CORNER_CREEP_PWM            120         /* 停用备查 */
#define CORNER_ARC_FAST_PWM         420         /* 停用备查 */
#define CORNER_ARC_SLOW_PWM         180         /* 停用备查 */

/*---------------- P1 特殊情况：事件式环岛 ----------------*/
/* 默认关闭。ARC_CONFIRM_FRAME=45 意味着"连续 450ms 单侧偏差"才进环岛，
   但你赛道上的螺旋圈、八边形环本身就会让车长时间单侧偏差，
   一旦误触发就会盲打方向最多 6 秒，直接冲出赛道。
   基础循迹阶段先靠 PID + 急弯强差速过这些弯，跑通后再考虑开它。 */
#define ROUND_ENABLE                0
#define ARC_ERROR_TH                1000        /* 持续偏向一侧判定为弧线 */
#define ARC_CONFIRM_FRAME           45U         /* 连续弧线帧数 => 判定进环岛 */
#define ROUND_SLOW_PWM              170
#define ROUND_FAST_PWM              380
#define ROUND_MAX_TIME_MS           6000U       /* 超时退出，回基础层 */
#define ROUND_EXIT_STRAIGHT         3U          /* 车头回中连续帧数 => 出环岛 */
#define ROUND_COOL_MS               800U

/*---------------- P1 特殊情况：斑马线 ----------------*/
/* 默认关闭。斑马线判据是"四路全黑连续几帧"，而拐角横线也是四路全黑，
   两者在 4 路 DO 上几乎无法区分。开着它，直角弯会被当成斑马线
   直接直行冲过去 -> 丢线 -> 原地打转，正是你说的现象。
   基础循迹阶段先关掉，等地基稳了再用"分区门控"只在 B 段开启 */
#define ZEBRA_ENABLE                0
#define ZEBRA_FULL_CONFIRM          3U          /* 四路全黑连续帧数 */
#define ZEBRA_STRIPE_MIN            2U          /* 进线前需见过的条纹切换次数 */
#define ZEBRA_STRIPE_WINDOW_MS      700U        /* 条纹特征有效时间窗 */
#define ZEBRA_SPEED_PWM             500
#define ZEBRA_PASS_TIME_MS          900U        /* 直行通过时长 */
#define ZEBRA_MAX_TIME_MS           2000U       /* 超时兜底 */
#define ZEBRA_COOL_MS               1000U

/*---------------- P1 特殊情况：四路全黑计数冲刺状态机 ----------------*/
/* 规则：第 1、2 次遇到四路全黑 -> 不做任何额外动作，正常循迹；
         第 2 次与第 3 次之间丢线 -> 向前冲刺并保持中间两路循迹；
         第 3 次遇到四路全黑 -> 20% 速度向左转 0.5s，
         之后只用中间两路（S2/S3）循迹直行（见 OV_ALIGN / OV_MID_ONLY）。

   为什么要"边沿计数"而不是每帧计数：
   四路全黑会连续保持很多帧（横线比车宽 + 车速慢时可达上百 ms），
   若每帧 +1，压一次横线就直接爆到第三次。所以按
   "确认进入全黑 -> 确认离开全黑" 算完整的一次事件，才 +1。

   注意：开启本状态机后，必须把四路全黑从直角弯判定里拿掉
   （见下方特征 A 的注释），否则全黑会先被直角弯接管，
   变成原地转弯而不是冲刺。 */
#define BLACK_COUNT_ENABLE          1
#define BLACK_FULL_CONFIRM          2U          /* 连续几帧全黑 => 确认进入 */
#define BLACK_RELEASE_FRAMES        2U          /* 连续几帧非全黑 => 确认离开，计一次 */
#define BLACK_TRIGGER_N             3U          /* 第几次全黑触发摆正+直行 */
#define DASH_TIME_MS                1000U       /* 第 3、4 次冲刺时长 */
#define DASH_DOUBLE_FROM_N          5U          /* 从第几次起冲刺时长翻倍 */
#define DASH_TIME_LONG              (DASH_TIME_MS * 2U)  /* 第 5 次及以后 = 2000ms */
#define DASH_SPEED_PWM              700         /* 冲刺基础速度（0~1000） */
/* 冲刺时中间两路的纠偏力度：dir2 只有 -1/0/+1 三档，
   所以这个值就是"弯内轮比弯外轮慢多少"。
   冲刺跑偏 -> 加大；冲刺抖得厉害 -> 减小（给 0 就是纯直行） */
#define DASH_TURN_PWM               120
#define DASH_COOL_MS                800U        /* 冲刺结束后冷却，防同一段线反复触发 */

/*--- 第2次与第3次全黑之间丢线：前冲并保持循迹 ---*/
/* 原逻辑是弧线 + 原地转找线；本规则改为直接向前冲。
   冲刺过程中一旦重新压到线就恢复循迹纠偏，撞到全黑则升级为冲刺。 */
#define LOST_DASH_PWM               600         /* 前冲基础速度（0~1000） */
#define LOST_DASH_MAX_MS            1200U       /* 前冲上限，到点仍无可见线则退回原地找线 */
#define LOST_DASH_LINE_FRAME        3U          /* 连续几帧可见线 => 认定找回，退出前冲 */

/*---------------- 道路特征段落 1：向左大圆环 ----------------*/
/* 不再用时间分区，改由传感器特征推进：
   进入：中间左路(S2)持续压线、中间右路(S3)未压线，即线稳定偏左；
   段内：只用中间两路算误差，并按 RING_GAIN 放大纠偏；
   退出：重新看到居中(0x06)或线偏右(S3 压线)并持续若干帧。
   RING_MAX_MS 只是防卡死兜底，不参与段落划分。 */
#define RING_ENABLE                 1
#define RING_ENTER_FRAMES           12U         /* 持续偏左 120ms 才认定进环 */
#define RING_EXIT_FRAMES            6U          /* 回中/偏右持续 60ms 才出环 */
#define RING_MAX_MS                 12000U      /* 安全兜底，不是分区计时 */
#define RING_GAIN                   1.6f        /* 本段纠偏倍率：弯道纠偏再大一点 */

/*---------------- 第三次全黑：20% 速度左转 0.5s，再只用中间两路直行 ----------------*/
/* 第三次全黑 = 触发动作点：以 20% 占空比向左转 0.5s，然后进入 OV_MID_ONLY，
   此后只用中间两路 S2/S3 循迹直行，直到重新上电。
   20% 取 200/1000：正好等于 motor.c 的 MOTOR_MIN_PWM，
   既真的是 20% 速度，又不会出现"只响不转"。左转用 Motor_Pivot：
   左轮停(0)、右轮 200，绕左轮转，不后退。 */
#define OV_ALIGN_AFTER_BLACK        1
#define OV_STOP_AFTER_BLACK         0   /* 旧的"锁存停车"，已停用，保留备查 */

#define TURN20_SPEED_PWM            200         /* 20% 速度（0~1000），= 电机死区 */
#define TURN20_TIME_MS              500U        /* 左转持续时间 0.5s */
#define MID_ONLY_TURN_PWM           140         /* 中间两路循迹时每档方向的差速量 */

/*---------------- 黑白快速交替检测（条纹/斑马线）----------------*/
/* 直行途中外侧探头 S1/S4 若在短时间窗口内来回跳变，说明压到黑白交替条纹。
   此时屏蔽 S1/S4，只用 S2/S3 算循迹误差，避免外侧被斜条反复带偏。
   条纹消失（窗口内不再跳变）并稳定一段时间后自动恢复四路循迹。 */
#define FLICKER_ENABLE              1
#define FLICKER_WINDOW_MS           300U        /* 统计窗口：300ms */
#define FLICKER_MIN_CHANGES         6U          /* 窗口内外侧状态跳变 >=6 次 => 判为条纹 */
#define FLICKER_HOLD_MS             600U        /* 触发后至少屏蔽 600ms，防抖 */
#define FLICKER_STABLE_MS           400U        /* 连续这么久无跳变才恢复四路 */

/*---------------- 接管类型 ----------------*/
#define OV_NONE                     0
#define OV_CORNER                   1
#define OV_ROUNDABOUT               2
#define OV_ZEBRA                    3
#define OV_DASH                     4
#define OV_LOST_DASH                5
#define OV_RING                     6   /* 向左大圆环：中间两路循迹 + 加大纠偏 */
#define OV_ALIGN                    7   /* 第三次全黑后：20% 速度左转 0.5s */
#define OV_MID_ONLY                 8   /* 左转完成：只用中间两路循迹直行 */

/*---------------- 转向方向 ----------------*/
#define DIR_LEFT                    (-1)
#define DIR_RIGHT                   1

/*---------------- 分区层运行状态 ----------------*/
static uint8_t  g_mpu_ok     = 0;
static uint8_t  z_zone       = ZONE_A;      /* 当前分区号 */
static uint8_t  z_done       = 0;           /* 1 = 已到终点，停在这 */
static uint8_t  g_launched   = 0;           /* 0 = 还在上电宽限期内 */
static uint32_t z_start_ms   = 0;           /* 本区开始时刻 */
static uint32_t z_now_ms     = 0;           /* 上电累计毫秒 */
static float    z_yaw0       = 0.0f;        /* 本区起始航向 */
static float    z_angle      = 0.0f;        /* 本区累计转角（带符号） */
static int8_t   z_loop_dir   = 0;           /* 绕行方向 */
static uint8_t  z_line_cnt   = 0;           /* 开环段见线计数 */
#if ZONE_ENABLE || DEBUG_SHOW_ZONE
static uint32_t z_cost_ms[ZONE_NUM];        /* 实测：每区耗时 */
static int16_t  z_cost_deg[ZONE_NUM];       /* 实测：每区转角 */
#endif

/* 单侧转（绕静止轮）：dir<0 左转，dir>0 右转；creep 为内轮前进分量
   旧写法是 Motor_Set(-pivot + creep, pivot + creep)，展开后内轮是负值
   = 两轮反向 = 坦克式转，车会一边后退一边甩头，这就是"后退找线"。
   现在改成内轮 0（或 creep）、外轮 pivot + creep，两轮都非负：
   车绕着停住的内轮转，转向半径约为半个轮距，视觉上就是原地转，
   且绝不会后退。内轮给 0 时不受 motor.c 的最低占空比抬升
   （那里只对非零值生效），能真正停住。 */
static void Motor_Pivot(int8_t dir, int16_t pivot, int16_t creep)
{
    if(creep < 0) creep = 0;

    if(dir < 0) Motor_Set(creep, (int16_t)(pivot + creep));   /* 左转：内轮停/慢，右轮进 */
    else        Motor_Set((int16_t)(pivot + creep), creep);   /* 右转：左轮进，内轮停/慢 */
}

/* 车头下方是否已经压在一条正常的线上（中间任一路压线即可）。
   只被旧分区层的开环直行段使用；道路特征方案不用它。 */
#if ZONE_ENABLE
static uint8_t Track_IsCenteredLine(uint8_t s)
{
    if(s == 0x07U || s == 0x0EU || s == 0x0FU) return 0U;
    return (uint8_t)(((s & 0x06U) != 0U) ? 1U : 0U);
}
#endif

/* 只用中间两路（S2 左内 / S3 右内）算方向。
   冲刺时两侧探头容易被斑马线斜杠干扰，中间两路压在主线上最可靠。
   返回 -1 往左修，+1 往右修，0 保持直行（含双压、双空两种情况） */
static int8_t Track_GetError2Mid(uint8_t s)
{
    uint8_t ml = (uint8_t)((s & 0x02U) != 0U);
    uint8_t mr = (uint8_t)((s & 0x04U) != 0U);

    if(ml && !mr) return -1;
    if(mr && !ml) return  1;
    return 0;
}

/* 黑白快速交替检测：触发后只用中间两路 */
#if FLICKER_ENABLE
static uint16_t flicker_win_ms    = 0;   /* 统计窗口剩余毫秒 */
static uint8_t  flicker_changes   = 0;   /* 本窗口内外侧状态跳变次数 */
static uint8_t  flicker_prev_out  = 0;   /* 上一帧外侧两路状态(S1/S4) */
static uint8_t  flicker_mid_only  = 0;   /* 1 = 当前屏蔽 S1/S4 */
static uint16_t flicker_hold_ms   = 0;   /* 触发后的最短屏蔽倒计时 */
static uint16_t flicker_stable_ms = 0;   /* 连续无跳变时长，用于恢复 */
static int16_t  flicker_hold_err  = 0;   /* 中间两路都丢线时的方向记忆 */
#endif

#if FLICKER_ENABLE
/* 黑白交替检测：只看外侧 S1/S4 的跳变次数。
   窗口内跳变够多 => 判为条纹，锁存为"只用中间两路"；
   之后连续 FLICKER_STABLE_MS 无跳变且过了最短屏蔽时间才恢复四路。 */
static uint8_t Flicker_Update(uint8_t s)
{
    uint8_t out = (uint8_t)(s & 0x09U);   /* bit0 左外 + bit3 右外 */

    if(out != flicker_prev_out)
    {
        flicker_changes++;
        flicker_prev_out = out;
        flicker_stable_ms = 0U;
    }
    else if(flicker_stable_ms < FLICKER_STABLE_MS)
    {
        flicker_stable_ms += LOOP_MS;
    }

    if(flicker_win_ms >= LOOP_MS) flicker_win_ms -= LOOP_MS;
    if(flicker_win_ms == 0U)
    {
        if(flicker_changes >= FLICKER_MIN_CHANGES)
        {
            flicker_mid_only = 1U;
            flicker_hold_ms  = FLICKER_HOLD_MS;
        }
        flicker_changes  = 0U;
        flicker_win_ms   = FLICKER_WINDOW_MS;
    }

    if(flicker_hold_ms >= LOOP_MS) flicker_hold_ms -= LOOP_MS;
    else                           flicker_hold_ms = 0U;

    if(flicker_mid_only && flicker_hold_ms == 0U &&
       flicker_stable_ms >= FLICKER_STABLE_MS)
    {
        flicker_mid_only = 0U;
        flicker_hold_err = 0;
    }

    return flicker_mid_only;
}

/* 条纹屏蔽期间的误差：只用 S2/S3，双空时沿用上一帧方向，不当成居中 */
static int16_t Track_GetErrorFlicker(uint8_t s)
{
    uint8_t ml = (uint8_t)((s & 0x02U) != 0U);
    uint8_t mr = (uint8_t)((s & 0x04U) != 0U);

    if(ml && !mr)       flicker_hold_err = -1000;
    else if(mr && !ml)  flicker_hold_err =  1000;
    else if(ml && mr)   flicker_hold_err = 0;

    return flicker_hold_err;
}
#endif

/*---------------- 左大环特征段状态 ----------------*/
#if RING_ENABLE
static uint8_t  ring_active     = 0;   /* 1 = 正在左大环段 */
static uint16_t ring_enter_cnt  = 0;   /* 连续"线偏左"帧数 */
static uint16_t ring_exit_cnt   = 0;   /* 连续"回中/偏右"帧数 */
static uint16_t ring_run_ms     = 0;   /* 本段已运行毫秒（仅兜底） */
static int16_t  ring_hold_error = 0;   /* 中间两路都丢线时沿用上一帧方向 */
#endif

#if RING_ENABLE
/* 左大环段专用误差：只认中间两路 S2/S3，外侧两路完全不参与。
   单路压线 = ±1000；双压 = 居中 0；双空 = 沿用上一次方向，
   避免环内短暂丢线时误差突然变 0、车直接切线冲出环。 */
static int16_t Track_GetErrorMid(uint8_t s)
{
    uint8_t ml = (uint8_t)((s & 0x02U) != 0U);
    uint8_t mr = (uint8_t)((s & 0x04U) != 0U);

    if(ml && !mr) ring_hold_error = -1000;
    else if(mr && !ml) ring_hold_error = 1000;
    else if(ml && mr) ring_hold_error = 0;

    return ring_hold_error;
}
#endif

/*---------------- 全黑计数状态机运行变量 ----------------*/
#if BLACK_COUNT_ENABLE
static uint8_t  bc_full_cnt   = 0;   /* 当前连续全黑帧数 */
static uint8_t  bc_free_cnt   = 0;   /* 当前连续非全黑帧数 */
static uint8_t  bc_in_full    = 0;   /* 1 = 已确认处于全黑事件中 */
static uint8_t  bc_count      = 0;   /* 已确认的全黑事件次数 */
static uint8_t  bc_dash_line  = 0;   /* 前冲期间连续可见线的帧数 */
#if !OV_ALIGN_AFTER_BLACK && !OV_STOP_AFTER_BLACK
static uint16_t cool_dash_ms  = 0;   /* 仅旧"第三次冲刺"分支备查用 */
#endif
#endif

/* 第三次全黑后锁存停车（旧行为，已停用） */
#if OV_STOP_AFTER_BLACK
static uint8_t  g_black_stop = 0;
#endif

/* 第三次全黑后：20% 左转段运行变量 */
#if OV_ALIGN_AFTER_BLACK && BLACK_COUNT_ENABLE
static uint16_t align_run_ms   = 0;   /* 左转段已运行毫秒 */
#endif

/* 本区允许哪些特征：分区与相关特征全关时本函数不参与编译。 */
#if ZONE_ENABLE || ZEBRA_ENABLE || ROUND_ENABLE
static uint8_t Zone_AllowFeature(uint8_t f)
{
#if ZONE_ENABLE
    if(z_done) return 0U;
    return (uint8_t)((g_zone[z_zone].feat & f) != 0U);
#else
    (void)f;
    return 1U;
#endif
}
#endif  /* ZONE_ENABLE || ZEBRA_ENABLE || ROUND_ENABLE */

/* 进入新区：记录时间基准与航向基准 */
static void Zone_Enter(uint8_t idx)
{
    z_zone     = idx;
    z_start_ms = z_now_ms;
    z_yaw0     = MPU6050_GetYaw();
    z_angle    = 0.0f;
    z_line_cnt = 0;
    z_loop_dir = g_zone[idx].dir;
    if(g_zone[idx].mode == ZM_STOP) z_done = 1U;  /* 终点区：进去就停车 */
}

/* 离开本区：记录实测数据，推进到下一区 */
#if ZONE_ENABLE
static void Zone_Exit(void)
{
    uint8_t idx = z_zone;

    if(idx < ZONE_NUM)
    {
        z_cost_ms[idx] = z_now_ms - z_start_ms;
        z_cost_deg[idx] = (int16_t)z_angle;
    }

    if(idx >= (uint8_t)(ZONE_NUM - 1))
    {
        z_done = 1U;              /* 已是最后一区，之后只停车 */
        return;
    }

    Zone_Enter((uint8_t)(idx + 1));

    /* 换区瞬间把 PID 历史清掉，避免上一区的积分/微分残留影响新区 */
    Control_ResetHistory();
}
#endif  /* ZONE_ENABLE (Zone_Exit) */

/* 分区层每帧推进：累计时间与转角，并判断是否该换区
   ZONE_ENABLE=0 时本函数只累加时间戳，永不换区，主循环行为等同改造前 */
#if ZONE_ENABLE
static void Zone_Tick(void)
{
    const ZoneCfg *cfg;
    uint32_t  used;
    uint8_t   time_hit;
    uint8_t   ang_hit;
    uint8_t   line_hit;

    z_now_ms += LOOP_MS;

    /* 还在上电宽限期内：只走时间戳（宽限期靠它结束），
       不推进分区状态机，否则静止的 1.5 秒会被算进第一区时长 */
    if(!g_launched) return;

    if(g_mpu_ok)
        z_angle = (MPU6050_GetYaw() - z_yaw0) * LEFT_YAW_SIGN;

    if(z_done) return;

    cfg  = &g_zone[z_zone];
    used = z_now_ms - z_start_ms;

    time_hit = (uint8_t)(cfg->t_ms > 0U && used >= (uint32_t)cfg->t_ms);
    ang_hit  = (uint8_t)(cfg->ang > 0.0f &&
                         (z_angle >= cfg->ang || z_angle <= -(cfg->ang)));
    line_hit = (uint8_t)(z_line_cnt >= STRAIGHT_LINE_FRAME);

    switch(cfg->exit)
    {
        case ZE_TIME:
            if(time_hit) Zone_Exit();
            break;

        case ZE_ANGLE:
            if(ang_hit) Zone_Exit();
            break;

        case ZE_TIME_OR_LINE:
            if(time_hit || line_hit) Zone_Exit();
            break;

        case ZE_ANGLE_OR_TIME:
        default:
            if(ang_hit || time_hit) Zone_Exit();
            break;
    }
}
#else
static void Zone_Tick(void)
{
    z_now_ms += LOOP_MS;
}
#endif

/* 开环直行段：两路等速 + 陀螺仪航向纠偏，跑偏了自动往回带 */
#if ZONE_ENABLE
static void Zone_Run_Straight(void)
{
    int16_t base = (int16_t)g_zone[z_zone].speed;
    int16_t fix  = 0;
    float   err;

    if(g_mpu_ok)
    {
        err = z_angle;
        fix = (int16_t)(err * STRAIGHT_KP);
        if(fix >  (int16_t)STRAIGHT_MAX_FIX) fix =  (int16_t)STRAIGHT_MAX_FIX;
        if(fix < -(int16_t)STRAIGHT_MAX_FIX) fix = -(int16_t)STRAIGHT_MAX_FIX;
    }

    Motor_Set((int16_t)(base + fix), (int16_t)(base - fix));

    /* 兜底：开环段若提前重新压到居中黑线，说明已经冲出去了 */
    if((z_zone != ZONE_B) && Track_IsCenteredLine(Track_GetSensorState()))
    {
        if(z_line_cnt < 250U) z_line_cnt++;
    }
    else z_line_cnt = 0;
}

/* 绕行段：正常时跟线走，遇到岔口（全黑）或丢线时【禁止直行】，
   按绕行方向继续差速转，保证一定进环、不被近道带走 */
static void Zone_Run_Loop(void)
{
    const ZoneCfg *cfg = &g_zone[z_zone];
    uint8_t sensor = Track_GetSensorState();
    int16_t error  = Track_GetError();

    /* 方向自学习：本区第一次出现明显单侧偏差时确定绕环方向 */
    if(z_loop_dir == 0)
    {
        if(error <= (int16_t)(-ARC_ERROR_TH))      z_loop_dir = DIR_LEFT;
        else if(error >= (int16_t)ARC_ERROR_TH)    z_loop_dir = DIR_RIGHT;
    }

    /* 四路全黑 = 环的入口岔口/横线；四路全白 = 环内急弯丢线
       两种情况都不许直行，直接按方向差速绕 */
    if(sensor == 0x0FU || sensor == 0x00U)
    {
        if(z_loop_dir < 0) Motor_Set((int16_t)cfg->slow, (int16_t)cfg->fast);
        else               Motor_Set((int16_t)cfg->fast, (int16_t)cfg->slow);
        Control_ResetHistory();
        return;
    }

    /* 方向已定但线在另一侧 = 已经绕过头，回正交给基础循迹处理 */
    PID_BaseSpeed = (int16_t)((cfg->speed > 0U) ? cfg->speed : PID_BaseSpeed);
    Control_Update(error, 0U);
}
#endif  /* ZONE_ENABLE */

/* 停车后循环回显每区实测耗时(ms)与转角(deg)，用于回填配置表 */
static void Zone_Dump(void)
{
#if DEBUG_SHOW_ZONE
    static uint8_t  i = 0;
    static uint8_t  init = 0;

    if(!init)
    {
        init = 1U;
        OLED_Init();
        OLED_Clear();
    }

    OLED_ShowString(1, 1, (char *)"ZONE TIME/ANGLE  ");
    OLED_ShowString(2, 1, (char *)g_zone_name[i]);
    OLED_ShowString(2, 2, (char *)":");
    OLED_ShowNum(2, 3, z_cost_ms[i] / LOOP_MS * LOOP_MS, 5);
    OLED_ShowString(2, 9, (char *)"ms ");
    OLED_ShowSignedNum(3, 1, (int32_t)z_cost_deg[i], 4);
    OLED_ShowString(3, 6, (char *)"deg        ");

    Delay_ms(1500);

    i++;
    if(i >= ZONE_NUM) i = 0;
#else
    Delay_ms(2000);
#endif
}

/* 基础循迹阶段的实时显示：传感器、误差、航向、接管状态
   100ms 刷一次，不是每帧刷，尽量减小对循环节拍的影响 */
static void Debug_Live(uint8_t sensor, int16_t error, uint8_t ov)
{
#if DEBUG_LIVE
    static uint32_t last_ms = 0;

    if((z_now_ms - last_ms) < 100U) return;
    last_ms = z_now_ms;

    /* 第1行：传感器 4 位二进制 + 当前接管类型 */
    OLED_ShowString(1, 1, (char *)"S:");
    OLED_ShowBinNum(1, 3, sensor, 4);
    OLED_ShowString(1, 9, (char *)"OV:");
    OLED_ShowNum(1, 12, ov, 1);

    /* 第2行：循迹误差（看拐角时到底跳多大） */
    OLED_ShowString(2, 1, (char *)"E:");
    OLED_ShowSignedNum(2, 3, error, 6);

    /* 第3行：陀螺仪航向角，用来验证 LEFT_YAW_SIGN 方向 */
    OLED_ShowString(3, 1, (char *)"Y:");
    OLED_ShowSignedNum(3, 3, (int32_t)MPU6050_GetYaw(), 5);

    /* 第4行：t:=上电秒数，N:=累计第几次全黑，1S/2S=本次冲刺时长档位
       计数不再清零，所以会一直往上走；到 2S 档位表示已用两倍时长 */
    OLED_ShowString(4, 1, (char *)"t:");
    OLED_ShowNum(4, 3, z_now_ms / 1000U, 4);
    OLED_ShowString(4, 7, (char *)"s");
#if BLACK_COUNT_ENABLE
    OLED_ShowString(4, 9, (char *)"N:");
    OLED_ShowNum(4, 11, bc_count, 2);
#if OV_ALIGN_AFTER_BLACK
    /* L20=20%速度左转0.5s，MId=只用中间两路直行，RnG=左大环，run=普通循迹 */
    if(ov == OV_ALIGN)          OLED_ShowString(4, 13, (char *)"L20 ");
    else if(ov == OV_MID_ONLY)  OLED_ShowString(4, 13, (char *)"MId ");
#if RING_ENABLE
    else if(ring_active)        OLED_ShowString(4, 13, (char *)"RnG ");
#endif
    else                        OLED_ShowString(4, 13, (char *)"run ");
#elif OV_STOP_AFTER_BLACK && RING_ENABLE
    if(g_black_stop)     OLED_ShowString(4, 13, (char *)"STP ");
    else if(ring_active) OLED_ShowString(4, 13, (char *)"RNG ");
    else                 OLED_ShowString(4, 13, (char *)"RUN ");
#else
    OLED_ShowString(4, 13, (char *)"    ");
#endif
#else
    OLED_ShowString(4, 8, (char *)"         ");
#endif
#else
    (void)sensor;
    (void)error;
    (void)ov;
#endif
}

int main(void)
{
    /*====== 每帧采样 ======*/
    uint8_t  sensor;
    int16_t  error;
    int16_t  abs_error;

    /*====== 接管仲裁 ======*/
    uint8_t  takeover;
    uint16_t take_time_ms;
    uint16_t corner_abs_ms;        /* 直角弯从接管制现在的总时长 */
    uint16_t cool_corner_ms;
    uint16_t cool_round_ms;
    uint16_t cool_zebra_ms;

    /*====== 直角弯（原地旋转） ======*/
    uint8_t  corner_cnt;
    int8_t   corner_dir;
    uint8_t  corner_try;           /* 本弯已反向重试次数（0/1） */
    uint8_t  corner_found_cnt;     /* 连续看到居中正常线的帧数 */
    float    corner_start_yaw;
    float    corner_progress;

    /*====== 事件式环岛 ======*/
    uint8_t  arc_cnt;
    int8_t   arc_dir;
    uint8_t  round_exit_cnt;

    /*====== 斑马线 ======*/
    uint8_t  zebra_full_cnt;       /* 四路全黑连续帧数 */
    uint8_t  zebra_stripe_cnt;     /* 时间窗内条纹切换次数 */
    uint8_t  zebra_prev_full;
    uint16_t zebra_window_ms;

    /*====== 基础转弯 ======*/
    uint8_t  hard_cnt;
    int8_t   hard_dir;

    /*====== 丢线找回 ======*/
    uint8_t  lost_flag;            /* 1 表示本轮丢线已定好方向 */
    int8_t   search_dir;           /* 找回方向（记忆） */
    uint8_t  last_sensor;          /* 最后一次压线的传感器组合 */
    uint8_t  memo_sensor;          /* 上一次丢线时的组合 */
    uint8_t  memo_valid;
    uint8_t  memo_same_cnt;        /* 同一位置反复丢线次数 */

    /*====== 分区层 ======*/
#if ZONE_ENABLE
    const ZoneCfg *cfg;
#endif

    /*---------------- 上电初始化 ----------------*/
    SystemCoreClockUpdate();
    Delay_Init();
    Motor_Init();
    Motor_Stop();
    Track_Init();
#if DEBUG_SHOW_ZONE || DEBUG_LIVE
    OLED_Init();
    OLED_Clear();
#endif
    Control_Init();

    g_mpu_ok = MPU6050_Init();
    if(g_mpu_ok)
    {
        Delay_ms(30);
        MPU6050_Calibrate();                    /* 校准期间车体必须静止 */
    }

    Delay_ms(500);

    /*---------------- 状态变量复位 ----------------*/
    takeover      = OV_NONE;
    take_time_ms  = 0;
    corner_abs_ms = 0;
    cool_corner_ms = 0;
    cool_round_ms  = 0;
    cool_zebra_ms  = 0;

    corner_cnt         = 0;
    corner_dir         = 0;
    corner_try         = 0;
    corner_found_cnt   = 0;
    corner_start_yaw   = 0.0f;
    corner_progress    = 0.0f;

    arc_cnt        = 0;
    arc_dir        = 0;
    round_exit_cnt = 0;

    zebra_full_cnt    = 0;
    zebra_stripe_cnt  = 0;
    zebra_prev_full   = 0;
    zebra_window_ms   = 0;

    hard_cnt = 0;
    hard_dir = 0;

    lost_flag   = 0;
    search_dir  = DIR_RIGHT;
    last_sensor = 0;
    memo_sensor = 0;
    memo_valid  = 0;
    memo_same_cnt = 0;

    z_now_ms  = 0;
    z_done    = 0;
    g_launched = 0;
    Zone_Enter(ZONE_A);

#if RING_ENABLE
    ring_active    = 0;
    ring_enter_cnt = 0;
    ring_exit_cnt  = 0;
    ring_run_ms    = 0;
    ring_hold_error = 0;
#endif
#if OV_STOP_AFTER_BLACK
    g_black_stop = 0;
#endif
#if OV_ALIGN_AFTER_BLACK && BLACK_COUNT_ENABLE
    align_run_ms   = 0;
#endif
#if FLICKER_ENABLE
    flicker_win_ms    = 0;
    flicker_changes   = 0;
    flicker_prev_out  = 0;
    flicker_mid_only  = 0;
    flicker_hold_ms   = 0;
    flicker_stable_ms = 0;
    flicker_hold_err  = 0;
#endif

    /* 旧分区层已由道路特征取代；下面这些变量保留但不再参与分段，
       显式引用一次，避免 ARMCC 报"set but never used"。 */
#if !ZONE_ENABLE
    (void)z_zone;
    (void)z_start_ms;
    (void)z_yaw0;
    (void)z_angle;
    (void)z_loop_dir;
    (void)z_line_cnt;
#endif

    /* 特征开关关掉后，对应的计数变量就只剩赋值没有读取，
       ARMCC 会报 #550-D "set but never used" 警告。这里显式引用一次，
       让警告清零，免得你以为代码有问题。 */
#if !ZEBRA_ENABLE
    (void)zebra_full_cnt;
    (void)zebra_stripe_cnt;
    (void)zebra_prev_full;
#endif
#if !ROUND_ENABLE
    (void)arc_cnt;
    (void)arc_dir;
    (void)round_exit_cnt;
#endif

    /*================ 主控循环 ================*/
    while(1)
    {
        if(g_mpu_ok)
            MPU6050_Update(LOOP_DT);

        /* 实时调试显示（DEBUG_LIVE=0 时整段不参与编译，零开销） */
#if DEBUG_LIVE
        Debug_Live(Track_GetSensorState(), Track_GetError(), takeover);
#endif

        /*=========================================================
          P0-a 分区层每帧推进（必须先推进计时，宽限期才会结束）
        =========================================================*/
        Zone_Tick();

        /*=========================================================
          P0-b 上电宽限期：这段时间电机保持停转
             1) 给陀螺仪稳定的静止窗口，零偏才准；
             2) 让你有时间把车摆到起点、手离开车身；
             3) 避免上电瞬间传感器状态未定就开始打方向。
             注意：本段必须在 Zone_Tick() 之后，否则 z_now_ms
             永远不增加，车会永久停在宽限期不动。
        =========================================================*/
        if(z_now_ms < START_GRACE_MS)
        {
            Motor_Stop();
            Delay_ms(LOOP_MS);
            continue;
        }

        /* 宽限期刚结束：把分区的时间/航向基准挪到"真正出发"这一刻，
           否则第一区会把这段静止时间也算进行程，后面所有时长都偏大 */
        if(!g_launched)
        {
            g_launched = 1U;
            z_start_ms = z_now_ms;
            z_yaw0     = MPU6050_GetYaw();
            z_angle    = 0.0f;
            Control_ResetHistory();
        }

        /* 第三次全黑已锁存停车：之后一直停住，直到重新上电 */
#if OV_STOP_AFTER_BLACK
        if(g_black_stop)
        {
            Motor_Stop();
            Delay_ms(LOOP_MS);
            continue;
        }
#endif

        /* 到终点：直接停车并回显标定数据 */
        if(z_done)
        {
            Motor_Stop();
            Zone_Dump();
            continue;
        }

#if ZONE_ENABLE
        cfg = &g_zone[z_zone];

        /* 开环直行段：整段交给陀螺仪纠偏，不做循迹 */
        if(cfg->mode == ZM_STRAIGHT)
        {
            Zone_Run_Straight();
            Delay_ms(LOOP_MS);
            continue;
        }

        /* 强制绕行段：进环不出环，转角达标才交还控制权
           若只超时未转够，交回基础循迹继续跑，不卡死在本区 */
        if(cfg->mode == ZM_LOOP &&
           !(cfg->t_ms > 0U && (z_now_ms - z_start_ms) >= (uint32_t)cfg->t_ms))
        {
            Zone_Run_Loop();
            Delay_ms(LOOP_MS);
            continue;
        }
#endif

        sensor = Track_GetSensorState();
        error  = Track_GetError();
#if FLICKER_ENABLE
        /* 外侧 S1/S4 在短时间窗口内反复黑白交替 => 判为条纹，
           屏蔽外侧两路，只用中间两路 S2/S3 的误差循迹。 */
        if(Flicker_Update(sensor))
            error = Track_GetErrorFlicker(sensor);
#endif

        /* 本区基础速度覆盖全局默认值（未配置则沿用 pid_param.c 的值） */
#if ZONE_ENABLE
        if(cfg->speed > 0U)
            PID_BaseSpeed = (int16_t)cfg->speed;
#endif

        /* 记忆最后一次压线的组合：丢线找回方向就靠它 */
        if(sensor != 0)
            last_sensor = sensor;

        /* 冷却计时递减 */
        if(cool_corner_ms >= LOOP_MS) cool_corner_ms -= LOOP_MS; else cool_corner_ms = 0;
        if(cool_round_ms  >= LOOP_MS) cool_round_ms  -= LOOP_MS; else cool_round_ms  = 0;
        if(cool_zebra_ms  >= LOOP_MS) cool_zebra_ms  -= LOOP_MS; else cool_zebra_ms  = 0;
#if BLACK_COUNT_ENABLE
        /*=========================================================
          全黑事件计数（边沿检测 + 进入即触发）
            进入全黑需连续 BLACK_FULL_CONFIRM 帧确认；
            确认进入的那一帧就把事件数 +1，并按"是否第 N 次"决定
            是否立刻冲刺 —— 对应"第三次遇到全黑时向前冲刺"。
            离开全黑需连续 BLACK_RELEASE_FRAMES 帧，仅用于关闭本次
            事件、允许下一次被计数，避免一次压线连续多帧被算成多次。

            只在"无接管"或"丢线前冲"时计数：斑马线冲刺过程中压过条纹
            会反复进出全黑，若继续计数会立刻把次数攒满导致误触发；
            而丢线前冲时撞到全黑必须能升级为冲刺（按规则遇全黑就冲）。
        =========================================================*/
        /* 左大环段也要继续统计全黑次数，否则环内横线会打乱"第2/第3次"的顺序 */
        if(takeover == OV_NONE || takeover == OV_LOST_DASH || takeover == OV_RING)
        {
            if(sensor == 0x0FU)
            {
                bc_free_cnt = 0;
                if(bc_full_cnt < 250U) bc_full_cnt++;

                if(!bc_in_full && bc_full_cnt >= BLACK_FULL_CONFIRM)
                {
                    /* 确认进入一次全黑事件 */
                    bc_in_full = 1U;
                    if(bc_count < 250U) bc_count++;

                    /* 前 N-1 次：不做额外动作，正常循迹；
                       第 N 次（第三次）：进入 OV_ALIGN，20% 速度左转 0.5s。 */
#if OV_ALIGN_AFTER_BLACK
                    /* 第三次全黑 = 动作触发点：20% 左转 0.5s 后切中间两路直行 */
                    if(bc_count >= BLACK_TRIGGER_N)
                    {
#if RING_ENABLE
                        ring_active = 0;
#endif
                        takeover       = OV_ALIGN;
                        align_run_ms   = 0;
                        Track_ResetErrorHold();
                        Control_ResetHistory();
                        /* 不 continue：本帧就落到下面的 OV_ALIGN 分支开始 20% 左转 */
                    }
#elif OV_STOP_AFTER_BLACK
                    /* 旧行为：锁存停车 */
                    if(bc_count >= BLACK_TRIGGER_N)
                    {
                        g_black_stop = 1U;
#if RING_ENABLE
                        ring_active = 0;
#endif
                        takeover = OV_NONE;
                        Motor_Stop();
                        Track_ResetErrorHold();
                        Control_ResetHistory();
                        Delay_ms(LOOP_MS);
                        continue;
                    }
#else
                    if(bc_count >= BLACK_TRIGGER_N && cool_dash_ms == 0U)
                    {
                        takeover     = OV_DASH;
                        take_time_ms = 0;
                        hard_cnt     = 0;
                        lost_flag    = 0;
                        corner_cnt   = 0;
                        arc_cnt      = 0;
                        Control_ResetHistory();
                    }
#endif
                }
            }
            else
            {
                bc_full_cnt = 0;
                if(bc_free_cnt < 250U) bc_free_cnt++;
                if(bc_in_full && bc_free_cnt >= BLACK_RELEASE_FRAMES)
                    bc_in_full = 0U;
            }
        }
#endif

        /* 条纹时间窗老化 */
        if(zebra_window_ms >= LOOP_MS) zebra_window_ms -= LOOP_MS;
        else { zebra_window_ms = 0; zebra_stripe_cnt = 0; }

        /*=========================================================
          P1 特殊情况正在接管：先执行完，保证动作不被打断
        =========================================================*/
        if(takeover != OV_NONE)
        {
            take_time_ms  += LOOP_MS;
            corner_abs_ms += LOOP_MS;

            /*---------- 直角弯：先停车，再原地转 90°，转完立即回基础巡线 ----------*/
            if(takeover == OV_CORNER)
            {
                /* 阶段 0：先停车。进弯瞬间两轮全部停住一小段时间，
                   车真正静止后才开始原地转——这就是要的"停车原地转"。 */
                if(corner_abs_ms < CORNER_STOP_MS)
                {
                    Motor_Stop();
                    Delay_ms(LOOP_MS);
                    continue;
                }

                /* 阶段 1：两轮反向等速 = 原地转，不前进。
                   Motor_Set(left, right)：左转=左轮反转/右轮正转，右转反之。 */
                if(corner_dir < 0)
                    Motor_Set((int16_t)(-CORNER_SPIN_PWM), (int16_t)CORNER_SPIN_PWM);
                else
                    Motor_Set((int16_t)CORNER_SPIN_PWM, (int16_t)(-CORNER_SPIN_PWM));

                /* 转角进度用绝对值，跟 LEFT_YAW_SIGN 填对填反无关。
                   基准角在触发时记录；停车阶段车静止 yaw 不变，不影响。 */
                if(g_mpu_ok)
                {
                    corner_progress = MPU6050_GetYaw() - corner_start_yaw;
                    if(corner_progress < 0.0f) corner_progress = -corner_progress;
                }

                /* 到位判据：有 MPU 转到 90±容差；无 MPU 按经验时间近似 90°。
                   时间都扣除前面的停车阶段，按"净旋转时间"计算。 */
                if(corner_abs_ms >= (CORNER_STOP_MS + CORNER_MIN_TIME_MS) &&
                   ((g_mpu_ok && corner_progress >= (CORNER_TARGET_ANGLE - CORNER_ANGLE_TOL)) ||
                    (!g_mpu_ok && corner_abs_ms >= (CORNER_STOP_MS + CORNER_SPIN_FALLBACK_MS))))
                {
                    search_dir = corner_dir;   /* 记住方向，供后续丢线使用 */
                    takeover   = OV_NONE;
                    corner_cnt = 0;
                    corner_dir = 0;
                    corner_progress = 0.0f;
                    Motor_Stop();
                    Track_ResetErrorHold();
                    Control_ResetHistory();
                    lost_flag  = 0;
                    hard_cnt   = 0;
                    cool_corner_ms = CORNER_COOL_MS;
                    Delay_ms(LOOP_MS);
                    continue;
                }

                /* 硬超时：强制交还，绝不卡死 */
                if(corner_abs_ms >= CORNER_ABS_MS)
                {
                    search_dir = corner_dir;
                    takeover   = OV_NONE;
                    corner_cnt = 0;
                    corner_dir = 0;
                    corner_progress = 0.0f;
                    Motor_Stop();
                    Track_ResetErrorHold();
                    Control_ResetHistory();
                    lost_flag  = 0;
                    cool_corner_ms = CORNER_COOL_MS;
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            /*------------------ 环岛：固定弧线绕行 ------------------*/
            if(takeover == OV_ROUNDABOUT)
            {
                if(arc_dir < 0) Motor_Set(ROUND_SLOW_PWM, ROUND_FAST_PWM);
                else            Motor_Set(ROUND_FAST_PWM, ROUND_SLOW_PWM);

                if(sensor != 0 && error > (int16_t)(-ARC_ERROR_TH) &&
                   error < (int16_t)ARC_ERROR_TH)
                {
                    if(round_exit_cnt < 250U) round_exit_cnt++;
                }
                else round_exit_cnt = 0;

                if(round_exit_cnt >= ROUND_EXIT_STRAIGHT ||
                   take_time_ms >= ROUND_MAX_TIME_MS)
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

            /*------------------ 斑马线：锁直行冲过去 ------------------*/
            if(takeover == OV_ZEBRA)
            {
                Motor_Set(ZEBRA_SPEED_PWM, ZEBRA_SPEED_PWM);

                if(take_time_ms >= ZEBRA_PASS_TIME_MS)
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

            /* 全黑第 N 次原本的冲刺已取消：现在第三次全黑进入 OV_ALIGN
               20% 速度左转 0.5s，见上面全黑计数块的 OV_ALIGN_AFTER_BLACK 分支。 */

            /*--------- 第2~3次全黑之间丢线：前冲 + 保持中间两路循迹 ---------*/
#if BLACK_COUNT_ENABLE
            if(takeover == OV_LOST_DASH)
            {
                int8_t  dir2 = Track_GetError2Mid(sensor);
                int16_t turn = (int16_t)(dir2 * DASH_TURN_PWM);

                /* 边冲边纠偏 = "保持循迹功能"：
                   中间两路看到线就修正方向，全白时 dir2=0 纯直行。
                   若本帧撞到第三次四路全黑，上面的计数块已切换为
                   OV_ALIGN 左转段，本分支不会再执行。 */
                Motor_Set((int16_t)(LOST_DASH_PWM + turn),
                          (int16_t)(LOST_DASH_PWM - turn));

                if(sensor != 0U)
                {
                    if(bc_dash_line < 250U) bc_dash_line++;
                }
                else bc_dash_line = 0;

                /* 连续见线 => 已找回主线，交还正常循迹（四路 PID） */
                if(bc_dash_line >= LOST_DASH_LINE_FRAME)
                {
                    takeover    = OV_NONE;
                    lost_flag   = 0;
                    hard_cnt    = 0;
                    bc_dash_line = 0;
                    Control_ResetHistory();
                    Delay_ms(LOOP_MS);
                    continue;
                }

                /* 冲了很久仍完全看不见线 => 说明不是"线在前方"，
                   退回原有朝记忆方向找线的逻辑，不再盲目前冲 */
                if(take_time_ms >= LOST_DASH_MAX_MS && bc_dash_line == 0U)
                {
                    takeover   = OV_NONE;
                    lost_flag  = 1;       /* 保留丢线标记，交给 P2 继续计时找线 */
                    take_time_ms = 0;     /* 给 P2 一个完整的换向窗口 */
                    bc_dash_line = 0;
                    Control_ResetHistory();
                }
                Delay_ms(LOOP_MS);
                continue;
            }
#endif

#if RING_ENABLE
            /*------------------ 左大环：中间两路循迹 + 加大纠偏 ------------------*/
            if(takeover == OV_RING)
            {
                int16_t e2 = Track_GetErrorMid(sensor);
                /* 只用"干净"的回中/偏右状态出环；0x0F 全黑和 0x07/0x0E
                   三路透黑不算出环，否则环内横线会把车提前交回普通循迹。 */
                uint8_t mid_both  = (uint8_t)(sensor == 0x06U);
                uint8_t mid_right = (uint8_t)(((sensor & 0x04U) != 0U) &&
                                              ((sensor & 0x02U) == 0U) &&
                                              sensor != 0x0FU &&
                                              sensor != 0x07U &&
                                              sensor != 0x0EU);

                ring_run_ms += LOOP_MS;

                /* 只认中间两路，外侧探头不参与；RING_GAIN 让弯道纠偏更大 */
                Control_UpdateWithGain(e2, 0U, RING_GAIN);

                /* 回中或线已偏到右内侧 = 大环走完 */
                if(mid_both || mid_right) ring_exit_cnt++;
                else                      ring_exit_cnt = 0;

                if(ring_exit_cnt >= RING_EXIT_FRAMES ||
                   ring_run_ms >= RING_MAX_MS)
                {
                    takeover       = OV_NONE;
                    ring_active    = 0;
                    ring_enter_cnt = 0;
                    ring_exit_cnt  = 0;
                    ring_run_ms    = 0;
                    Track_ResetErrorHold();
                    Control_ResetHistory();
                }
                Delay_ms(LOOP_MS);
                continue;
            }
#endif

#if OV_ALIGN_AFTER_BLACK && BLACK_COUNT_ENABLE
            /*------------------ 第三次全黑后：20% 速度左转 0.5s ------------------
               不看传感器朝向，固定动作：左轮停、右轮 200（= 20% 占空比），
               绕左轮向左转，持续 TURN20_TIME_MS(500ms) 后切到 OV_MID_ONLY。
               这样不后退，也不会因为全黑看不到线而卡住。 */
            if(takeover == OV_ALIGN)
            {
                align_run_ms += LOOP_MS;

                /* dir<0 = 左转：内轮(左)停，外轮(右) 200，正好 20% 速度 */
                Motor_Pivot(DIR_LEFT, TURN20_SPEED_PWM, 0);

                if(align_run_ms >= TURN20_TIME_MS)
                {
                    takeover     = OV_MID_ONLY;
                    align_run_ms = 0;
                    Track_ResetErrorHold();
                    Control_ResetHistory();
                }
                Delay_ms(LOOP_MS);
                continue;
            }

            /*------------------ 左转完成：只用中间两路循迹直行 ------------------
               外侧 S1/S4 彻底不参与；只用 S2/S3 判 -1/0/+1，
               每档给 MID_ONLY_TURN_PWM 的差速，直行速度用基础速度。 */
            if(takeover == OV_MID_ONLY)
            {
                int8_t  dir2 = Track_GetError2Mid(sensor);
                int16_t turn = (int16_t)(dir2 * MID_ONLY_TURN_PWM);

                Motor_Set((int16_t)(PID_BaseSpeed + turn),
                          (int16_t)(PID_BaseSpeed - turn));

                /* 这一状态不再退出，一直跑下去，直到重新上电 */
                Delay_ms(LOOP_MS);
                continue;
            }
#endif

            takeover = OV_NONE;   /* 未知接管类型，复位回基础层 */
        }

        /*=========================================================
          P2 丢线找回：四路全白 => 原地朝"最后压线那一侧"转着找
                     永不停车；同方向转够仍找不到就换另一侧
        =========================================================*/
        if(sensor == 0)
        {
#if BLACK_COUNT_ENABLE
            /*=====================================================
              第 2 次与第 3 次全黑之间丢线 => 向前冲刺并保持循迹
              判据：已确认过 BLACK_TRIGGER_N-1 次全黑（即已经历第 2 次、
              尚未到第 3 次），此时四路全白。
              后续交由此前设定的规则：
                - 撞到第三次全黑 -> 由计数块进入 OV_ALIGN（20% 左转 0.5s）
                - 重新见线 -> 本分支带纠偏前进，连续见线若干帧后交还循迹
                - 冲够仍无可见线 -> 退回原有"朝记忆方向找线"逻辑
            =====================================================*/
            /* 严格限定在"第 2 次已确认、第 3 次还没来"之间 */
            if(bc_count == (uint8_t)(BLACK_TRIGGER_N - 1U) && lost_flag == 0U)
            {
                takeover      = OV_LOST_DASH;
                take_time_ms  = 0;
                bc_dash_line  = 0;
                lost_flag     = 1;
                hard_cnt      = 0;
                corner_cnt    = 0;
                arc_cnt       = 0;
                Control_ResetHistory();
                Delay_ms(LOOP_MS);
                continue;
            }
#endif

            if(lost_flag == 0U)
            {
                uint8_t sig = last_sensor;

                if(sig != 0U)
                {
                    /* 左侧压线后丢线 = 车已经偏右 => 线在左边，往左转回 */
                    if(sig & 0x03U)      search_dir = DIR_LEFT;
                    else if(sig & 0x0CU) search_dir = DIR_RIGHT;

                    /* 同一位置反复丢线（原地打转找不到）=> 换方向试 */
                    if(memo_valid && sig == memo_sensor)
                    {
                        memo_same_cnt++;
                        if((memo_same_cnt & 1U) != 0U)
                            search_dir = (int8_t)(-search_dir);
                    }
                    else
                    {
                        memo_sensor   = sig;
                        memo_valid    = 1;
                        memo_same_cnt = 0;
                    }
                }

                lost_flag    = 1;
                take_time_ms = 0;
            }
            else
            {
                take_time_ms += LOOP_MS;
                if(take_time_ms >= LOST_HALF_TURN_MS)
                {
                    search_dir   = (int8_t)(-search_dir);
                    take_time_ms = 0;
                }
            }

            /* 丢线直接原地转（单侧，不会后退）：
               原来先弧线前进 LOST_ARC_MS 再升级原地转，
               现在按要求把原地转提到最高优先级，一丢线就转。
               方向仍用"最后压线那一侧"的记忆，每 LOST_HALF_TURN_MS
               没找到就换另一侧。 */
            Motor_Pivot(search_dir, LOST_PIVOT_PWM, LOST_CREEP_PWM);
            Delay_ms(LOOP_MS);
            continue;
        }

        /* 有线：清除丢线状态 */
        lost_flag    = 0;
        take_time_ms = 0;

        /*=========================================================
          P3 特殊事件检测（按道路特征逐步推进，不再按时间分区）
        =========================================================*/

#if RING_ENABLE
        /*---------- 特征 0：向左大圆环 ----------
           线稳定偏左（中间左路 S2 压、中间右路 S3 未压）持续若干帧即进环；
           进环后由 OV_RING 接管，只用中间两路并加大纠偏。 */
        if(!ring_active && sensor != 0U && sensor != 0x0FU &&
           (sensor & 0x02U) != 0U && (sensor & 0x04U) == 0U)
        {
            if(ring_enter_cnt < 250U) ring_enter_cnt++;
        }
        else if(!ring_active)
        {
            ring_enter_cnt = 0;
        }

        if(!ring_active && ring_enter_cnt >= RING_ENTER_FRAMES)
        {
            takeover        = OV_RING;
            ring_active     = 1;
            ring_enter_cnt  = 0;
            ring_exit_cnt   = 0;
            ring_run_ms     = 0;
            ring_hold_error = -1000;   /* 默认线在左侧，短时双空也不丢方向 */
            hard_cnt        = 0;
            corner_cnt      = 0;
            arc_cnt         = 0;
            Track_ResetErrorHold();
            Control_ResetHistory();
            Delay_ms(LOOP_MS);
            continue;
        }
#endif

        /*---------- 特征 A：直角弯（只认三路透黑 0x07 / 0x0E） ----------*/
#if CORNER_ENABLE
        /* 直角弯的特征就是【三路透黑】：
           0x07 = 左外+左内+右内（左侧三路）=> 前方线往左拐
           0x0E = 左内+右内+右外（右侧三路）=> 前方线往右拐
           四路全黑 0x0F 不算拐角，交给上面的全黑计数状态机
           （第 3 次触发冲刺）。 */
        /* 只要最左三路(0x07)或最右三路(0x0E)同时压黑线就触发，
           不受迷宫分区门控限制——用户要求"只要三路同时识别到就转"。 */
        if(sensor == 0x07U || sensor == 0x0EU)
        {
            int8_t cd = (sensor == 0x07U) ? DIR_LEFT : DIR_RIGHT;

            if(cd != 0 && cd == corner_dir) corner_cnt++;
            else
            {
                corner_dir = cd;
                corner_cnt = 1U;
            }

            if(cool_corner_ms == 0U && corner_cnt >= CORNER_CONFIRM)
            {
                takeover         = OV_CORNER;
                take_time_ms     = 0;
                corner_abs_ms    = 0;
                corner_found_cnt = 0;
                corner_progress  = 0.0f;
                corner_start_yaw = MPU6050_GetYaw();
                hard_cnt         = 0;
                corner_cnt       = 0;
                arc_cnt          = 0;
                Control_ResetHistory();
                Delay_ms(LOOP_MS);
                continue;
            }
        }
        else corner_cnt = 0;
#endif

        /*---------- 特征 B：斑马线（条纹交替 + 四路全黑） ----------*/
#if ZEBRA_ENABLE
        if(sensor == 0x0FU)
        {
            if(zebra_full_cnt < 250U) zebra_full_cnt++;

            if(Zone_AllowFeature(F_ZEBRA) &&
               cool_zebra_ms == 0U &&
               zebra_full_cnt >= ZEBRA_FULL_CONFIRM &&
               zebra_stripe_cnt >= ZEBRA_STRIPE_MIN)
            {
                takeover = OV_ZEBRA;
                take_time_ms = 0;
                zebra_full_cnt   = 0;
                zebra_stripe_cnt = 0;
                corner_cnt = 0;
                arc_cnt = 0;
                Control_ResetHistory();
                Delay_ms(LOOP_MS);
                continue;
            }
            zebra_prev_full = 1U;
        }
        else
        {
            /* 上一帧全黑、这一帧又看见线 = 一次条纹切换 */
            if(zebra_prev_full == 1U && sensor != 0U)
            {
                if(zebra_stripe_cnt < 20U) zebra_stripe_cnt++;
                zebra_window_ms = ZEBRA_STRIPE_WINDOW_MS;
            }
            zebra_prev_full = 0U;
            zebra_full_cnt  = 0;
        }
#endif

        /*---------- 特征 C：事件式环岛（长时间单侧弧线） ----------*/
#if ROUND_ENABLE
        if(Zone_AllowFeature(F_ROUND))
        {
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
                Delay_ms(LOOP_MS);
                continue;
            }
        }
        else arc_cnt = 0;
#endif

        /*=========================================================
          P4 基础层：急弯强差速（基础转弯） / PID 循迹（基础循迹）
        =========================================================*/
        abs_error = (error < 0) ? (int16_t)(-error) : error;

        if(abs_error >= HARD_TURN_ERROR)
        {
            int8_t hd = (error < 0) ? DIR_LEFT : DIR_RIGHT;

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
