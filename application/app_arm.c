/**
 * @file    app_arm.c
 * @brief   机械臂动作实现：分段表 + 按时间推进。
 * @owner   电控B
 *
 * 注意：段表里的脉宽值目前全部是 0（未标定），等机械B 标定后填入真实脉宽 500~2500。
 *       未填之前不要按 A/B/C/D：0 会被夹到 500，关节会转到底。
 *       段时长取自《电控B-机械B 机构接口单》：A 900 / B 1200 / C 900 / D 600 ms。
 */

#include "app_arm.h"
#include "app_config.h"
#include "app_robot.h"
#include "servo.h"
#include "main.h"           /* HAL_GetTick */

/** 单个关节段的参数 */
typedef struct
{
    uint16_t pulse[ARM_JOINT_NUM];  /**< 4 个关节的目标脉宽（500~2500），0 = 本段不发 */
    uint16_t time_ms;               /**< 本段时长（ms） */
} ArmSegment_t;

/** 一个动作 = 若干段 */
typedef struct
{
    const ArmSegment_t *segments;   /**< 段数组 */
    uint8_t step_amount;            /**< 一共几段 */
} ArmPlan_t;

/** 关节 -> 舵机 ID 映射（按机械B 给的串联顺序） */
static const uint8_t s_servo_id[ARM_JOINT_NUM] =
{
    SERVO_ID_BASE, SERVO_ID_ARM1, SERVO_ID_ARM2, SERVO_ID_GRIP
};

/* ===================== 调试模式（ARM_DEBUG） ===================== */
/*
 * 旋转四键直选关节，摇杆上下推脉宽，精细键切粗/细。
 * 舵机只发不收，所以这里维护"记账脉宽"：开机假设 1500，之后每次下发都更新。
 */

/** 记账脉宽：主控认为 4 个关节当前的目标值 */
static uint16_t s_pulse[ARM_JOINT_NUM];

/** 最后一次真正下发的脉宽（判断有没有变化用） */
static uint16_t s_last_pulse[ARM_JOINT_NUM];

/** 动作诊断日志：1 = 打动作选中的表、每段发的脉宽（排查"位置时对时不对"） */
#define ARM_SEGMENT_LOG_ENABLE  0

/** 当前姿态：按"最后完成的动作"推出，未实测 */
static ArmPose_t s_pose;

/** 调试模式：当前选中的关节（ARM_JOINT_NUM = 未选） */
static uint8_t s_debug_select_joint;

/** 调试推杆累加器 */
static int16_t s_debug_acc;

/** 第一条指令用长 T，避免上电瞬间猛冲 */
static uint8_t s_debug_first_flag;

/** 推杆日志节流（日志阻塞约 7ms，200ms 一条足够看） */
static uint32_t s_jog_log_tick;

/** 当前槽位索引（0 起）：由"选槽位"键循环 */
static uint8_t s_slot_index;

/** 单控关节：ARM_JOINT_NUM = 默认模式（右杆管高度 + 夹爪） */
static ArmJoint_t s_single_joint = ARM_JOINT_NUM;

/** 手轮累加器：把 -100~100 的杆量换成脉宽步进 */
static int16_t s_stick_accumulator_up_down;
static int16_t s_stick_accumulator_left_right;

/** 按关节的软限位（脉宽）：{ 底座, 下臂, 上臂, 夹爪 }
 *  来源：机械臂参数标定记录 V2.0「结构极限」表。
 *
 *  底座：当前实测 750~2200；转舵盘 90° 避死区后为 800~2180（届时改这两个数）。
 *  夹具：12-01 实测 1300~1850（重装后的新值）。
 *  上臂：下限 1000 —— 标定动作要用到 1150，V1.0 记录里实测可到 1000，按实测取。
 *  TODO(下臂)：上限待整机实测，暂按 2150 占位。 */
static const uint16_t s_joint_pulse_min[ARM_JOINT_NUM] = { 750U,  830U, 1000U, 1300U };
static const uint16_t s_joint_pulse_max[ARM_JOINT_NUM] = { 2200U, 2150U, 2150U, 1850U };

/** 推进速度：主环 10 ms 一次，满推每 tick 加多少脉宽（粗 500/s、细 100/s） */
#define ARM_JOG_STEP_COARSE   3     /* 粗调：满推 300 脉宽/秒（原 5 = 500，太快） */
#define ARM_JOG_STEP_FINE     2     /* 细调：满推 200 脉宽/秒（原 1 = 100，太慢） */

/* 夹爪倍率：夹具行程只有 1300~1850 = 550 脉宽，比 1/2/3 号的 1150~1450 短一半多，
 * 同样速率推起来会明显"慢半拍"，这里按行程比例放大。 */
#define ARM_JOG_GRIP_SCALE    3

/* 摇杆方向：+1 = 推上去脉宽增大；-1 = 推上去脉宽减小。
 * 实测 2、3 号推上去是"放下"，反人类，所以取 -1（2026-12-08 操作手反馈） */
static const int8_t s_jog_direction[ARM_JOINT_NUM] = { 1, -1, -1, 1 };

/** 指令 T 只影响平滑、不影响速度；给大了松手后还会多走一段 */
#define ARM_JOG_T_MS   50U
#define ARM_DEBUG_T_FINE_MS     100U
#define ARM_DEBUG_T_FIRST_MS    3000U

/** 2/3 联动：1 = 调试模式选中「下臂(2)」时，上臂(3) 反向等量跟随
 *  两个关节的绝对角之和恒定 -> 上臂倾角恒定 -> 夹爪保持水平（严格相等，非近似） */
#define ARM_LINK_HEIGHT_ENABLE  1

/* ===================== 动作表 =====================
 * 每个关节的顺序：{ 底座, 下臂, 上臂, 夹具 }；0 = 本段不发这个关节
 *
 * 每张表独立、内容允许重复 —— 这样任何一段都能单独微调，
 * 不用考虑"这段同时被别的动作用着"。
 * 起始姿态只有两种：收纳态（STOW）和其它态，各用自己的一张。

 * 底座：底盘未改，所有底座段一律 1500（不转）。 */

/* 夹取预备（从其它态）：7 段 */
static const ArmSegment_t s_plan_other_to_extend[7] =
{
    { { 0U, 0U, 0U, 1900U }, 550U },   /* 段 1 夹具 */
    { { 0U, 0U, 1050U, 0U }, 550U },   /* 段 2 上臂 */
    { { 0U, 1400U, 0U, 0U }, 700U },   /* 段 3 下臂 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 4 底座 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 5 底座 */
    { { 0U, 1995U, 0U, 0U }, 700U },   /* 段 6 下臂 */
    { { 0U, 0U, 1150U, 0U }, 550U },   /* 段 7 上臂 */
};

/* 夹取预备（从收纳态）：展开 5 段 + 伸臂 2 段 = 7 段 */
static const ArmSegment_t s_plan_stow_to_extend[7] =
{
    { { 0U, 0U, 1700U, 0U }, 550U },   /* 段 1 上臂 */
    { { 0U, 1400U, 0U, 1500U }, 700U },   /* 段 2 下臂 + 夹具 */
    { { 0U, 0U, 1150U, 0U }, 550U },   /* 段 3 上臂 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 4 底座 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 5 底座 */
    { { 0U, 1995U, 0U, 0U }, 700U },   /* 段 6 下臂 */
    { { 0U, 0U, 1150U, 0U }, 550U },   /* 段 7 上臂 */
};

/* 安全位（从其它态）：5 段 */
static const ArmSegment_t s_plan_other_to_safe[5] =
{
    { { 0U, 0U, 0U, 1500U }, 550U },   /* 段 1 夹具 */
    { { 0U, 0U, 1050U, 0U }, 550U },   /* 段 2 上臂 */
    { { 0U, 1400U, 0U, 0U }, 700U },   /* 段 3 下臂 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 4 底座 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 5 底座 */
};

/* 安全位（从收纳态）：展开 5 段 */
static const ArmSegment_t s_plan_stow_to_safe[5] =
{
    { { 0U, 0U, 1700U, 0U }, 550U },   /* 段 1 上臂 */
    { { 0U, 1400U, 0U, 1500U }, 700U },   /* 段 2 下臂 + 夹具 */
    { { 0U, 0U, 1150U, 0U }, 550U },   /* 段 3 上臂 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 4 底座 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 5 底座 */
};

/* 收纳（从其它态）：8 段 */
static const ArmSegment_t s_plan_other_to_stow[8] =
{
    { { 0U, 0U, 0U, 1500U }, 550U },   /* 段 1 夹具 */
    { { 0U, 0U, 1050U, 0U }, 550U },   /* 段 2 上臂 */
    { { 0U, 1400U, 0U, 0U }, 550U },   /* 段 3 下臂 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 4 底座 */
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 5 底座 */
    { { 0U, 0U, 1700U, 0U }, 550U },   /* 段 6 上臂 */
    { { 0U, 845U, 0U, 1500U }, 550U },   /* 段 7 下臂 + 夹具 */
    { { 0U, 0U, 2100U, 0U }, 550U },   /* 段 8 上臂 */
};

/* 槽位态 → 安全位：4 段（安全→槽位的逆序：底座 → 下臂 → 上臂+夹具 → 下臂）
 * 数值待标定，0 = 本段不发 */
static const ArmSegment_t s_plan_slot_to_safe[4] =
{
    { { 1500U, 0U, 0U, 0U }, 550U },   /* 段 1 底座 */
    { { 0U, 1400U, 0U, 0U }, 550U },   /* 段 2 下臂 */
    { { 0U, 0U, 1050U, 1500U }, 550U },   /* 段 3 上臂 + 夹具 */
    { { 0U, 1400U, 0U, 0U }, 550U },   /* 段 4 下臂 */
};
/* 安全位 → 槽位 1：4 段 */
static const ArmSegment_t s_plan_safe_to_slot_1[4] =
{
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 1 下臂 */,
    { { 0U, 0U, 1820U, 1850U }, 550U }   /* 段 2 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 3 下臂 */,
    { { 1610U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */
};

/* 安全位 → 槽位 2：4 段 */
static const ArmSegment_t s_plan_safe_to_slot_2[4] =
{
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 1 下臂 */,
    { { 0U, 0U, 1780U, 1850U }, 550U }   /* 段 2 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 3 下臂 */,
    { { 1350U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */
};

/* 其它态 → 槽位 1：先回安全位 5 段，再走槽位 4 段 */
static const ArmSegment_t s_plan_other_to_slot_1[9] =
{
    { { 0U, 0U, 0U, 1500U }, 550U }   /* 段 1 夹具 */,
    { { 0U, 0U, 1050U, 0U }, 550U }   /* 段 2 上臂 */,
    { { 0U, 1400U, 0U, 0U }, 700U }   /* 段 3 下臂 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 5 底座 */,
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 6 下臂 */,
    { { 0U, 0U, 1820U, 1850U }, 550U }   /* 段 7 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 8 下臂 */,
    { { 1610U, 0U, 0U, 0U }, 550U }   /* 段 9 底座 */
};

/* 其它态 → 槽位 2：先回安全位 5 段，再走槽位 4 段 */
static const ArmSegment_t s_plan_other_to_slot_2[9] =
{
    { { 0U, 0U, 0U, 1500U }, 550U }   /* 段 1 夹具 */,
    { { 0U, 0U, 1050U, 0U }, 550U }   /* 段 2 上臂 */,
    { { 0U, 1400U, 0U, 0U }, 700U }   /* 段 3 下臂 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 5 底座 */,
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 6 下臂 */,
    { { 0U, 0U, 1780U, 1850U }, 550U }   /* 段 7 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 8 下臂 */,
    { { 1350U, 0U, 0U, 0U }, 550U }   /* 段 9 底座 */
};

/* 收纳态 → 槽位 1：展开 5 段 + 槽位 4 段 */
static const ArmSegment_t s_plan_stow_to_slot_1[9] =
{
    { { 0U, 0U, 1700U, 0U }, 550U }   /* 段 1 上臂 */,
    { { 0U, 1400U, 0U, 1500U }, 700U }   /* 段 2 下臂 + 夹具 */,
    { { 0U, 0U, 1150U, 0U }, 550U }   /* 段 3 上臂 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 5 底座 */,
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 1 下臂 */,
    { { 0U, 0U, 1820U, 1850U }, 550U }   /* 段 2 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 3 下臂 */,
    { { 1610U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */
};

/* 收纳态 → 槽位 2：展开 5 段 + 槽位 4 段 */
static const ArmSegment_t s_plan_stow_to_slot_2[9] =
{
    { { 0U, 0U, 1700U, 0U }, 550U }   /* 段 1 上臂 */,
    { { 0U, 1400U, 0U, 1500U }, 700U }   /* 段 2 下臂 + 夹具 */,
    { { 0U, 0U, 1150U, 0U }, 550U }   /* 段 3 上臂 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */,
    { { 1500U, 0U, 0U, 0U }, 550U }   /* 段 5 底座 */,
    { { 0U, 1450U, 0U, 0U }, 550U }   /* 段 1 下臂 */,
    { { 0U, 0U, 1780U, 1850U }, 550U }   /* 段 2 上臂 + 夹具 */,
    { { 0U, 1600U, 0U, 0U }, 550U }   /* 段 3 下臂 */,
    { { 1350U, 0U, 0U, 0U }, 550U }   /* 段 4 底座 */
};

/* 张开夹爪：1 段 */
static const ArmSegment_t s_plan_grip_open[1] =
{
    { { 0U, 0U, 0U, 1400U }, 400U },
};

/** 当前动作 */
static ArmAction_t s_action;

/** 当前动作的分段表 */
static const ArmPlan_t *s_plan;

/** 当前段序号 */
static uint8_t s_step;

/** 当前段开始时刻 */
static uint32_t s_step_tick;

/**
 * @brief 取动作名（日志用）
 * @param action 动作
 * @return 名称字符串
 */
static const char *App_Arm_ActionName(ArmAction_t action)
{
    switch (action)
    {
        case ARM_ACT_FREE:    return "FREE";
        case ARM_ACT_PREPARE: return "PREPARE";
        case ARM_ACT_SAFE:    return "SAFE";
        case ARM_ACT_STOW:    return "STOW";
        case ARM_ACT_SLOT:    return "SLOT";
        case ARM_ACT_GRIP_OPEN: return "GRIP_OPEN";
        default:              return "?";
    }
}

/**
 * @brief 按当前姿态选一张表
 * @param action 动作
 * @param pose   当前姿态
 * @return 要跑的表；0 = 不用动（已在目标姿态）
 * @note  三种起始姿态各用独立的表：其它态 / 收纳态 / 槽位态
 */
static const ArmPlan_t *App_Arm_Resolve_Plan(ArmAction_t action, ArmPose_t pose)
{
    static const ArmPlan_t plan_other_to_extend = { s_plan_other_to_extend, 7U };
    static const ArmPlan_t plan_stow_to_extend  = { s_plan_stow_to_extend,  7U };
    static const ArmPlan_t plan_other_to_safe   = { s_plan_other_to_safe,   5U };
    static const ArmPlan_t plan_stow_to_safe    = { s_plan_stow_to_safe,    5U };
    static const ArmPlan_t plan_slot_to_safe    = { s_plan_slot_to_safe,    4U };
    static const ArmPlan_t plan_other_to_stow   = { s_plan_other_to_stow,   8U };
    static const ArmPlan_t plan_other_to_slot_1 = { s_plan_other_to_slot_1, 9U };
    static const ArmPlan_t plan_other_to_slot_2 = { s_plan_other_to_slot_2, 9U };
    static const ArmPlan_t plan_safe_to_slot_1  = { s_plan_safe_to_slot_1,  4U };
    static const ArmPlan_t plan_safe_to_slot_2  = { s_plan_safe_to_slot_2,  4U };
    static const ArmPlan_t plan_stow_to_slot_1  = { s_plan_stow_to_slot_1,  9U };
    static const ArmPlan_t plan_stow_to_slot_2  = { s_plan_stow_to_slot_2,  9U };
    static const ArmPlan_t plan_grip_open       = { s_plan_grip_open,       1U };

    switch (action)
    {
        case ARM_ACT_PREPARE:
            return (pose == ARM_POSE_STOW) ? &plan_stow_to_extend : &plan_other_to_extend;

        case ARM_ACT_SAFE:

            if (pose == ARM_POSE_STOW)
            {
                return &plan_stow_to_safe;
            }

            if (pose == ARM_POSE_SLOT)
            {
                return &plan_slot_to_safe;
            }

            return &plan_other_to_safe;

        case ARM_ACT_SLOT:

            if (pose == ARM_POSE_SAFE)
            {
                return (s_slot_index >= 1U) ? &plan_safe_to_slot_2 : &plan_safe_to_slot_1;
            }

            if (pose == ARM_POSE_STOW)
            {
                return (s_slot_index >= 1U) ? &plan_stow_to_slot_2 : &plan_stow_to_slot_1;
            }

            if (pose == ARM_POSE_OTHER)
            {
                return (s_slot_index >= 1U) ? &plan_other_to_slot_2 : &plan_other_to_slot_1;
            }

            return 0;           /* 已在槽位：不直接换槽 */

        case ARM_ACT_STOW:
            return (pose == ARM_POSE_STOW) ? 0 : &plan_other_to_stow;

        case ARM_ACT_GRIP_OPEN:
            return &plan_grip_open;

        case ARM_ACT_FREE:
        default:
            return 0;
    }
}

/**
 * @brief 把一段参数发给 4 个舵机
 * @param segment 段参数
 * @return 无
 * @note   4 条指令共约 5 ms 阻塞，只在换段时发一次
 */
static void App_Arm_SendSegment(const ArmSegment_t *segment)
{
    uint8_t joint;

    for (joint = 0U; joint < (uint8_t)ARM_JOINT_NUM; joint++)
    {
        if (segment->pulse[joint] == 0U)
        {
            continue;           /* 0 = 本段不发，别夹到 500 转到底 */
        }

        s_pulse[joint] = segment->pulse[joint];   /* 记账跟着动作走 */
        s_last_pulse[joint] = segment->pulse[joint];

#if (ARM_SEGMENT_LOG_ENABLE != 0)
        LOG("seg: id=%u P=%u T=%u\r\n",
            (unsigned int)s_servo_id[joint], (unsigned int)segment->pulse[joint],
            (unsigned int)segment->time_ms);
#endif

        Servo_Move(s_servo_id[joint], segment->pulse[joint], segment->time_ms);
    }
}

/**
 * @brief 动作结束：更新载荷状态并回到空闲
 * @param  无
 * @return 无
 * @note   只更新姿态；载荷状态已随"夹爪改手动"删除
 */
static void App_Arm_Renew_State(void)
{
    LOG("arm done: %s\r\n", App_Arm_ActionName(s_action));

    /* 姿态按"刚走完的动作"推断；只动夹具的动作不改变姿态 */
    if (s_action == ARM_ACT_GRIP_OPEN)
    {
        /* 夹具动作，臂没挪，姿态保持 */
    }
    else if (s_action == ARM_ACT_STOW)
    {
        s_pose = ARM_POSE_STOW;
    }
    else if (s_action == ARM_ACT_SAFE)
    {
        s_pose = ARM_POSE_SAFE;
    }
    else if (s_action == ARM_ACT_SLOT)
    {
        s_pose = ARM_POSE_SLOT;
    }
    else if (s_action == ARM_ACT_PREPARE)
    {
        s_pose = ARM_POSE_EXTENDED;     /* 夹取预备走完 = 伸臂态（取/放位） */
    }
    else
    {
        s_pose = ARM_POSE_OTHER;
    }

    s_action = ARM_ACT_FREE;
    s_plan = 0;
    s_step = 0U;
}

void App_Arm_Init(void)
{
    uint8_t joint;
    static uint8_t s_boot_settled;

    /* 只在第一次初始化时等舵机自检完成（自测里会重复调用 Init，不必每次等） */
    if (s_boot_settled == 0U)
    {
        s_boot_settled = 1U;
        HAL_Delay(ARM_BOOT_SETTLE_MS);
    }

    s_action = ARM_ACT_FREE;
    s_plan = 0;
    s_step = 0U;
    s_step_tick = 0U;

    s_pose = ARM_POSE_OTHER;  /* 上电回中位 1500，不属于三姿态 */
    s_slot_index = 0U;
    s_single_joint = ARM_JOINT_NUM;
    s_debug_select_joint = (uint8_t)ARM_JOINT_NUM;
    s_debug_acc = 0;
    s_debug_first_flag = 1U;
    s_stick_accumulator_up_down = 0;
    s_stick_accumulator_left_right = 0;

    /* 按 ARM_BOOT_TORQUE_ENABLE 决定：上电锁定到 1500（便于标定）或释力（更安全） */
    for (joint = 0U; joint < (uint8_t)ARM_JOINT_NUM; joint++)
    {
        s_pulse[joint] = 1500U;     /* 假设值：实际位置未知 */
        s_last_pulse[joint] = 1500U;

        Servo_SetBootTorque(s_servo_id[joint], ARM_BOOT_TORQUE_ENABLE);
        HAL_Delay(ARM_BOOT_GAP_MS);     /* 指令之间留间隔，舵机来不及处理会丢 */
    }

}

/**
 * @brief 上电回中位：让四个关节慢慢转到 1500，使主控记账与实际一致
 * @note  必须在自测之后调用 —— 自测里的 App_Arm_Stop() 会发 PDST 打断正在执行的动作。
 *        仅当 ARM_BOOT_TORQUE_ENABLE 非 0 时有效。
 */
void App_Arm_BootHome(void)
{
#if (ARM_BOOT_TORQUE_ENABLE != 0)
    uint8_t joint;

    for (joint = 0U; joint < (uint8_t)ARM_JOINT_NUM; joint++)
    {
        s_pulse[joint] = 1500U;
        s_last_pulse[joint] = 1500U;

        Servo_Move(s_servo_id[joint], 1500U, ARM_BOOT_MOVE_MS);
        HAL_Delay(ARM_BOOT_GAP_MS);
    }
#endif
}

void App_Arm_Update(void)
{
    const ArmSegment_t *segment;

    if (s_action == ARM_ACT_FREE)
    {
        return;
    }

    segment = &s_plan->segments[s_step];

    if ((HAL_GetTick() - s_step_tick) < segment->time_ms)
    {
        return;
    }

    s_step++;

    if (s_step >= s_plan->step_amount)
    {
        App_Arm_Renew_State();
        return;
    }

    s_step_tick = HAL_GetTick();
    App_Arm_SendSegment(&s_plan->segments[s_step]);
}

void App_Arm_Set_Action(ArmAction_t action)
{
    const ArmPlan_t *plan;

    if (s_action != ARM_ACT_FREE)
    {
        LOG("arm busy: ignore %s\r\n", App_Arm_ActionName(action));
        return;
    }

    /* 已经在槽位态就不再重复"到槽位"；换槽位请先按安全位 */
    if ((action == ARM_ACT_SLOT) && (s_pose == ARM_POSE_SLOT))
    {
        LOG("arm: 已在槽位，换槽请先回安全位\r\n");
        return;
    }

    plan = App_Arm_Resolve_Plan(action, s_pose);

    if (plan == 0)
    {
        LOG("arm: %s 无需动作（已在目标姿态）\r\n", App_Arm_ActionName(action));
        return;
    }

    s_action = action;
    s_plan = plan;
    s_step = 0U;
    s_step_tick = HAL_GetTick();

    LOG("arm start: %s pose=%u slot=%u segs=%u\r\n",
        App_Arm_ActionName(action), (unsigned int)s_pose,
        (unsigned int)s_slot_index, (unsigned int)plan->step_amount);

    App_Arm_SendSegment(&s_plan->segments[0]);
}

uint8_t App_Arm_IsBusy(void)
{
    return (s_action != ARM_ACT_FREE) ? 1U : 0U;
}

ArmAction_t App_Arm_GetAction(void)
{
    return s_action;
}

uint8_t App_Arm_IsStowed(void)
{
    return (uint8_t)((s_pose == ARM_POSE_STOW) ? 1U : 0U);
}

ArmPose_t App_Arm_GetPose(void)
{
    return s_pose;
}

void App_Arm_Stop(void)
{
    /* 中止当前动作，但【不释力】：舵机会保持上一个目标位置。
     * 模式切换、链路丢失、自测都走这里 —— 这些场景臂不该掉下来。 */
    if (s_action != ARM_ACT_FREE)
    {
        LOG("arm stop: %s\r\n", App_Arm_ActionName(s_action));
        s_pose = ARM_POSE_OTHER;    /* 走到一半被中止，位置不再确定 */
    }

    s_action = ARM_ACT_FREE;
    s_plan = 0;
    s_step = 0U;

    s_single_joint = ARM_JOINT_NUM;
    s_debug_select_joint = (uint8_t)ARM_JOINT_NUM;
    s_debug_acc = 0;
    s_stick_accumulator_up_down = 0;
    s_stick_accumulator_left_right = 0;
}

void App_Arm_Release(void)
{
    uint8_t joint;

    /* 急停专用：中止动作 + 四个关节 PDST 释力，臂会落下，
     * 人可以用手摆到安全位再继续。 */
    App_Arm_Stop();

    s_pose = ARM_POSE_OTHER;        /* 释力后位置一定不确定 */

    for (joint = 0U; joint < (uint8_t)ARM_JOINT_NUM; joint++)
    {
        Servo_Stop(s_servo_id[joint]);
    }

    LOG("arm release (PDST)\r\n");
}

/**
 * @brief 单关节步进：按关节限位夹取后发一条指令
 * @param joint  关节
 * @param delta  脉宽增量
 * @return 无
 * @note  增量由调用方限幅，本函数不再重复限幅
 */
static void App_Arm_Jog_Joint(ArmJoint_t joint, int16_t delta)
{
    int16_t pulse;

    if (delta == 0)
    {
        return;
    }

    /* 方向 + 夹爪倍率统一在这里处理，调用方不用管 */
    delta = (int16_t)(delta * s_jog_direction[joint]);
    if (joint == ARM_JOINT_GRIP)
    {
        delta = (int16_t)(delta * ARM_JOG_GRIP_SCALE);
    }

    pulse = (int16_t)s_pulse[joint] + delta;

    if (pulse > (int16_t)s_joint_pulse_max[joint])
    {
        pulse = (int16_t)s_joint_pulse_max[joint];
    }
    else if (pulse < (int16_t)s_joint_pulse_min[joint])
    {
        pulse = (int16_t)s_joint_pulse_min[joint];
    }

    if (pulse == (int16_t)s_pulse[joint])
    {
        return;             /* 已经顶到限位 */
    }

    s_pulse[joint] = (uint16_t)pulse;
    s_last_pulse[joint] = (uint16_t)pulse;

    /* 微调不改变姿态：允许在收纳态/伸臂态/槽位态下直接修位置，
     * 修完仍按原姿态选表（否则一推杆姿态就丢，后续动作会走错路） */

    Servo_Move(s_servo_id[joint], (uint16_t)pulse, ARM_JOG_T_MS);
}

/** 状态快照节流（3 秒一条） */
static uint32_t s_status_log_tick;

void App_Arm_LogStatus(void)
{
    if ((HAL_GetTick() - s_status_log_tick) < 3000U)
    {
        return;
    }

    s_status_log_tick = HAL_GetTick();

    LOG("arm st: act=%u pose=%u slot=%u P=[%u,%u,%u,%u]\r\n",
        (unsigned int)s_action, (unsigned int)s_pose, (unsigned int)s_slot_index,
        (unsigned int)s_pulse[0], (unsigned int)s_pulse[1],
        (unsigned int)s_pulse[2], (unsigned int)s_pulse[3]);
}

void App_Arm_SelectNextSlot(void)
{
    s_slot_index = (uint8_t)((s_slot_index + 1U) % ARM_SLOT_AMOUNT);
    LOG("slot -> %u\r\n", (unsigned int)s_slot_index);
}

uint8_t App_Arm_GetSlotIndex(void)
{
    return s_slot_index;
}

void App_Arm_SelectSingleJoint(ArmJoint_t joint)
{
    if (joint >= ARM_JOINT_GRIP)
    {
        return;             /* 只接受 1/2/3 号；夹爪归默认模式的左右摇杆 */
    }

    s_single_joint = joint;
    s_stick_accumulator_up_down = 0;
    s_stick_accumulator_left_right = 0;

    LOG("arm single: joint %u\r\n", (unsigned)((uint8_t)joint + 1U));
}

void App_Arm_ClearSingleJoint(void)
{
    s_single_joint = ARM_JOINT_NUM;
    s_stick_accumulator_up_down = 0;
    s_stick_accumulator_left_right = 0;

    LOG("arm single: off\r\n");
}

ArmJoint_t App_Arm_GetSingleJoint(void)
{
    return s_single_joint;
}

void App_Arm_Debug_Select(ArmJoint_t joint)
{
    s_debug_select_joint = (uint8_t)joint;
    s_debug_acc = 0;
    s_jog_log_tick = HAL_GetTick() - 200U;      /* 选完立刻能打第一条 */

    LOG("arm dbg: joint %u pulse=%u\r\n",
        (unsigned int)(joint + 1U), (unsigned int)s_pulse[joint]);
}

void App_Arm_Debug_Pulse_Update(int8_t stick, uint8_t fine)
{
    int16_t rate;
    int16_t delta;
    int16_t pulse;
    uint16_t time_ms;

    if ((s_debug_select_joint >= (uint8_t)ARM_JOINT_NUM) || (s_action != ARM_ACT_FREE))
    {
        return;             /* 没选关节；或动作表还在跑，会打架 */
    }

    rate = (fine != 0U) ? (int16_t)ARM_JOG_STEP_FINE : (int16_t)ARM_JOG_STEP_COARSE;
    s_debug_acc += (int16_t)((int16_t)stick * rate);

    delta = (int16_t)(s_debug_acc / 100);
    s_debug_acc -= (int16_t)(delta * 100);

    if (delta == 0)
    {
        return;             /* 累加还没到一个脉宽 */
    }

    /* 方向 + 夹爪倍率（与 App_Arm_Jog_Joint 保持一致） */
    delta = (int16_t)(delta * s_jog_direction[s_debug_select_joint]);
    if (s_debug_select_joint == (uint8_t)ARM_JOINT_GRIP)
    {
        delta = (int16_t)(delta * ARM_JOG_GRIP_SCALE);
    }

    pulse = (int16_t)s_pulse[s_debug_select_joint] + delta;

    if (pulse > (int16_t)s_joint_pulse_max[s_debug_select_joint])
    {
        pulse = (int16_t)s_joint_pulse_max[s_debug_select_joint];
    }
    else if (pulse < (int16_t)s_joint_pulse_min[s_debug_select_joint])
    {
        pulse = (int16_t)s_joint_pulse_min[s_debug_select_joint];
    }

    if (pulse == (int16_t)s_last_pulse[s_debug_select_joint])
    {
        s_debug_acc = 0;    /* 顶到限位：清累加，反向时立刻响应 */
        return;
    }

    if (s_debug_first_flag != 0U)
    {
        time_ms = 3000U;    /* 第一条慢走，防上电猛冲 */
        s_debug_first_flag = 0U;
    }
    else
    {
        time_ms = (fine != 0U) ? 100U : 50U;
    }

    s_pulse[s_debug_select_joint] = (uint16_t)pulse;
    s_last_pulse[s_debug_select_joint] = (uint16_t)pulse;
    /* 微调不改变姿态，理由同 App_Arm_Jog_Joint */

    Servo_Move(s_servo_id[s_debug_select_joint], (uint16_t)pulse, time_ms);

    /* 推杆也打日志：每 200ms 一条 */
    if ((HAL_GetTick() - s_jog_log_tick) >= 200U)
    {
        s_jog_log_tick = HAL_GetTick();

        LOG("arm dbg: joint %u pulse=%u\r\n",
            (unsigned int)(s_debug_select_joint + 1U), (unsigned int)pulse);
    }
}

void App_Arm_Stick_Update(int8_t up_down, int8_t left_right, uint8_t fine)
{
    int16_t rate;
    int16_t delta_up_down;
    int16_t delta_left_right;

    if (s_action != ARM_ACT_FREE)
    {
        return;             /* 动作执行中不响应，避免和动作表打架 */
    }

    /* 互斥：一次只让一根轴生效，杆量小的那方忽略。
     * 否则斜着推会"高度和夹爪同时走"，夹爪跟着抖。
     * 两边相等时按高度处理（不能让摇杆出现"推了没反应"的死区）。 */
    {
        int16_t abs_up_down = (up_down < 0) ? (int16_t)(-up_down) : up_down;
        int16_t abs_left_right = (left_right < 0) ? (int16_t)(-left_right) : left_right;

        if (abs_up_down >= abs_left_right)
        {
            left_right = 0;
        }
        else
        {
            up_down = 0;
        }
    }

    rate = (fine != 0U) ? (int16_t)ARM_JOG_STEP_FINE : (int16_t)ARM_JOG_STEP_COARSE;

    s_stick_accumulator_up_down += (int16_t)((int16_t)up_down * rate);
    delta_up_down = (int16_t)(s_stick_accumulator_up_down / 100);
    s_stick_accumulator_up_down -= (int16_t)(delta_up_down * 100);

    s_stick_accumulator_left_right += (int16_t)((int16_t)left_right * rate);
    delta_left_right = (int16_t)(s_stick_accumulator_left_right / 100);
    s_stick_accumulator_left_right -= (int16_t)(delta_left_right * 100);

    if (s_single_joint < ARM_JOINT_NUM)
    {
        /* 单控：上下只动这一个关节，左右忽略 */
        App_Arm_Jog_Joint(s_single_joint, delta_up_down);
        return;
    }

    /* 默认：上下 = 高度（J2 加、J3 等量反向 → 夹爪保持水平）；左右 = 夹爪 */
    if (delta_up_down != 0)
    {
        App_Arm_Jog_Joint(ARM_JOINT_ARM1, delta_up_down);
        App_Arm_Jog_Joint(ARM_JOINT_ARM2, (int16_t)(-delta_up_down));
    }

    App_Arm_Jog_Joint(ARM_JOINT_GRIP, delta_left_right);
}

