/**
 * @file    app_arm.h
 * @brief   机械臂动作：A 伸臂准备 / B 抓取 / C 放置 / D 收回。
 * @owner   电控B
 *
 * 实现方式：每个动作 = 若干"段"，每段一次性发出 4 个关节的目标脉宽与段时长，
 * 按段时长推进到下一段。开环控制，动作完成以时间为准（不读回角度）。
 */

#ifndef APP_ARM_H
#define APP_ARM_H

#include <stdint.h>

/** 关节编号（顺序与舵机 ID 一致：1~4） */
typedef enum
{
    ARM_JOINT_BASE = 0,     /**< 底座旋转 */
    ARM_JOINT_ARM1,         /**< 下臂 */
    ARM_JOINT_ARM2,         /**< 上臂 */
    ARM_JOINT_GRIP,         /**< 夹具 */
    ARM_JOINT_NUM
} ArmJoint_t;

/** 机械臂姿态（按"最后完成的动作"推出来的，不是实测角度） */
typedef enum
{
    ARM_POSE_OTHER = 0,     /**< 不在三个已知姿态里：上电中位 1500 / 停在半路 / 动作中 */
    ARM_POSE_STOW,          /**< 收纳位：可全速行驶 */
    ARM_POSE_SAFE,          /**< 垂直安全位：重心高，限速行驶 */
    ARM_POSE_EXTENDED,      /**< 伸臂态（= 抓取/放置位）：最不稳，最低限速 */
    ARM_POSE_SLOT,          /**< 槽位态：在某个槽位上（回安全位要单独一张表） */
    ARM_POSE_NUM
} ArmPose_t;

/** 机构动作（对应手柄 A/B/C/D 键） */
typedef enum
{
    ARM_ACT_FREE = 0,       /**< 空闲 */

    /** 夹取预备：安全位 → 伸臂态 */
    ARM_ACT_PREPARE,

    /** 安全位：任意态 → 垂直安全位 */
    ARM_ACT_SAFE,

    /** 收纳：任意态 → 收纳位 */
    ARM_ACT_STOW,

    /** 槽位：移到当前槽位的姿态（slot 选槽，放入与取出共用） */
    ARM_ACT_SLOT,

    /** 张开夹爪：把夹具开到全开位（自动流程放块用；脉宽待标定） */
    ARM_ACT_GRIP_OPEN
} ArmAction_t;

/**
 * @brief 初始化机械臂模块
 * @param  无
 * @return 无
 * @note   上电先发开机释力，避免舵机自动冲向初始位置
 */
void App_Arm_Init(void);

/** 上电回中位（自测之后调用；ARM_BOOT_TORQUE_ENABLE=0 时什么都不做） */
void App_Arm_BootHome(void);

/**
 * @brief 10 ms 主环：推进当前动作的分段
 * @param  无
 * @return 无
 * @note   空闲时直接返回；动作完成时自动更新载荷状态
 */
void App_Arm_Update(void);

/**
 * @brief 请求执行一个动作
 * @param action 动作（ARM_ACT_PREPARE / SAFE / STOW / SLOT）
 * @return 无
 * @note   执行中收到新请求会被忽略（打日志）；
 *         A/B 要求空载，C 要求携块，D 不限载荷，不满足则拒绝
 */
void App_Arm_Set_Action(ArmAction_t action);

/**
 * @brief 查询是否正在执行动作
 * @return 1 = 执行中；0 = 空闲
 */
uint8_t App_Arm_IsBusy(void);

/**
 * @brief 查询当前动作
 * @return 当前动作，空闲为 ARM_ACT_FREE
 */
ArmAction_t App_Arm_GetAction(void);

/**
 * @brief 立即停止机械臂：取消当前动作，4 个关节停在当前位置
 * @param  无
 * @return 无
 * @note   急停、失联、切模式时调用；已发出的段不再继续，剩余段不再下发
 */
void App_Arm_Stop(void);

/**
 * @brief 急停专用：中止动作 + 四个关节释力（PDST）
 * @param  无
 * @return 无
 * @note   只有急停会调这个；模式切换/链路丢失用 App_Arm_Stop()，臂保持不动
 */
void App_Arm_Release(void);

/**
 * @brief 查询机械臂是否在收纳位
 * @return 1 = 收纳（可全速行驶）；0 = 伸出或位置不确定（限速）
 * @note   按"最后完成的动作"约定推出来的，不是实测角度；
 *         只用于互锁限速，不能当安全判据
 */
uint8_t App_Arm_IsStowed(void);

/**
 * @brief 查询当前姿态
 * @param  无
 * @return ArmPose_t
 * @note   供互锁限速用；ARM_POSE_OTHER 按最保守处理
 */
ArmPose_t App_Arm_GetPose(void);

/**
 * @brief 进入单控：右杆只驱动指定关节
 * @param joint 只接受 1/2/3 号；传 ARM_JOINT_GRIP 无效
 * @return 无
 */
/**
 * @brief 选下一个槽位（只切换索引，不动作）
 * @param  无
 * @return 无
 */
/**
 * @brief 舵机输出开关
 * @param enable 0 = 只走状态机不发指令（自测用）；1 = 正常输出
 * @return 无
 */
/**
 * @brief 每秒打一条机械臂状态快照（动作/姿态/槽位/四关节脉宽）
 * @param  无
 * @return 无
 * @note   卡住不动时看这条，能直接判断是"忙死"还是"选错表"
 */
void App_Arm_LogStatus(void);

void App_Arm_SelectNextSlot(void);

/**
 * @brief 取当前槽位索引
 * @param  无
 * @return 0 ~ ARM_SLOT_AMOUNT-1
 */
uint8_t App_Arm_GetSlotIndex(void);

void App_Arm_SelectSingleJoint(ArmJoint_t joint);

/**
 * @brief 退出单控，回到"右杆上下=高度、左右=夹爪"
 * @param  无
 * @return 无
 */
void App_Arm_ClearSingleJoint(void);

/**
 * @brief 查当前单控关节
 * @param  无
 * @return 关节号；ARM_JOINT_NUM = 默认模式
 */
ArmJoint_t App_Arm_GetSingleJoint(void);

/**
 * @brief 手轮推进（10 ms 调用一次）
 * @param up_down    右杆上下 -100~100
 * @param left_right 右杆左右 -100~100（仅默认模式使用）
 * @param fine       1 = 细调
 * @return 无
 * @note  默认模式：上下 = 高度（J2/J3 联动保持夹爪水平），左右 = 夹爪
 * @note  单控模式：上下 = 该关节，左右忽略
 * @note  动作执行中（s_action != FREE）不响应，避免和动作表打架
 */
void App_Arm_Debug_Select(ArmJoint_t joint);

/**
 * @brief 调试模式：按摇杆推当前选中的关节
 * @param stick 摇杆量 -100~100
 * @param fine  1 = 细调
 * @return 无
 * @note  没选关节、或动作表正在跑时不响应
 */
void App_Arm_Debug_Pulse_Update(int8_t stick, uint8_t fine);

void App_Arm_Stick_Update(int8_t up_down, int8_t left_right, uint8_t fine);



#endif /* APP_ARM_H */
