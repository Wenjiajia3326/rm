#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "line.h"
#include "mecanum.h"

// 普通循迹、转弯记忆及找线恢复的运行状态，由调用者持有并跨采样周期保留。
typedef struct
{
    LineFollowState pd;          // 偏差滤波器和 PD 控制器内部状态。
    uint8_t failed;              // 本轮循迹已锁定失败；退出自动循迹并复位后清除。
    uint8_t stable_count;        // 当前居中图案已连续确认的采样次数。
    uint8_t center_confirmed;    // 是否已确认探头看到单一居中线组。
    float lost_time;             // 当前连续无有效循迹线的累计时间，秒。
    float center_pattern_age;    // 居中确认距今的时间，秒。
    float white_time;            // 当前连续全白的累计时间，秒。
    float unclear_time;          // 当前连续模糊/无法选组图案的累计时间，秒。
    float last_offset;           // 最近一次有效线偏差，毫米；正负方向按 line.c 约定。
    float last_correction;       // 最近一次转向纠偏输出，弧度/秒。
    float valid_age;             // 最近一次有效线偏差距今的时间，秒。
    float recovery_correction;   // 本轮丢线恢复时沿用的转向纠偏，弧度/秒。
    uint8_t split_turn_active;   // 是否正在保持分叉前建立的转向记忆。
    uint8_t reverse_count;       // 分叉记忆期间反侧单点信号的连续次数。
    uint8_t turn_center_count;   // 分叉记忆期间居中线图案的连续次数。
    float turn_offset;           // 建立分叉转向记忆时的线偏差，毫米。
    float turn_correction;       // 当前保存并用于保持的分叉转向纠偏，弧度/秒。
    float split_turn_age;        // 分叉转向记忆已保持的时间，秒。
    int8_t search_side;           // 丢线后的搜索方向：+1/-1；0表示尚无方向记忆。
    uint8_t searching;           // 当前是否处于丢线找回阶段。
    uint8_t stop_reason;         // 循迹失败/停车原因代码；0表示无记录。
    uint8_t updated;             // 本拍是否成功执行了有线循迹更新。
} LineTrackState;

typedef struct
{
    LineFollowConfig pd;           // 主循迹 PD 参数：偏差滤波、比例/微分增益等。
    float split_hold_s;            // 检测到分叉后保留原转向记忆的最长时间；到时解除记忆，秒。
    float center_confidence_hold_s;// 已确认居中后，短暂容忍特定分叉图案并保留居中可信度的时间，秒。
    float edge_mps;                // 左/右外侧探头参与检测时的前进速度 vx；不是横移速度 vy，米/秒。
    float forward_mps;             // 居中图案达到 stable_count 后使用的正常前进速度，米/秒。
    float kp;                      // 将探头线偏差换算为分叉转向角速度 wz 时使用的比例增益。
    float max_turn_rps;            // 限制 PD 和分叉记忆的转向角速度 wz；不会生成横移 vy，弧度/秒。
    float memory_min_mm;           // 探头线偏差的阈值，达到后才记录方向；这是测量偏差，不是横移 vy，毫米。
    float memory_s;                // 最近有效偏差可用于全白恢复的最长年龄，超过后不再沿用，秒。
    float period_s;                // 名义循迹采样周期；用于判断方向记忆是否足够新，秒。
    float recovery_timeout_s;      // 连续丢线累计达到此时间后，结束恢复并报告失败，秒。
    float search_rps;              // 没有可用偏差记忆时，原地旋转搜索线的角速度 wz；横移 vy 保持为0，弧度/秒。
    float search_timeout_s;        // 全白持续达到此时间仍未找到线时，报告找线超时，秒。
    float slow_mps;                // 偏差较大或尚未确认居中时使用的保守前进速度，米/秒。
    uint8_t stable_count;          // 居中候选必须连续满足的采样次数；满足后切到 forward_mps。
    float turn_threshold_rps;      // 居中候选的转向需求上限；PD需求超过此值时不算居中，弧度/秒。
    float unclear_timeout_s;       // 全黑、分离边缘等模糊图案持续达到此时间后报告超时，秒。
    float white_grace_mps;         // 有方向记忆时，全白初期继续向前的速度，米/秒。
    float white_grace_s;           // 全白初期按记忆方向向前的持续时间；之后改为原地旋转找线，秒。
} LineTrackConfig;

// 阶段提供选组结果和速度约束，算法只处理当前采样。
typedef struct
{
    uint8_t group_selected;      // 上层已选定分组时置1，普通循迹不再自行覆盖该选组结果。
    uint8_t allow_turn_memory;   // 置1时启用普通循迹的分叉转向记忆；汇合接管时可关闭。
    float speed_scale;           // 只缩放本拍前进速度 vx；1.0不变，0.5为一半，不改变 wz。
} LineTrackOptions;

// 写入转向纠偏：vy固定为0，仅设置角速度wz。
void Line_Track_SetCorrection(ChassisSpeed *target, float correction);
// 清空循迹状态，并使方向记忆初始为无效。
void Line_Track_Reset(LineTrackState *state, const LineTrackConfig *config);
// 推进未采到有效线图案时也需更新的计时状态。
void Line_Track_Tick(LineTrackState *state, const LineTrackConfig *config, float dt_s);
// 处理有线图案并计算底盘目标；返回本拍是否允许底盘输出。
uint8_t Line_Track_Update(LineTrackState *state, const LineTrackConfig *config,
    const LineInput *input, const LinePattern *pattern, float offset, float sample_dt,
    const LineTrackOptions *options, ChassisSpeed *target, uint8_t permitted);
// 处理全白/全黑等无有效偏差图案，按记忆方向恢复或搜索；返回输出许可。
uint8_t Line_Track_Recover(LineTrackState *state, const LineTrackConfig *config,
    const LinePattern *pattern, float sample_dt, ChassisSpeed *target,
    uint8_t permitted);

#endif
