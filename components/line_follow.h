#ifndef LINE_FOLLOW_H
#define LINE_FOLLOW_H

#include "line.h"
#include "mecanum.h"

// 普通循迹、转弯记忆及找线恢复的状态，由调用者持有。
typedef struct
{
    LineFollowState pd;
    uint8_t failed;
    uint8_t stable_count;
    uint8_t center_confirmed;
    float lost_time;
    float center_pattern_age;//距离上次检测到中间线的时间，单位秒。
    float white_time;
    float unclear_time;
    float last_offset;
    float last_correction;
    float valid_age;//	最近有效偏差已经过去的时间，用于判断方向记忆是否过期。
    float recovery_correction;
    uint8_t last_lateral;//不是关闭了横移吗 怎么说是横移还是旋转
    uint8_t recovery_lateral;
    int8_t edge_candidate;//当前候选最外侧探头的方向
    float edge_time;// 同一侧探头触发了多久
    uint8_t split_turn_active;// 分割转弯是否激活
    uint8_t reverse_count;//反侧单点连续出现的拍数，过滤短暂噪点。
    uint8_t turn_center_count;//中间线连续出现的拍数，用于解除转向保护。
    float turn_offset;//建立转向保护时保存的偏差方向。
    float turn_correction;//转向保护期间使用的纠偏量
    float split_turn_age;
    int8_t search_side;//找线时优先搜索的方向。
    uint8_t searching, stop_reason, updated;
} LineTrackState;

typedef struct
{
    LineFollowConfig pd;
    float split_hold_s;//转向记忆留存多久
    float center_confidence_hold_s;
    float edge_confirm_s;
    float edge_lateral_mps;
    float edge_mps;
    uint8_t edge_translate;
    float forward_mps;
    float kp;
    float lateral_sign;
    float max_turn_rps;
    float memory_min_mm;
    float memory_s;
    float period_s;
    float recovery_timeout_s;
    float search_lateral_mps;
    float search_rps;
    float search_timeout_s;
    float slow_mps;
    uint8_t stable_count;
    float turn_threshold_rps;
    float unclear_timeout_s;
    float white_grace_mps;
    float white_grace_s;
} LineTrackConfig;

// 阶段提供选组结果和速度约束，算法只处理当前采样。
typedef struct
{
    uint8_t group_selected;
    uint8_t allow_turn_memory;
    float speed_scale;
    float pivot_forward_m;
} LineTrackOptions;

void Line_Track_SetCorrection(ChassisSpeed *target, float correction,
                              uint8_t lateral, float pivot_forward_m);
void Line_Track_Reset(LineTrackState *state, const LineTrackConfig *config);
void Line_Track_Tick(LineTrackState *state, const LineTrackConfig *config, float dt_s);
uint8_t Line_Track_Update(LineTrackState *state, const LineTrackConfig *config,
    const LineInput *input, const LinePattern *pattern, float offset, float sample_dt,
    const LineTrackOptions *options, ChassisSpeed *target, uint8_t permitted);
uint8_t Line_Track_Recover(LineTrackState *state, const LineTrackConfig *config,
    const LinePattern *pattern, float sample_dt, ChassisSpeed *target,
    uint8_t permitted, float pivot_forward_m);

#endif
