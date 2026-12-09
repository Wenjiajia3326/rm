#ifndef APP_LINE_RING_H
#define APP_LINE_RING_H
#include "app_line_frame.h"

enum {
    APP_LINE_RING_MODE_OFF = 0U,
    APP_LINE_RING_MODE_ENTRY = 1U,
    APP_LINE_RING_MODE_EXIT = 2U,
    APP_LINE_RING_MODE_FOLLOW = 3U,
    APP_LINE_RING_MODE_EXIT_WIDE = 4U
};

// 进出环判定在 app_lap_trial，本模块保存阶段选线方向并执行选组。
typedef struct {
    int8_t side;                   // 当前入口/绕环/出口选线偏向：+左、-右。
    uint8_t mode, wide_crossing;   // 圆环阶段选线模式及是否启用宽黑处理。
    float turn_memory;             // 圆环阶段最近可靠转向记忆，rad/s。
    float wide_crossing_s;         // 连续全黑或宽黑状态持续时间，秒。
} AppLineRingState;

// 设置圆环阶段的选线方向和阶段模式；mode为0时关闭选线偏置。
void App_Line_Ring_SetDirection(AppLineRingState *state, int8_t side, uint8_t mode);
// 根据圆环方向初始化找线记忆，并更新宽黑计时状态。
void App_Line_Ring_Prepare(AppLineRingState *state, LineTrackState *follow,
                          const LinePattern *pattern);
// 处理圆环出口全黑或曲线宽黑；返回1表示本函数接管了本拍。
uint8_t App_Line_Ring_Crossing(AppLineRingState *state, const AppLineFrame *frame,
    const LinePattern *pattern, float dt_s, uint8_t merging, ChassisSpeed *target,
    uint8_t permitted, uint8_t *result);
// 多线图案下按圆环方向选取线组并更新偏差；返回1表示选组成功。
uint8_t App_Line_Ring_Select(const AppLineRingState *state, LineTrackState *follow,
    const LineInput *input, const LinePattern *pattern, uint8_t bits, float *offset);
#endif
