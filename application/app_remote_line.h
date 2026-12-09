#ifndef APP_REMOTE_LINE_H
#define APP_REMOTE_LINE_H
#include <stdint.h>
#include "app_line_frame.h"
#include "app_line_merge.h"

RemoteLineSample App_Remote_Line_GetSample(void);
// 0取消限速；只限制正向速度，不修改转向、停车或找线方向。
void App_Remote_Line_SetSpeedLimit(float speed_mps);
// 汇合窗口：0关闭，+1偏左，-1偏右；出口侧仅用于等距候选。
void App_Remote_Line_SetMergeDirection(int8_t direction);
// 0普通选组，1有界通过，2失败停车；仅由同任务的汇合阶段管理调用。
void App_Remote_Line_SetMergePass(uint8_t state);
// 设置曲线/折线汇合策略，取值见 app_line_merge.h 中的 CURVE_MERGE_*。
void App_Remote_Line_SetCurveMerge(uint8_t enabled);
// 开关曲线路段宽黑信号处理。
void App_Remote_Line_SetWideCrossing(uint8_t enabled);
// 更新第二段隧道任务的启用状态和当前里程。
void App_Remote_Line_SetSecondSegment(uint8_t enabled,float progress_m);
// 设置圆环阶段选线侧和模式；side为+左/-右，mode由路线任务阶段定义。
void App_Remote_Line_SetJunction(int8_t side, uint8_t mode);

// 遥控循迹试车入口：返回本周期是否允许底盘输出；不直接操作电机。
// 离开模式1才清除失败锁存；失联或互锁禁止出力时立即锁存停车。
uint8_t App_Remote_Line_Update(uint8_t selected, uint8_t permitted, float dt_s);
#endif
