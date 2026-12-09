#include "app_line_tunnel.h"
#include "app_config.h"
#include <math.h>
#include <stddef.h>

static uint8_t enabled;                         // 第二段隧道逻辑是否启用。
static uint8_t gap_active, gap_done, gap_found, segment_done; // 断线状态、重新见线计数及完成标志。
static float progress_m, gap_elapsed, gap_start_m; // 第二段里程、断线计时和断线起点里程。

// 更新第二段里程；阶段启停时清除上一次断线状态。
void App_Line_Tunnel_SetProgress(uint8_t active, float progress)
{
    if (active != enabled) {
        gap_active = gap_done = gap_found = segment_done = 0U;
        gap_elapsed = 0.0f;
    }
    enabled = active;
    progress_m = progress;
}

// 在配置里程窗口内跨越短断线，并确认重新见线。
AppLineTunnelResult App_Line_Tunnel_Update(const LinePattern *pattern,
                                           float dt_s,
                                           ChassisSpeed *target)
{
    AppLineTunnelResult result = {0};
    if (!enabled || pattern == NULL || target == NULL ||
        !isfinite(dt_s) || dt_s <= 0.0f) return result;

    if (segment_done) {
        result.handled = 1U;
        return result;
    }

    if (CHASSIS_SECOND_END_ENABLE && !gap_active &&
        progress_m >= CHASSIS_SECOND_END_M && pattern->black_count) {
        segment_done = 1U;
        result.handled = 1U;
        return result;
    }

    if (!gap_done && !gap_active && !pattern->black_count &&
        progress_m >= CHASSIS_SECOND_GAP_MIN_M &&
        progress_m <= CHASSIS_SECOND_GAP_MAX_M) {
        gap_active = 1U;
        gap_start_m = progress_m;
    }

    if (!gap_active) return result;

    gap_elapsed += dt_s;
    if (gap_elapsed >= CHASSIS_GAP_TIMEOUT_S ||
        progress_m - gap_start_m >= CHASSIS_SECOND_GAP_MAX_TRAVEL_M) {
        result.handled = 1U;
        result.stop_reason = 16U;
        return result;
    }

    if (pattern->black_count && pattern->black_count < LINE_SENSOR_COUNT)
        gap_found++;
    else
        gap_found = 0U;

    if (gap_found >= CHASSIS_LINE_CONFIRM_COUNT) {
        gap_active = 0U;
        gap_done = 1U;
        result.reacquired = 1U;
        return result;
    }

    target->vx = CHASSIS_GAP_SPEED_MPS;
    result.handled = 1U;
    return result;
}

// 返回断线模块状态快照。
AppLineTunnelStatus App_Line_Tunnel_GetStatus(void)
{
    return (AppLineTunnelStatus){gap_active, gap_done, segment_done};
}
