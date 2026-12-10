// 循迹任务：保存路线进度，组织断线跨越，复用已有基础循迹。
#include "app_line_task.h"
#include "app_line_ring.h"
#include "app_config.h"
#include "app_lap_trial.h"
#include "app_chassis_control.h"
#include "app_chassis.h"
#include "app_remote_line.h"
#include "app_vision.h"
#include <math.h>

volatile LineMergeTrialStatus line_merge_trial; // 路线阶段和汇合试跑状态，供调试器读取。
volatile LineHandoffDiagnostic line_handoff_diag; // 汇合到圆环交接处的实时诊断快照。
volatile LineMergeTrialEntry line_merge_trial_log[LINE_MERGE_TRIAL_LOG_SIZE]; // 汇合阶段环形日志。
volatile uint8_t line_merge_trial_freeze; // 置1后冻结普通试跑日志写入。
static uint8_t trial_active, second_origin_valid, merge_origin_valid; // 流程、第二段和汇合里程起点状态。
static uint8_t light_waiting; // 红黄灯停车后，保持到有效绿灯放行。
static float trial_previous_odo, trial_pass_start, trial_turn_start, second_start_odo, merge_origin_odo; // 里程累计基准。
static uint32_t trial_sequence, trial_capture_remaining; // 最近采样序号和剩余日志捕获周期。
static void TrialBefore(uint8_t active);
static void TrialAfter(uint8_t permitted);

enum {
    LINE_MERGE_PASS_NORMAL = 0U,
    LINE_MERGE_PASS_ACTIVE = 1U,
    LINE_MERGE_PASS_FAILED = 2U,
    LINE_PATTERN_CENTER = 4U,
    LINE_PATTERN_CENTER_RIGHT = 6U,
    LINE_PATTERN_CENTER_LEFT = 12U,
    LINE_PATTERN_ALL_BLACK = 31U
};

// 读取视觉锁存的路线编号；没有有效数字时返回无效路线。
static uint8_t App_Line_Task_SelectRoute(void)
{
  const uint8_t route = App_Vision_GetRoute();

  if (route < LINE_ROUTE_FOLD_LINE || route > LINE_ROUTE_CURVE)
    return VISION_ROUTE_INVALID;

  return route;
}

// 红方路线1左、路线3右；蓝方左右镜像，直角保持直行。
static int8_t App_Line_Task_RouteDirectionForSide(uint8_t route, uint8_t blue_side)
{
  int8_t direction = 0;
  switch (route)
  {
  case LINE_ROUTE_FOLD_LINE:
    direction = 1;
    break;
  case LINE_ROUTE_CURVE:
    direction = -1;
    break;
  case LINE_ROUTE_RIGHT_ANGLE:
  default:
    break;
  }
  return blue_side ? -direction : direction;
}

static int8_t App_Line_Task_RouteDirection(uint8_t route)
{
  return App_Line_Task_RouteDirectionForSide(route, CHASSIS_TRIAL_BLUE_SIDE);
}

// 在圆环阶段启动观察器并更新本拍选线参数。
static uint8_t Trial_RingBefore(float odo)
{
    if (!CHASSIS_LAP_TRIAL_ENABLE || line_merge_trial.stage != LINE_FLOW_STAGE_RING)
        return 0U;

    const ChassisYaw yaw = Chassis_Control_GetYaw();
    if (lap_trial.stage == LAP_TRIAL_IDLE) {
        int8_t entry_reference = 0;
        switch (line_merge_trial.route) {
        case LINE_ROUTE_CURVE:
            entry_reference = -line_merge_trial.handoff_side;
            break;
        case LINE_ROUTE_FOLD_LINE:
            entry_reference = line_merge_trial.handoff_side;
            break;
        case LINE_ROUTE_RIGHT_ANGLE:
        default:
            break;
        }
        if (line_merge_trial.route == LINE_ROUTE_RIGHT_ANGLE || line_merge_trial.handoff_side)
            App_Lap_Trial_Start(odo, yaw.radians, entry_reference);
    }

    if (lap_trial.stage == LAP_TRIAL_HANDOFF) {
        line_merge_trial.stage = LINE_FLOW_STAGE_WAIT_LIGHT;
        second_origin_valid = 0U;
        line_merge_trial.second_m = 0.0f;
        App_Lap_Trial_Reset();
        App_Remote_Line_SetJunction(0, 0);
        App_Remote_Line_SetSpeedLimit(CHASSIS_LIGHT_APPROACH_MPS);
        App_Remote_Line_SetWideCrossing(0U);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSecondSegment(0U, 0.0f);
        return 1U;
    }

    App_Remote_Line_SetCurveMerge(0U);
    App_Remote_Line_SetMergeDirection(0);
    App_Remote_Line_SetMergePass(!CHASSIS_LAP_OBSERVE_ONLY &&
        lap_trial.stage == LAP_TRIAL_FAILED && lap_trial.turn_side != 0 ?
        LINE_MERGE_PASS_FAILED : LINE_MERGE_PASS_NORMAL);
    App_Lap_Trial_OpenExit(odo, App_Remote_Line_GetSample().searching);

    const uint8_t stage = lap_trial.stage;
    int8_t side = 0;
    uint8_t mode = APP_LINE_RING_MODE_OFF;
    if (!CHASSIS_LAP_OBSERVE_ONLY) {
        switch (stage) {
        case LAP_TRIAL_APPROACH:
            if (lap_trial.reference_side && App_Lap_Trial_InEntryWindow(odo)) {
                side = lap_trial.reference_side;
                mode = APP_LINE_RING_MODE_ENTRY;
            }
            break;
        case LAP_TRIAL_FOLLOW:
            side = lap_trial.turn_side;
            mode = APP_LINE_RING_MODE_FOLLOW;
            break;
        case LAP_TRIAL_EXIT_ARMED:
        case LAP_TRIAL_EXIT:
            side = -lap_trial.turn_side;
            mode = APP_LINE_RING_MODE_EXIT;
            break;
        default:
            break;
        }
    }
    App_Remote_Line_SetWideCrossing(!CHASSIS_LAP_OBSERVE_ONLY &&
        line_merge_trial.route == LINE_ROUTE_CURVE &&
        (stage == LAP_TRIAL_APPROACH || stage == LAP_TRIAL_FOLLOW));
    App_Remote_Line_SetJunction(side, mode);
    const uint8_t slow = stage == LAP_TRIAL_EXIT_ARMED || stage == LAP_TRIAL_EXIT;
    App_Remote_Line_SetSpeedLimit(!CHASSIS_LAP_OBSERVE_ONLY && slow ?
        CHASSIS_LAP_TRIAL_SPEED_MPS : 0.0f);
    return 1U;
}

// 为当前阶段配置曲线/折线汇合策略、方向和速度。
static void Trial_SetMergeConfig(uint8_t route)
{
    const uint8_t in_window =
        line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE ||
        line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS;
    App_Remote_Line_SetCurveMerge(!in_window ? CURVE_MERGE_OFF :
        (route == LINE_ROUTE_CURVE ? CURVE_MERGE_LOCK_ENTRY : CURVE_MERGE_NOISE_FIRST));

    const int8_t merge_dir =
        (route == LINE_ROUTE_CURVE ? CHASSIS_MERGE_ROUTE3_DIRECTION : CHASSIS_MERGE_ROUTE1_DIRECTION) *
        (CHASSIS_TRIAL_BLUE_SIDE ? -1 : 1);
    App_Remote_Line_SetMergeDirection(in_window ? merge_dir : 0);

    switch (line_merge_trial.stage) {
    case LINE_FLOW_STAGE_MERGE_PASS:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_ACTIVE);
        break;
    case LINE_FLOW_STAGE_FAILED:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_FAILED);
        break;
    default:
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        break;
    }
    const float merge_speed = route == LINE_ROUTE_CURVE ?
        CHASSIS_CURVE_MERGE_SPEED_MPS : CHASSIS_MERGE_TRIAL_SPEED_MPS;
    App_Remote_Line_SetSpeedLimit(line_merge_trial.stage ? merge_speed : 0.0f);
}

uint8_t App_Line_Task_Run(uint8_t active, uint8_t permitted, float dt_s)
{
#if CHASSIS_MERGE_TRIAL_ENABLE
  TrialBefore(active);
#endif
  uint8_t line_active = active;
  const uint8_t waiting_route = active &&
    line_merge_trial.route == VISION_ROUTE_INVALID;
  if (active && line_merge_trial.stage == LINE_FLOW_STAGE_WAIT_LIGHT)
  {
    const uint8_t light = App_Vision_IsOk() ? App_Vision_GetLight() : VISION_LIGHT_UNKNOWN;
    if (light == VISION_LIGHT_RED || light == VISION_LIGHT_YELLOW)
      light_waiting = 1U;
  }
  if (active && (waiting_route || light_waiting || line_merge_trial.stage == LINE_FLOW_STAGE_DONE))
    line_active = 0U;
  uint8_t result = App_Remote_Line_Update(line_active, permitted, dt_s);
  if (active && (waiting_route || light_waiting || line_merge_trial.stage == LINE_FLOW_STAGE_DONE))
  {
    const ChassisSpeed stopped = {0};
    if (permitted && !App_Chassis_SetTarget(&stopped)) result = 0U;
  }
#if CHASSIS_MERGE_TRIAL_ENABLE
  TrialAfter(result);
#endif
  return result;
}

// 在本拍循迹控制前更新路线阶段和各阶段的参数开关。
static void TrialBefore(uint8_t active)
{
    App_Remote_Line_SetWideCrossing(0U);
    if (!active) {
        light_waiting = 0U;
        App_Remote_Line_SetSecondSegment(0U,0.0f);
        App_Lap_Trial_Reset();
        App_Remote_Line_SetJunction(0,0);
        App_Remote_Line_SetRouteStart(0, 0U);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetMergeDirection(0);
        trial_active = 0U;
        App_Remote_Line_SetSpeedLimit(0.0f);
        return; // 保留上次记录供停止后读取。
    }
    const float odo = Chassis_Control_GetOdometry();
    if (!trial_active) {
        trial_active = 1U;
        second_origin_valid=0U;
        merge_origin_valid = 0U;
        line_merge_trial = (LineMergeTrialStatus){0};
        line_handoff_diag = (LineHandoffDiagnostic){0};
        line_merge_trial.route = VISION_ROUTE_INVALID;
        line_merge_trial.candidate_m = -1.0f;
        line_merge_trial_freeze = 0U;
        trial_capture_remaining = 0U;
        trial_previous_odo = odo;
        trial_sequence = App_Remote_Line_GetSample().sequence;
    }
    if (line_merge_trial.route == VISION_ROUTE_INVALID)
        line_merge_trial.route = App_Line_Task_SelectRoute();
    if (line_merge_trial.route >= LINE_ROUTE_FOLD_LINE &&
        line_merge_trial.route <= LINE_ROUTE_CURVE && !line_merge_trial.route_start_done)
        App_Remote_Line_SetRouteStart(
            App_Line_Task_RouteDirection(line_merge_trial.route), 1U);
    else
        App_Remote_Line_SetRouteStart(0, 0U);
    // 上一拍控制产生的实际前进增量，按上一拍循迹状态归类；不清底盘公共计数。
    const float delta = odo - trial_previous_odo;
    trial_previous_odo = odo;
    if (isfinite(delta) && delta > 0.0f) {
        const RemoteLineSample previous = App_Remote_Line_GetSample();
        line_merge_trial.total_m += delta;
        if (previous.valid && !previous.searching) line_merge_trial.follow_m += delta;
        else line_merge_trial.search_m += delta;
    }
    // 第二段从绿灯放行位置计程。
    line_merge_trial.second_m = second_origin_valid ?
        fmaxf(0.0f, odo - second_start_odo) : 0.0f;
    App_Remote_Line_SetSecondSegment(line_merge_trial.stage == LINE_FLOW_STAGE_SECOND,
                                    line_merge_trial.second_m);
    if (line_merge_trial.stage == LINE_FLOW_STAGE_FAILED) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetJunction(0,0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_FAILED);
        return;
    }
    if (Trial_RingBefore(odo)) return;
    if (line_merge_trial.stage == LINE_FLOW_STAGE_WAIT_LIGHT) {
        App_Remote_Line_SetJunction(0, 0);
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(CHASSIS_LIGHT_APPROACH_MPS);
        App_Remote_Line_SetSecondSegment(0U, 0.0f);
        if (App_Vision_IsOk() == 0U || App_Vision_GetLight() != VISION_LIGHT_GREEN)
            return;

        line_merge_trial.stage = LINE_FLOW_STAGE_SECOND;
        light_waiting = 0U;
        second_start_odo = odo;
        second_origin_valid = 1U;
        line_merge_trial.second_m = 0.0f;
        App_Remote_Line_SetSecondSegment(1U, 0.0f);
    }
    App_Remote_Line_SetJunction(0,0);
    static const float length[3] = {
        CHASSIS_MERGE_ROUTE1_M,
        CHASSIS_MERGE_ROUTE2_M,
        CHASSIS_MERGE_ROUTE3_M
    };
    const uint8_t route = line_merge_trial.route;
    if (route < LINE_ROUTE_FOLD_LINE || route > LINE_ROUTE_CURVE) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetSpeedLimit(0.0f);
        return;
    }
    // 绿灯放行后进入第二段；保持普通循迹并开放里程窗口内的断线跨越。
    if (line_merge_trial.stage == LINE_FLOW_STAGE_SECOND ||
        line_merge_trial.stage == LINE_FLOW_STAGE_DONE) {
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(0.0f);
        return;
    }

    // 三条路线均从实际全黑分叉计程，不重复加入起步段距离。
    const float progress = merge_origin_valid ?
        fmaxf(0.0f, odo - merge_origin_odo) : 0.0f;
    if (route == LINE_ROUTE_RIGHT_ANGLE) {
        // 直角普通循迹直接通过汇合口，到圆环入口观察范围再启动圆环。
        if(line_merge_trial.route_start_done &&
           progress>=length[1]-CHASSIS_MERGE_PREPARE_AHEAD_M)
            line_merge_trial.stage = LINE_FLOW_STAGE_RING;
        App_Remote_Line_SetCurveMerge(0U);
        App_Remote_Line_SetMergeDirection(0);
        App_Remote_Line_SetMergePass(LINE_MERGE_PASS_NORMAL);
        App_Remote_Line_SetSpeedLimit(0.0f);
        return;
    }
    switch (line_merge_trial.stage) {
    case LINE_FLOW_STAGE_FIRST:
        if (line_merge_trial.route_start_done &&
            progress >= length[route-1U] - CHASSIS_MERGE_PREPARE_AHEAD_M -
            CHASSIS_MERGE_EARLY_M + (route == LINE_ROUTE_CURVE ? CHASSIS_CURVE_MERGE_DELAY_M : 0.0f))
            line_merge_trial.stage = LINE_FLOW_STAGE_MERGE_OBSERVE;
        break;
    case LINE_FLOW_STAGE_MERGE_OBSERVE:
        if (progress > length[route-1U] + CHASSIS_MERGE_WINDOW_AFTER_M) {
            line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
            line_merge_trial.stop_reason = 1U;
        }
        break;
    case LINE_FLOW_STAGE_MERGE_PASS:
        line_merge_trial.pass_m = line_merge_trial.total_m - trial_pass_start;
        break;
    default:
        break;
    }
    // 窗口只限制事件发现；确认后直到完成或失败才退出。
    Trial_SetMergeConfig(route);
}

// 更新汇合/圆环交接诊断快照，供调试器读取停车现场。
static void Record_Handoff(const RemoteLineSample *sample, uint8_t permitted)
{
    line_handoff_diag=(LineHandoffDiagnostic){
        line_merge_trial.stage, line_merge_trial.stop_reason, lap_trial.stage, lap_trial.stop_reason,
        permitted, sample->valid, sample->pattern, sample->searching, CHASSIS_LAP_OBSERVE_ONLY,
        sample->stop_reason,
        sample->target.vx, sample->target.wz, lap_trial.approach_m,
        line_merge_trial.pass_m, line_merge_trial.pass_s
    };
}

// 保存循迹模块提供的汇合方向快照，供阶段判断和调试读取。
static void Trial_RecordMergeSample(const RemoteLineSample *sample)
{
    if (sample->curve_noise_side)
        line_merge_trial.curve_noise_side = sample->curve_noise_side;
    if (sample->curve_noise_count > line_merge_trial.curve_noise_count)
        line_merge_trial.curve_noise_count = sample->curve_noise_count;
    line_merge_trial.curve_reference_valid = sample->curve_reference_valid;
    line_merge_trial.curve_waiting = sample->curve_waiting;
    line_merge_trial.curve_wait_s = sample->curve_wait_s;
    line_merge_trial.curve_entry_side = sample->curve_entry_side;
    line_merge_trial.curve_exit_side = sample->curve_exit_side;
}

// 写入一条普通试跑记录；冻结时只保留实时交接诊断。
static void Trial_RecordLog(const RemoteLineSample *sample)
{
    if (line_merge_trial_freeze) return;

    const uint16_t head = line_merge_trial.head;
    line_merge_trial_log[head] = (LineMergeTrialEntry){
        line_merge_trial.ticks, line_merge_trial.follow_m, line_merge_trial.search_m,
        sample->target.vx, sample->target.wz, sample->pattern,
        line_merge_trial.stage, sample->valid, sample->searching,
        sample->merge_direction, sample->merge_valid, sample->merge_accepted,
        sample->merge_offset, sample->merge_age,
        sample->merge_recovery, sample->merge_recovery_s,
        line_merge_trial.stop_reason, line_merge_trial.seen_black,
        sample->merge_candidate, sample->merge_candidate_offset, sample->merge_trusted_wz
    };
    line_merge_trial.head = (uint16_t)((head + 1U) % LINE_MERGE_TRIAL_LOG_SIZE);
    if (line_merge_trial.count < LINE_MERGE_TRIAL_LOG_SIZE)
        line_merge_trial.count++;
    if (trial_capture_remaining && --trial_capture_remaining == 0U)
        line_merge_trial_freeze = 1U;
}
// 根据本拍循迹结果推进汇合、圆环和第二段状态，并记录诊断。
static void TrialAfter(uint8_t permitted)
{
    if (!trial_active) return;
    const RemoteLineSample sample = App_Remote_Line_GetSample();
    // 上电模式切换先等待底盘停稳；尚未启动采样不算循迹失败。
    if (!permitted && line_merge_trial.stage == LINE_FLOW_STAGE_FIRST &&
        line_merge_trial.ticks == 0U && sample.stop_reason == 0U &&
        App_Chassis_GetStatus() == CHASSIS_STATUS_STOPPING) {
        Record_Handoff(&sample,permitted);
        return;
    }
    if (!permitted && line_merge_trial.stage != LINE_FLOW_STAGE_DONE) {
        line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
        line_merge_trial.stop_reason=sample.stop_reason;
    }
    if (sample.sequence == trial_sequence) {
        if (!permitted) line_merge_trial_freeze = 1U;
        Record_Handoff(&sample,permitted);
        return;
    }
    if (!merge_origin_valid && App_Remote_Line_GetRouteMarkerSeen()) {
        merge_origin_odo = Chassis_Control_GetOdometry();
        merge_origin_valid = 1U;
    }
    if (App_Remote_Line_GetRouteStartDone())
        line_merge_trial.route_start_done = 1U;
    // 曲线汇合退出时循迹模块会关闭观察策略；保留已锁定噪音侧供圆环入口判断使用。
    Trial_RecordMergeSample(&sample);
    trial_sequence = sample.sequence;
    line_merge_trial.ticks++;
    if(CHASSIS_LAP_TRIAL_ENABLE && lap_trial.stage!=LAP_TRIAL_IDLE) {
        const ChassisYaw yaw=Chassis_Control_GetYaw();
        App_Lap_Trial_Update(sample.pattern,sample.valid,sample.searching,permitted,
                             sample.dt_s,Chassis_Control_GetOdometry(),yaw.radians,yaw.valid);
        App_Lap_Trial_Record(sample.pattern);
    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE && permitted &&
        sample.valid && sample.curve_noise_side) {
        line_merge_trial.stage = LINE_FLOW_STAGE_MERGE_PASS;
        line_merge_trial.candidate_m=line_merge_trial.follow_m;
        trial_pass_start=line_merge_trial.total_m;
        trial_capture_remaining=0U;
    }
    // 曲线和折线均有：merge_side = Opposite(noise_side)
    // 曲线：ring_entry_side = Opposite(merge_side) = noise_side
    // 折线：ring_entry_side = merge_side
    if ((line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_OBSERVE ||
         line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS) && !permitted) {
        line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
        line_merge_trial.stop_reason = sample.merge_stop_reason == 3U ? 7U :
            (sample.merge_stop_reason == 2U ? 4U :
            (sample.merge_stop_reason == 1U ? 5U : 6U));
    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_MERGE_PASS) {
        if (isfinite(sample.dt_s) && sample.dt_s > 0.0f) line_merge_trial.pass_s += sample.dt_s;
        if (sample.valid && sample.merge_crossing &&
            sample.pattern == LINE_PATTERN_ALL_BLACK)
            line_merge_trial.seen_black = 1U;
        if(sample.curve_exit_side && !line_merge_trial.handoff_side) {
            line_merge_trial.handoff_side=sample.curve_exit_side;
            trial_turn_start=Chassis_Control_GetOdometry();
        }
        line_merge_trial.turn_m=fmaxf(0.0f,Chassis_Control_GetOdometry()-trial_turn_start);
        const uint8_t centered = sample.pattern == LINE_PATTERN_CENTER ||
            sample.pattern == LINE_PATTERN_CENTER_RIGHT ||
            sample.pattern == LINE_PATTERN_CENTER_LEFT;
        if (permitted && sample.valid && sample.curve_exit_side && centered &&
           line_merge_trial.turn_m>=CHASSIS_MERGE_PASS_MIN_M) {
            line_merge_trial.stage = LINE_FLOW_STAGE_RING;
            trial_capture_remaining=50U;
        }

    }
    if (line_merge_trial.stage == LINE_FLOW_STAGE_SECOND) {
        if (!permitted) {
            line_merge_trial.stage = LINE_FLOW_STAGE_FAILED;
            line_merge_trial.stop_reason=sample.stop_reason;
        } else if (sample.segment_done) {
            line_merge_trial.stage = LINE_FLOW_STAGE_DONE;
        }
    }
    Trial_RecordLog(&sample);
    if (!permitted) line_merge_trial_freeze = 1U;
    Record_Handoff(&sample,permitted);
}

void App_Line_Task_Init(void)
{
    trial_active = 0U;
    second_origin_valid = 0U;
    App_Remote_Line_Update(0U, 0U, 0.01f);
    TrialBefore(0U);
}
