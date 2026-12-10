#include "app_line_route.h"
#include "app_config.h"

// 选路动作从第一阶段起点开始，只初始化一次。
void App_Line_Route_Start(AppLineRouteStart *state, int8_t direction)
{
  state->direction = direction > 0 ? 1 : (direction < 0 ? -1 : 0);
  state->stage = APP_LINE_ROUTE_WAIT_MARKER;
  state->done = 0U;
  state->branch_seen = 0U;
}

static uint8_t Is_Center_Line(const LineInput *input, const LinePattern *pattern)
{
  return pattern->black_count > 0U &&
    pattern->black_count < LINE_SENSOR_COUNT &&
    pattern->group_count == 1U && input->black[2] &&
    !pattern->left_black && !pattern->right_black;
}

// 全黑标记后向目标分支转动，重新接上单条中线后交回普通循迹。
uint8_t App_Line_Route_Update(AppLineRouteStart *state, const LineInput *input,
  const LinePattern *pattern, ChassisSpeed *target)
{
  switch (state->stage)
  {
  case APP_LINE_ROUTE_WAIT_MARKER:
    if (pattern->black_count != LINE_SENSOR_COUNT) return 0U;
    state->stage = APP_LINE_ROUTE_TURN;
    break;
  case APP_LINE_ROUTE_TURN:
    break;
  case APP_LINE_ROUTE_DONE:
  default:
    return 0U;
  }

  if (pattern->black_count < LINE_SENSOR_COUNT)
  {
    if (pattern->black_count == 0U ||
      (state->direction > 0 && (input->black[0] || input->black[1])) ||
      (state->direction < 0 && (input->black[3] || input->black[4])))
      state->branch_seen = 1U;
  }
  if (state->stage == APP_LINE_ROUTE_TURN &&
    (state->direction == 0 || state->branch_seen) && Is_Center_Line(input, pattern))
  {
    state->stage = APP_LINE_ROUTE_DONE;
    state->done = 1U;
    return 0U;
  }

  target->vx = CHASSIS_MERGE_TRIAL_SPEED_MPS;
  target->vy = 0.0f;
  target->wz = state->direction * CHASSIS_MERGE_PASS_TURN_RPS;
  return 1U;
}
