#ifndef APP_LINE_ROUTE_H
#define APP_LINE_ROUTE_H

#include <stdint.h>
#include "line.h"
#include "mecanum.h"

enum {
  APP_LINE_ROUTE_WAIT_MARKER = 0U,
  APP_LINE_ROUTE_TURN = 1U,
  APP_LINE_ROUTE_DONE = 2U
};

typedef struct {
  int8_t direction;
  uint8_t stage;
  uint8_t done;
  uint8_t branch_seen;
} AppLineRouteStart;

/// @brief 初始化路线分叉动作，direction 为 +左、-右、0直行。
void App_Line_Route_Start(AppLineRouteStart *state, int8_t direction);
/// @brief 等待全黑分叉并执行选路；返回1表示本拍由选路动作接管。
uint8_t App_Line_Route_Update(AppLineRouteStart *state, const LineInput *input,
  const LinePattern *pattern, ChassisSpeed *target);

#endif
