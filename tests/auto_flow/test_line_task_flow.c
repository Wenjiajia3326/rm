#include <assert.h>
#include <stdio.h>
#include "app_config.h"
#include "app_chassis.h"
#include "app_chassis_control.h"
#include "app_lap_trial.h"
#include "app_line_task.h"
#include "app_remote_line.h"
#include "app_vision.h"
#include "app_line_tunnel.h"

#include "../../application/app_line_task.c"

static float fake_odo;
static uint8_t fake_light, fake_vision_ok, remote_selected;
static uint8_t second_segment_enabled;
static float second_segment_progress;
static ChassisSpeed chassis_target;

float Chassis_Control_GetOdometry(void) { return fake_odo; }
ChassisYaw Chassis_Control_GetYaw(void) { return (ChassisYaw){0}; }
ChassisStatus App_Chassis_GetStatus(void) { return CHASSIS_STATUS_IDLE; }
uint8_t App_Chassis_SetTarget(const ChassisSpeed *target)
{
    chassis_target = *target;
    return 1U;
}

RemoteLineSample App_Remote_Line_GetSample(void) { return (RemoteLineSample){0}; }
uint8_t App_Remote_Line_Update(uint8_t selected, uint8_t permitted,
                               float dt_s)
{
    (void)dt_s;
    remote_selected = selected;
    return permitted;
}
void App_Remote_Line_SetSpeedLimit(float speed) { (void)speed; }
void App_Remote_Line_SetMergeDirection(int8_t direction) { (void)direction; }
void App_Remote_Line_SetMergePass(uint8_t state) { (void)state; }
void App_Remote_Line_SetCurveMerge(uint8_t policy) { (void)policy; }
void App_Remote_Line_SetWideCrossing(uint8_t enabled) { (void)enabled; }
void App_Remote_Line_SetSecondSegment(uint8_t enabled, float progress)
{
    second_segment_enabled = enabled;
    second_segment_progress = progress;
}
void App_Remote_Line_SetJunction(int8_t side, uint8_t mode)
{ (void)side; (void)mode; }

uint8_t App_Vision_GetLight(void) { return fake_light; }
uint8_t App_Vision_IsOk(void) { return fake_vision_ok; }

static void Test_Ring_Handoff_Waits_For_Green(void)
{
    App_Line_Task_Init();
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.route == CHASSIS_MERGE_TRIAL_ROUTE);
    assert(line_merge_trial.stage == 0U);
    assert(remote_selected == 1U);

    line_merge_trial.route = 2U;
    line_merge_trial.stage = 4U;
    lap_trial.stage = LAP_TRIAL_HANDOFF;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);

    assert(line_merge_trial.stage == 5U); // waiting for light
    assert(second_segment_enabled == 0U);

    fake_vision_ok = 0U;
    fake_light = VISION_LIGHT_GREEN;
    fake_odo = 0.20f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 5U);
    assert(remote_selected == 0U);

    fake_vision_ok = 1U;
    fake_light = VISION_LIGHT_RED;
    fake_odo = 0.25f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 5U);
    assert(remote_selected == 0U);
    assert(chassis_target.vx == 0.0f && chassis_target.vy == 0.0f && chassis_target.wz == 0.0f);

    fake_light = VISION_LIGHT_GREEN;
    fake_odo = 0.31f;
    (void)App_Line_Task_Run(1U, 1U, 0.01f);
    assert(line_merge_trial.stage == 6U); // second segment starts on green
    assert(remote_selected == 1U);
    assert(second_segment_enabled == 1U);
    assert(second_segment_progress == 0.0f);
    assert(line_merge_trial.second_m == 0.0f);
}

static void Test_Second_Segment_White_Gap_Uses_Distance_Window(void)
{
    const LinePattern white = {0};
    ChassisSpeed target = {0};
    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, 0.0f);

    AppLineTunnelResult result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 0U);
    assert(target.vx == 0.0f);

    App_Line_Tunnel_SetProgress(1U, CHASSIS_SECOND_GAP_MIN_M);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 1U);
    assert(result.stop_reason == 0U);
    assert(target.vx == CHASSIS_GAP_SPEED_MPS);

    App_Line_Tunnel_SetProgress(1U,
        CHASSIS_SECOND_GAP_MIN_M + CHASSIS_SECOND_GAP_MAX_TRAVEL_M + 0.001f);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 1U);
    assert(result.stop_reason == 16U);

    App_Line_Tunnel_SetProgress(0U, 0.0f);
    App_Line_Tunnel_SetProgress(1U, CHASSIS_SECOND_GAP_MAX_M + 0.001f);
    target = (ChassisSpeed){0};
    result = App_Line_Tunnel_Update(&white, 0.01f, &target);
    assert(result.handled == 0U);
    assert(target.vx == 0.0f);
}

int main(void)
{
    Test_Ring_Handoff_Waits_For_Green();
    Test_Second_Segment_White_Gap_Uses_Distance_Window();
    puts("new line task flow tests passed");
    return 0;
}
