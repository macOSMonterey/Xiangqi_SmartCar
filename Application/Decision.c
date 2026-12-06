#include "Decision.h"
#include "detect_task.h"
#include "referee.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>

#define DECISION_PI                     3.14159265358979323846f
#define DECISION_COMM_TIMEOUT_MS        1000U
#define DECISION_DEFAULT_PERIOD_S       0.01f
#define DECISION_FEEDBACK_RETRY_MS      200U

#define DECISION_SCAN_YAW_RATE_RAD_S    0.35f
#define DECISION_SCAN_REVERSE_MS        3000U

#define DECISION_ARRIVE_DISTANCE_CM     2.0f
#define DECISION_ARRIVE_YAW_RAD         (5.0f * DECISION_PI / 180.0f)

#define DECISION_PUSH_DISTANCE_CM       15.0f
#define DECISION_PUSH_ARRIVE_CM         1.0f
#define DECISION_PUSH_TIME_MS           1500U

static volatile DecisionState_t decision_state = DECISION_STATE_OFFLINE;
static DecisionState_t decision_state_before_offline =
    DECISION_STATE_SCAN_TARGET;
static uint32_t decision_state_enter_tick = 0U;
static uint32_t decision_last_update_tick = 0U;
static uint32_t decision_last_report_tick = 0U;
static uint8_t decision_complete_reported = 0U;

static volatile float decision_target_x_cm = 0.0f;
static volatile float decision_target_y_cm = 0.0f;
static volatile float decision_target_yaw_rad = 0.0f;
static volatile uint8_t decision_target_valid = 0U;

static float decision_scan_yaw_rad = 0.0f;
static float decision_push_target_x_cm = 0.0f;
static float decision_push_target_y_cm = 0.0f;
static float decision_push_yaw_rad = 0.0f;

static float Decision_WrapPi(float angle)
{
    while (angle > DECISION_PI)
    {
        angle -= 2.0f * DECISION_PI;
    }

    while (angle < -DECISION_PI)
    {
        angle += 2.0f * DECISION_PI;
    }

    return angle;
}

static void Decision_ReadCurrentPose(float *x_cm,
                                     float *y_cm,
                                     float *yaw_rad)
{
    taskENTER_CRITICAL();
    if (x_cm != NULL)
    {
        *x_cm = Chassis_Move.Chassis_Current_Pos.x;
    }

    if (y_cm != NULL)
    {
        *y_cm = Chassis_Move.Chassis_Current_Pos.y;
    }

    if (yaw_rad != NULL)
    {
        *yaw_rad = Chassis_Move.Chassis_Current_Pos.yaw;
    }

    taskEXIT_CRITICAL();
}

static void Decision_WriteTargetPose(float x_cm,
                                     float y_cm,
                                     float yaw_rad)
{
    taskENTER_CRITICAL();
    Chassis_Move.Chassis_Target_Pos.x = x_cm;
    Chassis_Move.Chassis_Target_Pos.y = y_cm;
    Chassis_Move.Chassis_Target_Pos.yaw =
        Decision_WrapPi(yaw_rad);
    taskEXIT_CRITICAL();
}

static void Decision_WriteCurrentAsTarget(void)
{
    float current_x_cm;
    float current_y_cm;
    float current_yaw_rad;

    Decision_ReadCurrentPose(&current_x_cm,
                             &current_y_cm,
                             &current_yaw_rad);

    Decision_WriteTargetPose(current_x_cm,
                             current_y_cm,
                             current_yaw_rad);
}

static void Decision_EnterState(DecisionState_t new_state, uint32_t now_tick)
{
    float current_x_cm;
    float current_y_cm;
    float current_yaw_rad;

    Decision_ReadCurrentPose(&current_x_cm,
                             &current_y_cm,
                             &current_yaw_rad);

    taskENTER_CRITICAL();
    if (new_state == DECISION_STATE_SCAN_TARGET)
    {
        decision_scan_yaw_rad = current_yaw_rad;
    }

    if (new_state == DECISION_STATE_PUSH_TARGET)
    {
        decision_push_yaw_rad = current_yaw_rad;
        decision_push_target_x_cm =
            current_x_cm +
            DECISION_PUSH_DISTANCE_CM * cosf(current_yaw_rad);
        decision_push_target_y_cm =
            current_y_cm +
            DECISION_PUSH_DISTANCE_CM * sinf(current_yaw_rad);
    }

    if (new_state == DECISION_STATE_COMPLETE_TARGET)
    {
        decision_complete_reported = 0U;
        decision_last_report_tick = 0U;
    }

    decision_state = new_state;
    decision_state_enter_tick = now_tick;
    taskEXIT_CRITICAL();
}

static uint8_t Decision_UpperComputerOnline(void)
{
    const error_t *error_list;
    uint32_t now_tick;
    uint32_t last_receive_tick;

    /*
     * 当前工程没有统一创建 detect_task，因此这里直接使用 REFEREE_TOE
     * 的接收时间做超时判断，不能只依赖 toe_is_error()。
     */
    error_list = get_error_list_point();
    now_tick = xTaskGetTickCount();
    last_receive_tick = error_list[REFEREE_TOE].new_time;

    if (last_receive_tick == 0U)
    {
        return 0U;
    }

    return ((now_tick - last_receive_tick) <=
            pdMS_TO_TICKS(DECISION_COMM_TIMEOUT_MS)) ? 1U : 0U;
}

void Decision_Init(void)
{
    uint32_t now_tick = xTaskGetTickCount();

    decision_target_x_cm = 0.0f;
    decision_target_y_cm = 0.0f;
    decision_target_yaw_rad = 0.0f;
    decision_target_valid = 0U;
    decision_scan_yaw_rad = 0.0f;
    decision_push_target_x_cm = 0.0f;
    decision_push_target_y_cm = 0.0f;
    decision_push_yaw_rad = 0.0f;
    decision_complete_reported = 0U;
    decision_last_report_tick = 0U;

    decision_state = DECISION_STATE_OFFLINE;
    decision_state_before_offline = DECISION_STATE_SCAN_TARGET;
    decision_state_enter_tick = now_tick;
    decision_last_update_tick = now_tick;

    Decision_WriteCurrentAsTarget();
}

uint8_t Decision_SetTarget(float world_x_cm,
                           float world_y_cm,
                           float world_yaw_rad)
{
    if ((isfinite(world_x_cm) == 0) ||
        (isfinite(world_y_cm) == 0) ||
        (isfinite(world_yaw_rad) == 0))
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    decision_target_x_cm = world_x_cm;
    decision_target_y_cm = world_y_cm;
    decision_target_yaw_rad = Decision_WrapPi(world_yaw_rad);
    decision_target_valid = 1U;
    taskEXIT_CRITICAL();

    return 1U;
}

void Decision_ClearTarget(void)
{
    taskENTER_CRITICAL();
    decision_target_valid = 0U;
    taskEXIT_CRITICAL();
}

void Decision_RequestScan(void)
{
    uint32_t now_tick = xTaskGetTickCount();

    Decision_ClearTarget();
    Decision_EnterState(DECISION_STATE_SCAN_TARGET, now_tick);
    Decision_WriteCurrentAsTarget();
}

uint8_t Decision_RequestPush(void)
{
    uint32_t now_tick = xTaskGetTickCount();

    if ((Decision_UpperComputerOnline() == 0U) ||
        (decision_target_valid == 0U))
    {
        return 0U;
    }

    Decision_EnterState(DECISION_STATE_PUSH_TARGET, now_tick);
    return 1U;
}

DecisionState_t Decision_GetState(void)
{
    DecisionState_t state;

    taskENTER_CRITICAL();
    state = decision_state;
    taskEXIT_CRITICAL();

    return state;
}

uint8_t Decision_IsUpperComputerOnline(void)
{
    return Decision_UpperComputerOnline();
}

uint8_t Decision_IsTargetValid(void)
{
    return decision_target_valid;
}

float Decision_GetDistanceToTarget(void)
{
    float target_x;
    float target_y;
    float current_x;
    float current_y;
    float distance;

    taskENTER_CRITICAL();
    target_x = decision_target_x_cm;
    target_y = decision_target_y_cm;
    taskEXIT_CRITICAL();

    Decision_ReadCurrentPose(&current_x, &current_y, NULL);
    distance = hypotf(target_x - current_x,
                      target_y - current_y);

    return distance;
}

void Decision_GetChassisTarget(Chassis_Pos_t *target)
{
    if (target == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    *target = Chassis_Move.Chassis_Target_Pos;
    taskEXIT_CRITICAL();
}

const char *Decision_GetStateName(DecisionState_t state)
{
    switch (state)
    {
        case DECISION_STATE_OFFLINE:
            return "OFFLINE";
        case DECISION_STATE_SCAN_TARGET:
            return "SCAN_TARGET";
        case DECISION_STATE_GO_TO_TARGET:
            return "GO_TO_TARGET";
        case DECISION_STATE_PUSH_TARGET:
            return "PUSH_TARGET";
        case DECISION_STATE_COMPLETE_TARGET:
            return "COMPLETE_TARGET";
        default:
            return "UNKNOWN";
    }
}

void Decision_Update(void)
{
    uint32_t now_tick = xTaskGetTickCount();
    uint32_t update_elapsed_ticks;
    uint32_t state_elapsed_ms;
    float dt_s;
    DecisionState_t state;
    float target_x;
    float target_y;
    float target_yaw;
    uint8_t target_valid;
    float current_x_cm;
    float current_y_cm;
    float current_yaw_rad;

    update_elapsed_ticks = now_tick - decision_last_update_tick;
    decision_last_update_tick = now_tick;
    dt_s = (float)update_elapsed_ticks * 1000.0f /
           (float)configTICK_RATE_HZ * 0.001f;

    if ((dt_s <= 0.0f) || (dt_s > 0.10f))
    {
        dt_s = DECISION_DEFAULT_PERIOD_S;
    }

    if (Decision_UpperComputerOnline() == 0U)
    {
        DecisionState_t current_state = Decision_GetState();

        if (current_state != DECISION_STATE_OFFLINE)
        {
            if (current_state == DECISION_STATE_COMPLETE_TARGET)
            {
                decision_state_before_offline =
                    DECISION_STATE_COMPLETE_TARGET;
            }
            else
            {
                decision_state_before_offline =
                    DECISION_STATE_SCAN_TARGET;
            }

            Decision_EnterState(DECISION_STATE_OFFLINE, now_tick);
        }

        Decision_WriteCurrentAsTarget();
        return;
    }

    taskENTER_CRITICAL();
    state = decision_state;
    state_elapsed_ms =
        (uint32_t)(now_tick - decision_state_enter_tick);
    target_x = decision_target_x_cm;
    target_y = decision_target_y_cm;
    target_yaw = decision_target_yaw_rad;
    target_valid = decision_target_valid;
    taskEXIT_CRITICAL();

    state_elapsed_ms *= (1000U / configTICK_RATE_HZ);

    if (state == DECISION_STATE_OFFLINE)
    {
        if (decision_state_before_offline ==
            DECISION_STATE_COMPLETE_TARGET)
        {
            Decision_EnterState(
                DECISION_STATE_COMPLETE_TARGET,
                now_tick);
            state = DECISION_STATE_COMPLETE_TARGET;
        }
        else
        {
            Decision_EnterState(DECISION_STATE_SCAN_TARGET, now_tick);
            state = DECISION_STATE_SCAN_TARGET;
        }

        state_elapsed_ms = 0U;
    }

    if (((state == DECISION_STATE_SCAN_TARGET) ||
         (state == DECISION_STATE_COMPLETE_TARGET)) &&
        (target_valid != 0U))
    {
        Decision_EnterState(DECISION_STATE_GO_TO_TARGET, now_tick);
        state = DECISION_STATE_GO_TO_TARGET;
        state_elapsed_ms = 0U;
    }

    if ((state == DECISION_STATE_GO_TO_TARGET) &&
        (target_valid == 0U))
    {
        Decision_EnterState(DECISION_STATE_SCAN_TARGET, now_tick);
        state = DECISION_STATE_SCAN_TARGET;
        state_elapsed_ms = 0U;
    }

    Decision_ReadCurrentPose(&current_x_cm,
                             &current_y_cm,
                             &current_yaw_rad);

    switch (state)
    {
        case DECISION_STATE_SCAN_TARGET:
        {
            uint32_t scan_phase;
            float scan_direction;

            scan_phase = state_elapsed_ms / DECISION_SCAN_REVERSE_MS;

            if ((scan_phase & 1U) == 0U)
            {
                scan_direction = 1.0f;
            }
            else
            {
                scan_direction = -1.0f;
            }

            decision_scan_yaw_rad = Decision_WrapPi(
                decision_scan_yaw_rad +
                scan_direction *
                DECISION_SCAN_YAW_RATE_RAD_S * dt_s);

            /*
             * 扫描时目标 X/Y 跟随当前位置，只持续改变目标 Yaw，
             * 因而底盘执行的是原地旋转搜索。
             */
            Decision_WriteTargetPose(current_x_cm,
                                     current_y_cm,
                                     decision_scan_yaw_rad);
            break;
        }

        case DECISION_STATE_GO_TO_TARGET:
        {
            float yaw_error;
            float distance;

            Decision_WriteTargetPose(target_x, target_y, target_yaw);

            distance = hypotf(target_x - current_x_cm,
                              target_y - current_y_cm);
            yaw_error = Decision_WrapPi(target_yaw - current_yaw_rad);

            if ((distance <= DECISION_ARRIVE_DISTANCE_CM) &&
                (fabsf(yaw_error) <= DECISION_ARRIVE_YAW_RAD))
            {
                Decision_EnterState(DECISION_STATE_PUSH_TARGET, now_tick);
                Decision_WriteTargetPose(decision_push_target_x_cm,
                                         decision_push_target_y_cm,
                                         decision_push_yaw_rad);
            }

            break;
        }

        case DECISION_STATE_PUSH_TARGET:
        {
            float push_distance;

            Decision_WriteTargetPose(decision_push_target_x_cm,
                                     decision_push_target_y_cm,
                                     decision_push_yaw_rad);

            push_distance = hypotf(
                decision_push_target_x_cm - current_x_cm,
                decision_push_target_y_cm - current_y_cm);

            if ((push_distance <= DECISION_PUSH_ARRIVE_CM) ||
                (state_elapsed_ms >= DECISION_PUSH_TIME_MS))
            {
                Decision_ClearTarget();
                Decision_EnterState(
                    DECISION_STATE_COMPLETE_TARGET,
                    now_tick);
                Decision_WriteCurrentAsTarget();
            }

            break;
        }

        case DECISION_STATE_COMPLETE_TARGET:
        {
            if ((decision_complete_reported == 0U) &&
                ((decision_last_report_tick == 0U) ||
                 ((uint32_t)(now_tick - decision_last_report_tick) >=
                  pdMS_TO_TICKS(DECISION_FEEDBACK_RETRY_MS))))
            {
                decision_last_report_tick = now_tick;

                if (Referee_SendFeedback(current_x_cm,
                                         current_y_cm,
                                         current_yaw_rad) != 0U)
                {
                    decision_complete_reported = 1U;
                }
            }

            Decision_WriteCurrentAsTarget();
            break;
        }

        case DECISION_STATE_OFFLINE:
        default:
        {
            Decision_WriteCurrentAsTarget();
            break;
        }
    }
}
