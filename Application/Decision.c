#include "Decision.h"
#include "IMU.h"
#include "detect_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include <math.h>

#define DECISION_PI                     3.14159265358979323846f
#define DECISION_COMM_TIMEOUT_MS        1000U

#define DECISION_SCAN_YAW_RATE_RAD_S    0.35f
#define DECISION_SCAN_REVERSE_MS        3000U

#define DECISION_GO_KP_XY               0.90f
#define DECISION_GO_KD_XY               0.18f
#define DECISION_GO_KP_YAW              1.60f
#define DECISION_GO_KD_YAW              0.08f
#define DECISION_GO_MAX_SPEED_MPS       0.35f
#define DECISION_GO_MAX_YAW_RATE_RAD_S  1.20f

#define DECISION_ARRIVE_DISTANCE_M      0.040f
#define DECISION_ARRIVE_YAW_RAD         (5.0f * DECISION_PI / 180.0f)

#define DECISION_PUSH_SPEED_MPS         0.20f
#define DECISION_PUSH_KP_YAW            1.00f
#define DECISION_PUSH_KD_YAW            0.05f
#define DECISION_PUSH_TIME_MS           1500U

static volatile DecisionState_t decision_state = DECISION_STATE_OFFLINE;
static uint32_t decision_state_enter_tick = 0U;

static volatile float decision_target_x_m = 0.0f;
static volatile float decision_target_y_m = 0.0f;
static volatile float decision_target_yaw_rad = 0.0f;
static volatile uint8_t decision_target_valid = 0U;

static volatile float decision_cmd_vx = 0.0f;
static volatile float decision_cmd_vy = 0.0f;
static volatile float decision_cmd_vz = 0.0f;

static float decision_push_yaw_rad = 0.0f;
/*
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

static float Decision_Clamp(float value, float limit)
{
    if (value > limit)
    {
        return limit;
    }

    if (value < -limit)
    {
        return -limit;
    }

    return value;
}

static void Decision_SetCommand(float vx, float vy, float vz)
{
    taskENTER_CRITICAL();
    decision_cmd_vx = vx;
    decision_cmd_vy = vy;
    decision_cmd_vz = vz;
    taskEXIT_CRITICAL();
}

static void Decision_Stop(void)
{
    Decision_SetCommand(0.0f, 0.0f, 0.0f);
}

static void Decision_EnterState(DecisionState_t new_state, uint32_t now_tick)
{
    taskENTER_CRITICAL();
    if (new_state == DECISION_STATE_PUSH_TARGET)
    {
        decision_push_yaw_rad = planar_motion.yaw_rad;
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

    *//*
     * 当前工程没有统一创建 detect_task，因此这里直接使用 REFEREE_TOE
     * 的接收时间做超时判断，不能只依赖 toe_is_error()。
     *//*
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

    decision_target_x_m = 0.0f;
    decision_target_y_m = 0.0f;
    decision_target_yaw_rad = 0.0f;
    decision_target_valid = 0U;
    decision_push_yaw_rad = 0.0f;

    decision_state = DECISION_STATE_OFFLINE;
    decision_state_enter_tick = now_tick;

    Decision_Stop();
}

uint8_t Decision_SetTarget(float world_x_m,
                           float world_y_m,
                           float world_yaw_rad)
{
    if ((isfinite(world_x_m) == 0) ||
        (isfinite(world_y_m) == 0) ||
        (isfinite(world_yaw_rad) == 0))
    {
        return 0U;
    }

    taskENTER_CRITICAL();
    decision_target_x_m = world_x_m;
    decision_target_y_m = world_y_m;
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
    Decision_Stop();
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
    float distance;

    taskENTER_CRITICAL();
    target_x = decision_target_x_m;
    target_y = decision_target_y_m;
    taskEXIT_CRITICAL();

    distance = hypotf(target_x - planar_motion.x_m,
                      target_y - planar_motion.y_m);

    return distance;
}

void Decision_GetChassisCommand(Chassis_Speed_t *speed)
{
    if (speed == NULL)
    {
        return;
    }

    taskENTER_CRITICAL();
    speed->vx = decision_cmd_vx;
    speed->vy = decision_cmd_vy;
    speed->vz = decision_cmd_vz;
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
        default:
            return "UNKNOWN";
    }
}

void Decision_Update(void)
{
    uint32_t now_tick = xTaskGetTickCount();
    uint32_t state_elapsed_ms;
    DecisionState_t state;
    Chassis_Speed_t command;

    float target_x;
    float target_y;
    float target_yaw;
    uint8_t target_valid;

    command.vx = 0.0f;
    command.vy = 0.0f;
    command.vz = 0.0f;

    if (Decision_UpperComputerOnline() == 0U)
    {
        if (Decision_GetState() != DECISION_STATE_OFFLINE)
        {
            Decision_EnterState(DECISION_STATE_OFFLINE, now_tick);
        }

        Decision_Stop();
        return;
    }

    taskENTER_CRITICAL();
    state = decision_state;
    state_elapsed_ms =
        (uint32_t)(now_tick - decision_state_enter_tick);
    target_x = decision_target_x_m;
    target_y = decision_target_y_m;
    target_yaw = decision_target_yaw_rad;
    target_valid = decision_target_valid;
    taskEXIT_CRITICAL();

    state_elapsed_ms *= (1000U / configTICK_RATE_HZ);

    if (state == DECISION_STATE_OFFLINE)
    {
        Decision_EnterState(DECISION_STATE_SCAN_TARGET, now_tick);
        state = DECISION_STATE_SCAN_TARGET;
        state_elapsed_ms = 0U;
    }

    if ((state == DECISION_STATE_SCAN_TARGET) &&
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

    switch (state)
    {
        case DECISION_STATE_SCAN_TARGET:
        {
            uint32_t scan_phase;

            scan_phase = state_elapsed_ms / DECISION_SCAN_REVERSE_MS;

            if ((scan_phase & 1U) == 0U)
            {
                command.vz = DECISION_SCAN_YAW_RATE_RAD_S;
            }
            else
            {
                command.vz = -DECISION_SCAN_YAW_RATE_RAD_S;
            }

            break;
        }

        case DECISION_STATE_GO_TO_TARGET:
        {
            float dx_world;
            float dy_world;
            float dx_body;
            float dy_body;
            float yaw_error;
            float current_yaw;
            float cos_yaw;
            float sin_yaw;
            float current_vx_body;
            float current_vy_body;
            float speed_norm;
            float distance;

            dx_world = target_x - planar_motion.x_m;
            dy_world = target_y - planar_motion.y_m;
            distance = hypotf(dx_world, dy_world);

            current_yaw = planar_motion.yaw_rad;
            cos_yaw = cosf(current_yaw);
            sin_yaw = sinf(current_yaw);

            dx_body =  cos_yaw * dx_world + sin_yaw * dy_world;
            dy_body = -sin_yaw * dx_world + cos_yaw * dy_world;

            current_vx_body =
                cos_yaw * planar_motion.vx_mps +
                sin_yaw * planar_motion.vy_mps;

            current_vy_body =
                -sin_yaw * planar_motion.vx_mps +
                cos_yaw * planar_motion.vy_mps;

            command.vx =
                DECISION_GO_KP_XY * dx_body -
                DECISION_GO_KD_XY * current_vx_body;

            command.vy =
                DECISION_GO_KP_XY * dy_body -
                DECISION_GO_KD_XY * current_vy_body;

            speed_norm = hypotf(command.vx, command.vy);

            if (speed_norm > DECISION_GO_MAX_SPEED_MPS)
            {
                float scale =
                    DECISION_GO_MAX_SPEED_MPS / speed_norm;

                command.vx *= scale;
                command.vy *= scale;
            }

            yaw_error = Decision_WrapPi(
                target_yaw - planar_motion.yaw_rad);

            command.vz = Decision_Clamp(
                DECISION_GO_KP_YAW * yaw_error -
                DECISION_GO_KD_YAW *
                    planar_motion.last_yaw_rate_rad_s,
                DECISION_GO_MAX_YAW_RATE_RAD_S);

            if ((distance <= DECISION_ARRIVE_DISTANCE_M) &&
                (fabsf(yaw_error) <= DECISION_ARRIVE_YAW_RAD))
            {
                Decision_EnterState(DECISION_STATE_PUSH_TARGET, now_tick);
                command.vx = 0.0f;
                command.vy = 0.0f;
                command.vz = 0.0f;
            }

            break;
        }

        case DECISION_STATE_PUSH_TARGET:
        {
            float yaw_error;

            if (state_elapsed_ms >= DECISION_PUSH_TIME_MS)
            {
                Decision_ClearTarget();
                Decision_EnterState(DECISION_STATE_SCAN_TARGET, now_tick);

                command.vx = 0.0f;
                command.vy = 0.0f;
                command.vz = 0.0f;
                break;
            }

            yaw_error = Decision_WrapPi(
                decision_push_yaw_rad - planar_motion.yaw_rad);

            command.vx = DECISION_PUSH_SPEED_MPS;
            command.vy = 0.0f;
            command.vz = Decision_Clamp(
                DECISION_PUSH_KP_YAW * yaw_error -
                DECISION_PUSH_KD_YAW *
                    planar_motion.last_yaw_rate_rad_s,
                DECISION_GO_MAX_YAW_RATE_RAD_S);

            break;
        }

        case DECISION_STATE_OFFLINE:
        default:
        {
            command.vx = 0.0f;
            command.vy = 0.0f;
            command.vz = 0.0f;
            break;
        }
    }

    Decision_SetCommand(command.vx, command.vy, command.vz);
}
*/