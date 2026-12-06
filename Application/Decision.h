#ifndef __Decision_H
#define __Decision_H

#include "main.h"
#include "Motors.h"

typedef enum
{
    DECISION_STATE_OFFLINE = 0,
    DECISION_STATE_SCAN_TARGET,
    DECISION_STATE_GO_TO_TARGET,
    DECISION_STATE_PUSH_TARGET,
    DECISION_STATE_COMPLETE_TARGET
} DecisionState_t;

void Decision_Init(void);
void Decision_Update(void);

/*
 * 目标位姿直接使用 Chassis_Move.Chassis_Target_Pos 的坐标约定：
 * x/y 单位为 cm，yaw 单位为 rad。
 * 返回 1 表示目标有效，返回 0 表示参数无效。
 */
uint8_t Decision_SetTarget(float world_x_cm,
                           float world_y_cm,
                           float world_yaw_rad);

void Decision_ClearTarget(void);
void Decision_RequestScan(void);

/*
 * 手动请求进入推目标状态。
 * 只有上位机在线且已有有效目标时才会成功。
 */
uint8_t Decision_RequestPush(void);

DecisionState_t Decision_GetState(void);
const char *Decision_GetStateName(DecisionState_t state);
uint8_t Decision_IsUpperComputerOnline(void);
uint8_t Decision_IsTargetValid(void);
float Decision_GetDistanceToTarget(void);

/* 获取状态机当前写入底盘的目标位姿。 */
void Decision_GetChassisTarget(Chassis_Pos_t *target);

#endif
