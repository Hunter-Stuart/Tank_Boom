/**
 * @file    safety_check.h
 * @brief   确定性WCET机械臂自身碰撞与限位校验引擎
 * @target  STM32H743 (Cortex-M7)
 */

#ifndef SAFETY_CHECK_H
#define SAFETY_CHECK_H

#include "kinematics_v4.h"

#define SAFETY_NUM_CAPSULES    6  /* 对应6个连杆 */
#define SAFETY_COLLISION_PAIRS 6 /* 裁剪后的非相邻有效碰撞检测对数量 */

typedef enum {
    SAFETY_STATUS_OK                 = 0,
    SAFETY_STATUS_ERR_HARD_LIMIT     = 1, /* 触及硬件极限，必须紧急刹车 */
    SAFETY_STATUS_ERR_SOFT_LIMIT     = 2, /* 触及软件极限，降级或截断处理 */
    SAFETY_STATUS_ERR_SELF_COLLISION = 3, /* 检测到自身即将碰撞，阻断输出 */
    SAFETY_STATUS_FATAL_NUMERICAL    = 4  /* 输入包含 NaN/Inf */
} SafetyStatus_t;

/** @brief 空间胶囊体定义 */
typedef struct {
    Vector3f_t ptA;       /* 线段起点A (世界坐标系) */
    Vector3f_t ptB;       /* 线段终点B (世界坐标系) */
    float      radius;    /* 包围半径 */
} Capsule_t;

/** @brief 碰撞过滤对定义 */
typedef struct {
    uint8_t link_idx_1;
    uint8_t link_idx_2;
} CollisionPair_t;

/**
 * @brief 自身安全与碰撞校验主函数
 * @param[in]  q_target  逆解输出的理论目标关节角 (6轴)
 * @param[in]  q_current 当前电机的实际反馈关节角 (用于状态安全恢复)
 * @param[in]  config    硬/软限位配置文件
 * @param[out] q_safe    经过校验/修正后的安全下发关节角
 */
SafetyStatus_t safety_check_execute(const float q_target[IK_NUM_JOINTS],
                                    const float q_current[IK_NUM_JOINTS],
                                    const IK_LimitsConfig_t* config,
                                    float q_safe[IK_NUM_JOINTS]);

#endif /* SAFETY_CHECK_H */