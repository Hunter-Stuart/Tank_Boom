/**
 * @file    joint_space_filter.h
 * @brief   工业级关节空间方向保护限幅滤波器 (Joint_Space_Filter)
 * @target  STM32H743 (Cortex-M7)
 */

#ifndef JOINT_SPACE_FILTER_H
#define JOINT_SPACE_FILTER_H

#include <stdint.h>
#include <stdbool.h>

#define FILTER_NUM_JOINTS   6

typedef enum {
    FILTER_STATUS_OK             = 0,  /**< 完美通过，未触发任何限幅 */
    FILTER_STATUS_UNIFORM_SCALED = 1,  /**< 触发等比例缩放，方向未畸变 */
    FILTER_STATUS_BRAKE_OVERRIDE = 2   /**< 触发强行急刹保护，部分轴脱离方向约束 */
} FilterStatus_t;

/** @brief 关节伺服物理极限配置 */
typedef struct {
    float v_max[FILTER_NUM_JOINTS];  /**< 最大关节速度 [rad/s] */
    float a_max[FILTER_NUM_JOINTS];  /**< 最大关节加速度 [rad/s^2] */
} JointFilterConfig_t;

/**
 * @brief 关节空间二次平滑与方向保护限幅滤波器主执行函数
 * @param[in]  q_target    逆解与安全校验输出的原始目标关节角 (rad)
 * @param[in]  q_prev1     t-1 周期实际发送的关节角 (rad)
 * @param[in]  q_prev2     t-2 周期实际发送的关节角 (rad)
 * @param[in]  dt          控制周期 (秒，例如 0.005f)
 * @param[in]  config      物理极限参数结构体指针
 * @param[out] q_filtered  经过平滑限幅后最终安全的下发关节角 (rad)
 */
FilterStatus_t joint_space_filter_execute(const float q_target[FILTER_NUM_JOINTS],
                                          const float q_prev1[FILTER_NUM_JOINTS],
                                          const float q_prev2[FILTER_NUM_JOINTS],
                                          float dt,
                                          const JointFilterConfig_t* config,
                                          float q_filtered[FILTER_NUM_JOINTS]);

#endif /* JOINT_SPACE_FILTER_H */