/**
 * @file    joint_space_filter.c
 * @brief   确定性 WCET 关节空间双阶段联动限幅滤波器
 */

#include "joint_space_filter.h"
#include <math.h>

#define FILTER_EPSILON   1e-9f

FilterStatus_t joint_space_filter_execute(const float q_target[FILTER_NUM_JOINTS],
                                          const float q_prev1[FILTER_NUM_JOINTS],
                                          const float q_prev2[FILTER_NUM_JOINTS],
                                          float dt,
                                          const JointFilterConfig_t* config,
                                          float q_filtered[FILTER_NUM_JOINTS])
{
    // 防御性编程：IEEE-754 NaN/Inf 乱飞校验 firewall
    union { float f; uint32_t u; } bits;
    for (int i = 0; i < FILTER_NUM_JOINTS; i++) {
        bits.f = q_target[i];
        if ((bits.u & 0x7F800000u) == 0x7F800000u) {
            for (int j = 0; j < FILTER_NUM_JOINTS; j++) q_filtered[j] = q_prev1[j];
            return FILTER_STATUS_BRAKE_OVERRIDE; 
        }
    }

    float dt_inv = 1.0f / dt;
    float dt_sq_inv = dt_inv * dt_inv;
    float dt_sq = dt * dt;
    
    float dq[FILTER_NUM_JOINTS];
    float dq_prev[FILTER_NUM_JOINTS];
    
    float gamma = 1.0f; // 全局等比例缩放因子
    FilterStatus_t status = FILTER_STATUS_OK;

    // ------------------------------------------------------------------------
    // PHASE 1: 扫描全轴，计算满足速度和前向加速度约束的最小全局缩放因子 gamma
    // ------------------------------------------------------------------------
    for (int i = 0; i < FILTER_NUM_JOINTS; i++) {
        dq[i] = q_target[i] - q_prev1[i];
        dq_prev[i] = q_prev1[i] - q_prev2[i];

        float abs_dq = fabsf(dq[i]);
        if (abs_dq < FILTER_EPSILON) continue;

        // 1. 速度极限约束对 gamma 的限制
        float max_dq_v = config->v_max[i] * dt;
        if (abs_dq > max_dq_v) {
            float g_v = max_dq_v / abs_dq;
            if (g_v < gamma) gamma = g_v;
        }

        // 2. 前向加速极限约束对 gamma 的限制 (防止顺着运动方向超加速)
        float max_dq_a_step = config->a_max[i] * dt_sq;
        if (dq[i] > FILTER_EPSILON) {
            // 正向运动：受上限加速限制
            float max_allowed_dq = dq_prev[i] + max_dq_a_step;
            if (dq[i] > max_allowed_dq) {
                float g_a = max_allowed_dq / dq[i];
                if (g_a < gamma) gamma = g_a;
            }
        } else if (dq[i] < -FILTER_EPSILON) {
            // 反向运动：受下限加速限制
            float min_allowed_dq = dq_prev[i] - max_dq_a_step;
            if (dq[i] < min_allowed_dq) {
                float g_a = min_allowed_dq / dq[i];
                if (g_a < gamma) gamma = g_a; 
            }
        }
    }

    // 边界防过冲截断
    if (gamma < 0.0f) gamma = 0.0f;
    if (gamma > 1.0f) gamma = 1.0f;

    if (gamma < 1.0f - FILTER_EPSILON) {
        status = FILTER_STATUS_UNIFORM_SCALED;
    }

    // ------------------------------------------------------------------------
    // PHASE 2: 应用全局等比例缩放，并强制执行独立关节减速防护旁路
    // ------------------------------------------------------------------------
    for (int i = 0; i < FILTER_NUM_JOINTS; i++) {
        // 先应用等比例缩放后的理论安全角度
        q_filtered[i] = q_prev1[i] + gamma * dq[i];

        // 重新计算此处的实际增量与加速度
        float actual_dq = q_filtered[i] - q_prev1[i];
        float actual_accel = (actual_dq - dq_prev[i]) * dt_sq_inv;

        float a_max_limit = config->a_max[i];

        // 检测由于别的轴暴死导致本轴被迫瞬间刹车（减速超限）
        if (actual_accel < -a_max_limit) {
            // 负向加速度超物理极限：强行介入最大正向减速修正
            q_filtered[i] = q_prev1[i] + dq_prev[i] - (a_max_limit * dt_sq);
            status = FILTER_STATUS_BRAKE_OVERRIDE;
        } 
        else if (actual_accel > a_max_limit) {
            // 在反向运动被迫急刹车时可能触发正向加速度超限
            q_filtered[i] = q_prev1[i] + dq_prev[i] + (a_max_limit * dt_sq);
            status = FILTER_STATUS_BRAKE_OVERRIDE;
        }
    }

    return status;
}