/**
 * @file    safety_check.c
 * @brief   O(1) 确定性执行时间的解析几何碰撞碰撞检查算法
 */

#include "safety_check.h"
#include <math.h>

/** @internal 分母绝对值极小值保护（防除零） */
#define SAFETY_DIV_EPS   1e-7f

/* ============================================================================
 * SECTION 1: 静态配置数据 (ROM-able)
 * ============================================================================ */

/** 胶囊体在各个连杆局部坐标系下的固定几何参数(根据URDF包络线离线计算) 
 * 假设起点为父关节位置，终点为子关节位置，半径覆盖结构件最大外包络 */
static const float CAPSULE_LOCAL_R[SAFETY_NUM_CAPSULES] = {
    0.08f, /* Link 1 轴心基座包络 */
    0.07f, /* Link 2 大臂包络 */
    0.06f, /* Link 3 小臂包络 */
    0.05f, /* Link 4 手腕1包络 */
    0.05f, /* Link 5 手腕2包络 */
    0.04f  /* Link 6 末端执行器/工具包络 */
};

/** 裁剪后的静态碰撞检测矩阵：剔除相邻连杆，只留下有潜在碰撞可能的拓扑对 */
static const CollisionPair_t FILTERED_COLLISION_PAIRS[SAFETY_COLLISION_PAIRS] = {
    {0, 3}, {0, 4}, {0, 5}, /* 基座 vs 手腕群 */
    {1, 4}, {1, 5},         /* 大臂 vs 远端手腕 */
    {2, 5},                 /* 小臂 vs 工具末端 */
    /* 可根据机械臂实际物理极限在此处增删检测对，WCET完全线性可控 */
};

/* ============================================================================
 * SECTION 2: DTCM 加速工作缓冲区
 * ============================================================================ */
static Capsule_t s_capsules[SAFETY_NUM_CAPSULES] 
    IK_SECTION(".dtcm_ram") IK_ALIGNED(32);

/* ============================================================================
 * SECTION 3: O(1) 解析几何核心：线段间最短距离平方
 * ============================================================================ */
static float segment_distance_sq(const Vector3f_t* A1, const Vector3f_t* B1,
                                 const Vector3f_t* A2, const Vector3f_t* B2)
{
    // u = B1 - A1, v = B2 - A2, w0 = A1 - A2
    float ux = B1->x - A1->x, uy = B1->y - A1->y, uz = B1->z - A1->z;
    float vx = B2->x - A2->x, vy = B2->y - A2->y, vz = B2->z - A2->z;
    float wx = A1->x - A2->x, wy = A1->y - A2->y, wz = A1->z - A2->z;

    float a = ux*ux + uy*uy + uz*uz; // |u|^2
    float b = ux*vx + uy*vy + uz*vz; // u . v
    float c = vx*vx + vy*vy + vz*vz; // |v|^2
    float d = ux*wx + uy*wy + uz*wz; // u . w0
    float e = vx*wx + vy*wy + vz*wz; // v . w0

    float D = a * c - b * b;
    float sN, sD = D;
    float tN, tD = D;

    /* 检查两条线段是否平行 */
    if (D < SAFETY_DIV_EPS) {
        sN = 0.0f; sD = 1.0f; /* 强行固定 s = 0 */
        tN = e;    tD = c;
    } else {
        sN = (b * e - c * d);
        tN = (a * e - b * d);
        
        /* 区域边界裁剪：将参数 s 锁死在 [0, 1] 区间内 */
        if (sN < 0.0f) {
            sN = 0.0f;
            tN = e; tD = c;
        } else if (sN > sD) {
            sN = sD;
            tN = e + b; tD = c;
        }
    }

    /* 区域边界裁剪：将参数 t 锁死在 [0, 1] 区间内 */
    if (tN < 0.0f) {
        tN = 0.0f;
        if (-d < 0.0f) sN = 0.0f;
        else if (-d > a) sN = sD;
        else { sN = -d; sD = a; }
    } else if (tN > tD) {
        tN = tD;
        if ((-d + b) < 0.0f) sN = 0.0f;
        else if ((-d + b) > a) sN = sD;
        else { sN = (-d + b); sD = a; }
    }

    /* 计算最终的最优参数 s 和 t */
    float s = (fabsf(sN) < SAFETY_DIV_EPS ? 0.0f : sN / sD);
    float t = (fabsf(tN) < SAFETY_DIV_EPS ? 0.0f : tN / tD);
    if (s < 0.0f) s = 0.0f; else if (s > 1.0f) s = 1.0f;
    if (t < 0.0f) t = 0.0f; else if (t > 1.0f) t = 1.0f;

    /* 计算最短距离向量： dV = P(s) - Q(t) */
    float dVx = (A1->x + s * ux) - (A2->x + t * vx);
    float dVy = (A1->y + s * uy) - (A2->y + t * vy);
    float dVz = (A1->z + s * uz) - (A2->z + t * vz);

    return (dVx*dVx + dVy*dVy + dVz*dVz);
}

/* ============================================================================
 * SECTION 4: 依托正解数据更新胶囊体世界空间坐标
 * ============================================================================ */
static void update_capsules_world_positions(const float q[IK_NUM_JOINTS], 
                                            const IK_LimitsConfig_t* config)
{
    /* 借助当前执行帧的临时中间正解数据填充。
     * 为解耦系统，此处进行一次微型FK前向链计算，但仅提取各相邻Link的关节点坐标 */
    float R[9] = {1,0,0, 0,1,0, 0,0,1};
    float t[3] = {0,0,0};
    
    extern const float JOINT_ORIGINS[IK_NUM_JOINTS][3];
    extern const float JOINT_AXES[IK_NUM_JOINTS][3];

    Vector3f_t joints_world[SAFETY_NUM_CAPSULES + 1];

    /* 基座起点原点 */
    joints_world[0].x = 0.0f; joints_world[0].y = 0.0f; joints_world[0].z = 0.0f;

    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        float ox = JOINT_ORIGINS[i][0];
        float oy = JOINT_ORIGINS[i][1];
        float oz = JOINT_ORIGINS[i][2];

        t[0] += R[0] * ox + R[1] * oy + R[2] * oz;
        t[1] += R[3] * ox + R[4] * oy + R[5] * oz;
        t[2] += R[6] * ox + R[7] * oy + R[8] * oz;

        joints_world[i+1].x = t[0];
        joints_world[i+1].y = t[1];
        joints_world[i+1].z = t[2];

        /* 更新后续链的旋转矩阵 (Rodrigues) */
        float theta = q[i];
        float ct = cosf(theta), st = sinf(theta), oc = 1.0f - ct;
        float ax = JOINT_AXES[i][0], ay = JOINT_AXES[i][1], az = JOINT_AXES[i][2];

        float Rj[9];
        Rj[0] = ct + ax * ax * oc;       Rj[1] = ax * ay * oc - az * st; Rj[2] = ax * az * oc + ay * st;
        Rj[3] = ay * ax * oc + az * st; Rj[4] = ct + ay * ay * oc;       Rj[5] = ay * az * oc - ax * st;
        Rj[6] = az * ax * oc - ay * st; Rj[7] = az * ay * oc + ax * st; Rj[8] = ct + az * az * oc;

        float Rn[9];
        Rn[0] = R[0]*Rj[0] + R[1]*Rj[3] + R[2]*Rj[6];
        Rn[1] = R[0]*Rj[1] + R[1]*Rj[4] + R[2]*Rj[7];
        Rn[2] = R[0]*Rj[2] + R[1]*Rj[5] + R[2]*Rj[8];
        Rn[3] = R[3]*Rj[0] + R[4]*Rj[3] + R[5]*Rj[6];
        Rn[4] = R[3]*Rj[1] + R[4]*Rj[4] + R[5]*Rj[7];
        Rn[5] = R[3]*Rj[2] + R[4]*Rj[5] + R[5]*Rj[8];
        Rn[6] = R[6]*Rj[0] + R[7]*Rj[3] + R[8]*Rj[6];
        Rn[7] = R[6]*Rj[1] + R[7]*Rj[4] + R[8]*Rj[7];
        Rn[8] = R[6]*Rj[2] + R[7]*Rj[5] + R[8]*Rj[8];
        for(int k=0; k<9; k++) R[k] = Rn[k];
    }

    /* 将计算出的世界坐标系关节点映射到各个连杆的线段上 */
    for (int i = 0; i < SAFETY_NUM_CAPSULES; i++) {
        s_capsules[i].ptA    = joints_world[i];
        s_capsules[i].ptB    = joints_world[i+1];
        s_capsules[i].radius = CAPSULE_LOCAL_R[i];
    }
}

/* ============================================================================
 * SECTION 5: 安全校验主入口
 * ============================================================================ */
SafetyStatus_t safety_check_execute(const float q_target[IK_NUM_JOINTS],
                                    const float q_current[IK_NUM_JOINTS],
                                    const IK_LimitsConfig_t* config,
                                    float q_safe[IK_NUM_JOINTS])
{
    /* ------------------------------------------------------------------------
     * STEP 1: IEEE-754 乱飞校验防御（防 NaN/Inf 导致的控制死循环）
     * ------------------------------------------------------------------------ */
    union { float f; uint32_t u; } bits;
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        bits.f = q_target[i];
        if ((bits.u & 0x7F800000u) == 0x7F800000u) {
            for(int j=0; j<IK_NUM_JOINTS; j++) q_safe[j] = q_current[j]; // 保持原状不变
            return SAFETY_STATUS_FATAL_NUMERICAL;
        }
    }

    /* ------------------------------------------------------------------------
     * STEP 2: 关节极限边界校验
     * ------------------------------------------------------------------------ */
    SafetyStatus_t limit_status = SAFETY_STATUS_OK;
    for (int i = 0; i < IK_NUM_JOINTS; i++) {
        /* 硬件超限检查：由于系统处于VR随动，一旦发生严重硬件超限，不能进行平滑截断，必须触发停机状态 */
        if (q_target[i] < config->lower_limits[i] || q_target[i] > config->upper_limits[i]) {
            for(int j=0; j<IK_NUM_JOINTS; j++) q_safe[j] = q_current[j];
            return SAFETY_STATUS_ERR_HARD_LIMIT;
        }
        /* 软限位截断处理 */
        if (q_target[i] < config->soft_lower_limits[i]) {
            q_safe[i] = config->soft_lower_limits[i];
            limit_status = SAFETY_STATUS_ERR_SOFT_LIMIT;
        } else if (q_target[i] > config->soft_upper_limits[i]) {
            q_safe[i] = config->soft_upper_limits[i];
            limit_status = SAFETY_STATUS_ERR_SOFT_LIMIT;
        } else {
            q_safe[i] = q_target[i];
        }
    }

    /* ------------------------------------------------------------------------
     * STEP 3: 自身碰撞检测
     * ------------------------------------------------------------------------ */
    /* 基于当前的 q_safe 预推演各个连杆在空间中的实际位置 */
    update_capsules_world_positions(q_safe, config);

    /* 遍历高度裁剪后的有效非相邻碰撞表 */
    for (int p = 0; p < SAFETY_COLLISION_PAIRS; p++) {
        uint8_t idx1 = FILTERED_COLLISION_PAIRS[p].link_idx_1;
        uint8_t idx2 = FILTERED_COLLISION_PAIRS[p].link_idx_2;

        const Capsule_t* cap1 = &s_capsules[idx1];
        const Capsule_t* cap2 = &s_capsules[idx2];

        /* 计算两个连杆核心线段之间的最短距离平方 */
        float dist_sq = segment_distance_sq(&cap1->ptA, &cap1->ptB, &cap2->ptA, &cap2->ptB);

        /* 碰撞阈值：两胶囊体半径之和 */
        float min_safe_dist = cap1->radius + cap2->radius;
        
        /* 增加 15mm 工业安全裕度防过冲 */
        min_safe_dist += 0.015f; 

        if (dist_sq < (min_safe_dist * min_safe_dist)) {
            /* 自残预警触发表：强制将输出锁死在上一帧的安全反馈关节角上，阻止危险轨迹下发 */
            for(int j = 0; j < IK_NUM_JOINTS; j++) {
                q_safe[j] = q_current[j];
            }
            return SAFETY_STATUS_ERR_SELF_COLLISION;
        }
    }

    return limit_status; 
}