#include "cartesian_interpolation.h"

/**
 * @brief 初始化插补器状态
 * @param ctrl_dt 底层控制循环周期 (1kHz = 0.001f)
 * @param pos_omega 位置跟踪器响应带宽 (越大随动越快，越小越平滑，推荐 50.0f)
 * @param ori_alpha 姿态流形平滑因子 (每步趋近目标的比例，推荐 0.05f ~ 0.2f)
 */
void Cartesian_Interpolator_Init(Cartesian_Interpolator_t *interp, 
                                 float ctrl_dt, 
                                 float pos_omega, 
                                 float ori_alpha,
                                 const Vec3_t *init_p, 
                                 const Quat_t *init_q) 
{
    if (!interp || !init_p || !init_q) return;

    // 1. 初始化位置三阶跟踪器
    interp->pos_tracker.dt = ctrl_dt;
    interp->pos_tracker.omega_n = pos_omega;
    
    float *p_array = (float*)init_p;
    for (int i = 0; i < 3; i++) {
        interp->pos_tracker.axis[i].x = p_array[i];
        interp->pos_tracker.axis[i].v = 0.0f;
        interp->pos_tracker.axis[i].a = 0.0f;
    }

    // 2. 初始化姿态跟踪器
    interp->ori_tracker.q_current = *init_q;
    interp->ori_tracker.q_target = *init_q;
    interp->ori_tracker.slerp_alpha = ori_alpha;

    interp->is_initialized = 1;
}

/**
 * @brief 高效单精度优化 SLERP 算法
 * @note 包含最短路径选择与小角度 Sinc 守卫
 */
static void Quaternion_Slerp_Fast(const Quat_t *q0, const Quat_t *q1, float t, Quat_t *qr) {
    // 展开并利用 H7 浮点寄存器计算内积
    float cos_theta = q0->w * q1->w + q0->x * q1->x + q0->y * q1->y + q0->z * q1->z;
    
    Quat_t q1_scaled = *q1;
    
    // 守卫 1: 最短路径处理
    if (cos_theta < 0.0f) {
        cos_theta = -cos_theta;
        q1_scaled.w = -q1_scaled.w;
        q1_scaled.x = -q1_scaled.x;
        q1_scaled.y = -q1_scaled.y;
        q1_scaled.z = -q1_scaled.z;
    }

    // 守卫 2: 小角度线性插值（避免除以零且极大地加速计算）
    if (cos_theta > 0.9995f) {
        float s0 = 1.0f - t;
        float s1 = t;
        qr->w = s0 * q0->w + s1 * q1_scaled.w;
        qr->x = s0 * q0->x + s1 * q1_scaled.x;
        qr->y = s0 * q0->y + s1 * q1_scaled.y;
        qr->z = s0 * q0->z + s1 * q1_scaled.z;
        
        // 强行归一化
        float norm = sqrtf(qr->w * qr->w + qr->x * qr->x + qr->y * qr->y + qr->z * qr->z);
        if (norm > 1e-6f) {
            float inv_norm = 1.0f / norm;
            qr->w *= inv_norm; qr->x *= inv_norm; qr->y *= inv_norm; qr->z *= inv_norm;
        }
        return;
    }

    // 标准 SLERP 流程
    float theta = acosf(cos_theta);
    float sin_theta = sinf(theta);
    float inv_sin_theta = 1.0f / sin_theta;

    float s0 = sinf((1.0f - t) * theta) * inv_sin_theta;
    float s1 = sinf(t * theta) * inv_sin_theta;

    qr->w = s0 * q0->w + s1 * q1_scaled.w;
    qr->x = s0 * q0->x + s1 * q1_scaled.x;
    qr->y = s0 * q0->y + s1 * q1_scaled.y;
    qr->z = s0 * q0->z + s1 * q1_scaled.z;
}

/**
 * @brief 笛卡尔空间实时插补核心 Tick 函数 (在 1kHz/200Hz 定时器中断中调用)
 * @param raw_target_p 当前最新的主端位置目标 (50Hz 异步更新)
 * @param raw_target_q 当前最新的主端姿态目标 (50Hz 异步更新)
 */
void Cartesian_Interpolate_Tick(Cartesian_Interpolator_t *interp,
                                const Vec3_t *raw_target_p,
                                const Quat_t *raw_target_q,
                                Vec3_t *out_p,
                                Quat_t *out_q) 
{
    // 兜底保护
    if (!interp->is_initialized) {
        Cartesian_Interpolator_Init(interp, 0.01f, 50.0f, 0.1f, raw_target_p, raw_target_q);
    }

    Position_Scurve_Tracker_t *p_track = &interp->pos_tracker;
    float dt = p_track->dt;
    
    // 预计算三阶滤波系数，减少 H7 FPU 的乘法压力
    float wn = p_track->omega_n;
    float wn2 = wn * wn;
    float wn3 = wn2 * wn;
    
    float c_a = -3.0f * wn;
    float c_v = -3.0f * wn2;
    float c_x = -wn3;

    // ----------------------------------------------------
    // 1. 位置插补: 三阶状态空间实时动态演化 (Jerk-Limited)
    // ----------------------------------------------------
    float *tar_p = (float*)raw_target_p;
    float *out_p_arr = (float*)out_p;

    for (int i = 0; i < 3; i++) {
        AxisState_t *state = &p_track->axis[i];
        
        // 计算当前状态下的三阶系统导数 (加加速度 j = \dot{a})
        // \dot{a} = -3\omega_n a - 3\omega_n^2 v - \omega_n^3 (x - x_target)
        float jerk = c_a * state->a + c_v * state->v + c_x * (state->x - tar_p[i]);
        
        // 高效积分 (采用半隐式欧拉法，保证能量守恒与离散稳定性)
        state->a += jerk * dt;
        state->v += state->a * dt;
        state->x += state->v * dt;
        
        out_p_arr[i] = state->x; // 输出连续、Jerk 连续的目标位置
    }

    // ----------------------------------------------------
    // 2. 姿态插补: 流形一阶 SLERP 动态追踪
    // ----------------------------------------------------
    Orientation_Slerp_Tracker_t *o_track = &interp->ori_tracker;
    
    // 更新异步目标
    o_track->q_target = *raw_target_q;
    
    // 通过将时间步长固定为 alpha，实现 SO(3) 流形上的变步长指数平滑追踪
    // 既消除了 50Hz 突变带来的角加速度冲击，又确保单位四元数的球空间性质
    Quaternion_Slerp_Fast(&o_track->q_current, &o_track->q_target, o_track->slerp_alpha, out_q);
    
    // 迭代当前姿态状态
    o_track->q_current = *out_q;
}