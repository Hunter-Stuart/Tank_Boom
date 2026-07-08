#ifndef CARTESIAN_INTERPOLATION_H
#define CARTESIAN_INTERPOLATION_H

#include "master_processing.h" // 复用你定义好的 Vec3_t 和 Quat_t

// 单轴三阶状态空间滤波器（位置平滑核心）
typedef struct {
    float x; // 滤波后位置
    float v; // 滤波后速度
    float a; // 滤波后加速度
} AxisState_t;

typedef struct {
    AxisState_t axis[3]; // X, Y, Z 轴
    float omega_n;       // 跟踪器截止角频率 (rad/s), 推荐范围: 40.0f ~ 80.0f
    float dt;            // 控制周期 (秒), e.g., 0.001f (1kHz) 或 0.005f (200Hz)
} Position_Scurve_Tracker_t;

// 四元数 SLERP 状态跟踪器（姿态平滑上下文）
typedef struct {
    Quat_t q_current;    // 当前插值输出的姿态
    Quat_t q_target;     // 当前持有的 50Hz 目标姿态
    float slerp_alpha;   // 姿态随动平滑因子 (相当于低通滤波系数, 0.0f ~ 1.0f)
} Orientation_Slerp_Tracker_t;

// 统一插补器上下文
typedef struct {
    Position_Scurve_Tracker_t pos_tracker;
    Orientation_Slerp_Tracker_t ori_tracker;
    char is_initialized;
} Cartesian_Interpolator_t;

// API 声明
void Cartesian_Interpolator_Init(Cartesian_Interpolator_t *interp, 
                                 float ctrl_dt, 
                                 float pos_omega, 
                                 float ori_alpha,
                                 const Vec3_t *init_p, 
                                 const Quat_t *init_q);

void Cartesian_Interpolate_Tick(Cartesian_Interpolator_t *interp,
                                const Vec3_t *raw_target_p,
                                const Quat_t *raw_target_q,
                                Vec3_t *out_p,
                                Quat_t *out_q);

#endif // CARTESIAN_INTERPOLATION_H