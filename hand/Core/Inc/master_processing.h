#ifndef MASTER_PROCESSING_H
#define MASTER_PROCESSING_H

#include <math.h>

// 四元数结构体
typedef struct {
    float w, x, y, z;
} Quat_t;

// 三维向量结构体
typedef struct {
    float x, y, z;
} Vec3_t;

// 二阶IIR滤波器状态
typedef struct {
    float b0, b1, b2; // 分子系数
    float a1, a2;     // 分母系数
    float x1, x2;     // 历史输入
    float y1, y2;     // 历史输出
} IIR_Filter_t;

// 映射配置参数
typedef struct {
    float scale;         // 空间缩放因子
    float rot_matrix[9]; // 3x3 坐标系旋转矩阵 (行优先)
    Quat_t q_align;      // 姿态对齐四元数
    Vec3_t t_offset;     // 机械臂基座平移偏置
    float pos_deadzone;  // 位置死区阈值 (米)
} Mapping_Config_t;

// 主端数据处理器上下文
typedef struct {
    IIR_Filter_t filter_pos[3]; // X, Y, Z 滤波器
    IIR_Filter_t filter_ori[4]; // W, X, Y, Z 滤波器
    Vec3_t last_filtered_pos;
    Quat_t last_filtered_ori;
    char is_initialized;
} Master_Proc_Context_t;

void Master_Processor_Init(Master_Proc_Context_t *ctx, const Vec3_t *init_p, const Quat_t *init_q);
void Master_Data_Process(Master_Proc_Context_t *ctx, 
                         const Mapping_Config_t *config,
                         const Vec3_t *raw_p, 
                         const Quat_t *raw_q,
                         Vec3_t *out_p, 
                         Quat_t *out_q);
                          
#endif