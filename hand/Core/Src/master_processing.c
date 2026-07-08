#include "master_processing.h"

// 四元数归一化 (保持高效)
static inline void Quaternion_Normalize(Quat_t *q) {
    float norm = sqrtf(q->w * q->w + q->x * q->x + q->y * q->y + q->z * q->z);
    if (norm > 1e-6f) {
        float inv_norm = 1.0f / norm;
        q->w *= inv_norm;
        q->x *= inv_norm;
        q->y *= inv_norm;
        q->z *= inv_norm;
    } else {
        q->w = 1.0f; q->x = 0.0f; q->y = 0.0f; q->z = 0.0f;
    }
}

// 标准单位四元数乘法 (qo = qa x qb)
static inline void Quaternion_Multiply(const Quat_t *qa, const Quat_t *qb, Quat_t *qo) {
    float w = qa->w * qb->w - qa->x * qb->x - qa->y * qb->y - qa->z * qb->z;
    float x = qa->w * qb->x + qa->x * qb->w + qa->y * qb->z - qa->z * qb->y;
    float y = qa->w * qb->y - qa->x * qb->z + qa->y * qb->w + qa->z * qb->x;
    float z = qa->w * qb->z + qa->x * qb->y - qa->y * qb->x + qa->z * qb->w;
    
    qo->w = w; qo->x = x; qo->y = y; qo->z = z;
}

// IIR 滤波核心计算
static inline float IIR_Update(IIR_Filter_t *f, float input) {
    float output = f->b0 * input + f->b1 * f->x1 + f->b2 * f->x2 - f->a1 * f->y1 - f->a2 * f->y2;
    f->x2 = f->x1;
    f->x1 = input;
    f->y2 = f->y1;
    f->y1 = output;
    return output;
}

/**
 * @brief 初始化滤波器系数 (修复 const 属性丢失警告)
 */
void Master_Processor_Init(Master_Proc_Context_t *ctx, const Vec3_t *init_p, const Quat_t *init_q) {
    float b[3] = {0.06745527f, 0.13491055f, 0.06745527f};
    float a[2] = {-1.14298050f, 0.41280160f};

    // 使用 const float* 承接，完美解决严苛编译选项下的报错
    const float *p_arr = (const float*)init_p;
    const float *q_arr = (const float*)init_q;

    for(int i = 0; i < 3; i++) {
        ctx->filter_pos[i].b0 = b[0]; ctx->filter_pos[i].b1 = b[1]; ctx->filter_pos[i].b2 = b[2];
        ctx->filter_pos[i].a1 = a[0]; ctx->filter_pos[i].a2 = a[1];
        ctx->filter_pos[i].x1 = ctx->filter_pos[i].x2 = p_arr[i];
        ctx->filter_pos[i].y1 = ctx->filter_pos[i].y2 = p_arr[i];
    }
    
    for(int i = 0; i < 4; i++) {
        ctx->filter_ori[i].b0 = b[0]; ctx->filter_ori[i].b1 = b[1]; ctx->filter_ori[i].b2 = b[2];
        ctx->filter_ori[i].a1 = a[0]; ctx->filter_ori[i].a2 = a[1];
        ctx->filter_ori[i].x1 = ctx->filter_ori[i].x2 = q_arr[i];
        ctx->filter_ori[i].y1 = ctx->filter_ori[i].y2 = q_arr[i];
    }

    ctx->last_filtered_pos = *init_p;
    ctx->last_filtered_ori = *init_q;
    ctx->is_initialized = 1;
}

/**
 * @brief 主端数据预处理与映射核心函数 (全面修复 NaN 风险并深度优化算力)
 */
void Master_Data_Process(Master_Proc_Context_t *ctx, 
                         const Mapping_Config_t *config,
                         const Vec3_t *raw_p, 
                         const Quat_t *raw_q,
                         Vec3_t *out_p, 
                         Quat_t *out_q) 
{
    if (!ctx->is_initialized) {
        Master_Processor_Init(ctx, raw_p, raw_q);
    }

    // ----------------------------------------------------
    // Step 1: 位置死区处理 (引入 1e-6f 防御线，彻底消灭 NaN)
    // ----------------------------------------------------
    Vec3_t delta_p;
    delta_p.x = raw_p->x - ctx->last_filtered_pos.x;
    delta_p.y = raw_p->y - ctx->last_filtered_pos.y;
    delta_p.z = raw_p->z - ctx->last_filtered_pos.z;

    float dist = sqrtf(delta_p.x * delta_p.x + delta_p.y * delta_p.y + delta_p.z * delta_p.z);
    Vec3_t deadzoned_p;

    // 关键修正：如果距离小于死区，或者极其接近于 0 (防止分母为0)
    if (dist <= config->pos_deadzone || dist < 1e-6f) {
        deadzoned_p = ctx->last_filtered_pos;
    } else {
        float k = (dist - config->pos_deadzone) / dist;
        deadzoned_p.x = ctx->last_filtered_pos.x + delta_p.x * k;
        deadzoned_p.y = ctx->last_filtered_pos.y + delta_p.y * k;
        deadzoned_p.z = ctx->last_filtered_pos.z + delta_p.z * k;
    }

    // ----------------------------------------------------
    // Step 2: 二阶巴特沃斯低通滤波
    // ----------------------------------------------------
    Vec3_t filtered_p;
    filtered_p.x = IIR_Update(&ctx->filter_pos[0], deadzoned_p.x);
    filtered_p.y = IIR_Update(&ctx->filter_pos[1], deadzoned_p.y);
    filtered_p.z = IIR_Update(&ctx->filter_pos[2], deadzoned_p.z);
    ctx->last_filtered_pos = filtered_p; 

    Quat_t filtered_q;
    filtered_q.w = IIR_Update(&ctx->filter_ori[0], raw_q->w);
    filtered_q.x = IIR_Update(&ctx->filter_ori[1], raw_q->x);
    filtered_q.y = IIR_Update(&ctx->filter_ori[2], raw_q->y);
    filtered_q.z = IIR_Update(&ctx->filter_ori[3], raw_q->z);
    
    // 关键优化：删除此处的中间归一化，释放开方算力瓶颈

    // ----------------------------------------------------
    // Step 3: 空间映射与最终归一化
    // ----------------------------------------------------
    float scaled_x = filtered_p.x * config->scale;
    float scaled_y = filtered_p.y * config->scale;
    float scaled_z = filtered_p.z * config->scale;

    out_p->x = config->rot_matrix[0] * scaled_x + config->rot_matrix[1] * scaled_y + config->rot_matrix[2] * scaled_z + config->t_offset.x;
    out_p->y = config->rot_matrix[3] * scaled_x + config->rot_matrix[4] * scaled_y + config->rot_matrix[5] * scaled_z + config->t_offset.y;
    out_p->z = config->rot_matrix[6] * scaled_x + config->rot_matrix[7] * scaled_y + config->rot_matrix[8] * scaled_z + config->t_offset.z;

    // 姿态变换与最终统一归一化
    Quaternion_Multiply(&config->q_align, &filtered_q, out_q);
    Quaternion_Normalize(out_q); 
}