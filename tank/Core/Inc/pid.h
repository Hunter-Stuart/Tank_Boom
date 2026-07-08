#ifndef PID_H_
#define PID_H_

#include <stdint.h>
#include "motor.h"

/**
 * @brief PID控制器结构体
 */
typedef struct {
    float Kp;           // 比例系数
    float Ki;           // 积分系数
    float Kd;           // 微分系数

    float target;       // 目标值
    float actual;       // 实际值

    float err;          // 当前误差
    float err_last;     // 上一次误差
    float err_sum;      // 误差累积（积分项）

    float out;          // PID输出结果
    float out_max;      // 输出上限
    float out_min;      // 输出下限
    
    float integral_limit; // 积分限幅
} PID_TypeDef;

/**
 * @brief PID初始化
 * @param pid PID结构体指针
 * @param p 比例系数
 * @param i 积分系数
 * @param d 微分系数
 * @param out_max 输出上限
 * @param out_min 输出下限
 * @param integral_limit 积分限幅值 (0表示不限幅)
 */
void PID_Init(PID_TypeDef *pid, float p, float i, float d, float out_max, float out_min, float integral_limit);

/**
 * @brief PID计算 (位置式PID)
 * @param pid PID结构体指针
 * @param target 目标速度/位置等
 * @param actual 实际速度/位置等
 * @return PID计算出的输出值
 */
float PID_Calc(PID_TypeDef *pid, float target, float actual);

/**
 * @brief 清除PID历史状态（积分和历史误差）
 * @param pid PID结构体指针
 */
void PID_Clear(PID_TypeDef *pid);

/**
 * @brief 使用PID控制电机运行在设定速度
 * @param motor_id 电机编号 (1-4)
 * @param pid 该电机对应的PID控制器指针
 * @param target_speed 目标速度
 * @param actual_speed 实际速度(一般从编码器读取)
 */
void Motor_SetSpeedByPID(uint8_t motor_id, PID_TypeDef *pid, float target_speed, float actual_speed);

#endif /* PID_H_ */
