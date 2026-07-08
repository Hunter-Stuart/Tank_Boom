#include "pid.h"

/**
 * @brief PID初始化
 */
void PID_Init(PID_TypeDef *pid, float p, float i, float d, float out_max, float out_min, float integral_limit)
{
    if (pid == NULL) return;
    
    pid->Kp = p;
    pid->Ki = i;
    pid->Kd = d;
    
    pid->target = 0.0f;
    pid->actual = 0.0f;
    
    pid->err = 0.0f;
    pid->err_last = 0.0f;
    pid->err_sum = 0.0f;
    
    pid->out = 0.0f;
    pid->out_max = out_max;
    pid->out_min = out_min;
    pid->integral_limit = integral_limit;
}

/**
 * @brief PID计算 (位置式PID)
 */
float PID_Calc(PID_TypeDef *pid, float target, float actual)
{
    if (pid == NULL) return 0.0f;

    pid->target = target;
    pid->actual = actual;
    pid->err = pid->target - pid->actual;

    // 积分项累加
    pid->err_sum += pid->err;
    
    // 积分限幅
    if (pid->integral_limit != 0.0f) {
        if (pid->err_sum > pid->integral_limit) {
            pid->err_sum = pid->integral_limit;
        } else if (pid->err_sum < -pid->integral_limit) {
            pid->err_sum = -pid->integral_limit;
        }
    }

    // 位置式PID计算
    pid->out = pid->Kp * pid->err + 
               pid->Ki * pid->err_sum + 
               pid->Kd * (pid->err - pid->err_last);

    // 记录上一次误差
    pid->err_last = pid->err;

    // 输出限幅
    if (pid->out > pid->out_max) {
        pid->out = pid->out_max;
    } else if (pid->out < pid->out_min) {
        pid->out = pid->out_min;
    }

    return pid->out;
}

/**
 * @brief 清除PID历史状态
 */
void PID_Clear(PID_TypeDef *pid)
{
    if (pid == NULL) return;
    
    pid->target = 0.0f;
    pid->actual = 0.0f;
    pid->err = 0.0f;
    pid->err_last = 0.0f;
    pid->err_sum = 0.0f;
    pid->out = 0.0f;
}

/**
 * @brief 使用PID控制电机运行在设定速度
 */
void Motor_SetSpeedByPID(uint8_t motor_id, PID_TypeDef *pid, float target_speed, float actual_speed)
{
    if (pid == NULL) return;

    // 计算PID输出
    float out = PID_Calc(pid, target_speed, actual_speed);
    
    MotorDirection dir = FORWARD;
    
    // 确定电机方向和PWM占空比的绝对值
    if (out < 0) {
        dir = BACKWARD;
        out = -out; // 取绝对值，传递给Motor_SetSpeed
    } else if (out == 0) {
        dir = STOP;
    }
    
    // 设定电机状态和速度 (out为0~100)
    Motor_SetSpeed(motor_id, dir, out);
}
