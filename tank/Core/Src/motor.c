#include "motor.h"
#include "stm32h7xx.h"
#include "stm32h7xx_hal_gpio.h"

/**
 * @brief  初始化所有电机的PWM输出
 */
void Motor_Init(void)
{
    // 启动4个电机的PWM通道
    HAL_TIM_PWM_Start(&M1_PWM_TIM, M1_PWM_CH);
    HAL_TIM_PWM_Start(&M2_PWM_TIM, M2_PWM_CH);
    HAL_TIM_PWM_Start(&M3_PWM_TIM, M3_PWM_CH);
    HAL_TIM_PWM_Start(&M4_PWM_TIM, M4_PWM_CH);
	//HAL_GPIO_WritePin(M12_STBY_PORT, M12_STBY_PIN, SET);
	//HAL_GPIO_WritePin(M34_STBY_PORT, M34_STBY_PIN, SET);
}

/**
 * @brief  设置单路电机的方向与速度内部函数
 */
static void Set_Motor_State(GPIO_TypeDef *port1, uint16_t pin1, 
                            GPIO_TypeDef *port2, uint16_t pin2, 
                            TIM_HandleTypeDef *htim, uint32_t channel, 
                            MotorDirection Mode, float speed)
{
    uint32_t pulse = 0;
    
    // 100为电机最大转速，此if判断保证速度的合理性
    if (speed >= 0 && speed <= 100) {
        pulse = (uint32_t)speed;
    } else if (speed > 100) {
        // 超出最大转速时限制在最高速
        pulse = 100;
    }else if (speed<0) {
		pulse = 0;	
	}
    
    // 设置方向
    if (Mode == FORWARD) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_SET);
    } else if (Mode == BACKWARD) {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_SET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
    } else if (Mode == BRAKE) {
    HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_SET);
    pulse = 100; 
    }else {
        HAL_GPIO_WritePin(port1, pin1, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(port2, pin2, GPIO_PIN_RESET);
        pulse = 0; // 停止时PWM拉低
    }
    // 设置PWM速度寄存器
    __HAL_TIM_SET_COMPARE(htim, channel, pulse);
}

/**
 * @brief  控制单个电机
 * @param  motor_id: 电机编号 (1-4)
 * @param  Mode: FORWARD, BACKWARD, STOP
 * @param  speed: float类型速度值 (0 ~ 100)
 */
void Motor_SetSpeed(uint8_t motor_id, MotorDirection Mode, float speed)
{
    // 根据电机ID配置引脚和PWM
    switch (motor_id) {
        case 1:
            Set_Motor_State(M1_IN1_PORT, M1_IN1_PIN, M1_IN2_PORT, M1_IN2_PIN, 
                            &M1_PWM_TIM, M1_PWM_CH, Mode, speed);
            break;
        case 2:
            Set_Motor_State(M2_IN1_PORT, M2_IN1_PIN, M2_IN2_PORT, M2_IN2_PIN, 
                            &M2_PWM_TIM, M2_PWM_CH, Mode, speed);
            break;
        case 3:
            Set_Motor_State(M3_IN1_PORT, M3_IN1_PIN, M3_IN2_PORT, M3_IN2_PIN, 
                            &M3_PWM_TIM, M3_PWM_CH, Mode, speed);
            break;
        case 4:
            Set_Motor_State(M4_IN1_PORT, M4_IN1_PIN, M4_IN2_PORT, M4_IN2_PIN, 
                            &M4_PWM_TIM, M4_PWM_CH, Mode, speed);
            break;
        default:
            break;
    }
}

void Motor_Control(MotorDirection Mode,float speed)
{
    switch (Mode) {
        case FORWARD:
            Motor_SetSpeed(1, FORWARD, speed);
            Motor_SetSpeed(2, FORWARD, speed);
            Motor_SetSpeed(3, FORWARD, speed);
            Motor_SetSpeed(4, FORWARD, speed);
            break;
        case BACKWARD:
            Motor_SetSpeed(1, BACKWARD, speed);
            Motor_SetSpeed(2, BACKWARD, speed);
            Motor_SetSpeed(3, BACKWARD, speed);
            Motor_SetSpeed(4, BACKWARD, speed);
            break;
        case STOP:
            Motor_SetSpeed(1, STOP, 0);
            Motor_SetSpeed(2, STOP, 0);
            Motor_SetSpeed(3, STOP, 0);
            Motor_SetSpeed(4, STOP, 0);
            break;
        case BRAKE:
            Motor_SetSpeed(1, BRAKE, 100);
            Motor_SetSpeed(2, BRAKE, 100);
            Motor_SetSpeed(3, BRAKE, 100);
            Motor_SetSpeed(4, BRAKE, 100);
            break;
        case LEFT:
            Motor_SetSpeed(1, BACKWARD, speed);
            Motor_SetSpeed(2, BACKWARD, speed);
            Motor_SetSpeed(3, FORWARD, speed);
            Motor_SetSpeed(4, FORWARD, speed);
            break;
        case RIGHT:
            Motor_SetSpeed(1, FORWARD, speed);
            Motor_SetSpeed(2, FORWARD, speed);
            Motor_SetSpeed(3, BACKWARD, speed);
            Motor_SetSpeed(4, BACKWARD, speed);
            break;
        default:
            break;
    }
}
