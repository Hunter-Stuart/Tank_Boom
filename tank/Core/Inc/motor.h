#ifndef MOTOR_H_
#define MOTOR_H_
 
#include "stm32h7xx_hal.h"
#include "main.h"

/* ================== 电机状态 ================== */
typedef enum {
    FORWARD = 0,
    BACKWARD,
    STOP,
    BRAKE,
    LEFT,
    RIGHT
} MotorDirection;

/* ================== 硬件引脚配置 ================== */
// --- TB6612 模块1 (控制电机1、电机2) ---对应左上，右上
//#define M12_STBY_PORT GPIOA
//#define M12_STBY_PIN  GPIO_PIN_8
#define M1_IN1_PORT GPIOC
#define M1_IN1_PIN  GPIO_PIN_4
#define M1_IN2_PORT GPIOC
#define M1_IN2_PIN  GPIO_PIN_5
#define M1_PWM_TIM  htim1
#define M1_PWM_CH   TIM_CHANNEL_1

#define M2_IN1_PORT GPIOB
#define M2_IN1_PIN  GPIO_PIN_1
#define M2_IN2_PORT GPIOB
#define M2_IN2_PIN  GPIO_PIN_0
#define M2_PWM_TIM  htim1
#define M2_PWM_CH   TIM_CHANNEL_2

// --- TB6612 模块2 (控制电机3、电机4) ---对应左下，右下
//#define M34_STBY_PORT GPIOA
//#define M34_STBY_PIN  GPIO_PIN_9
#define M3_IN1_PORT GPIOE
#define M3_IN1_PIN  GPIO_PIN_7
#define M3_IN2_PORT GPIOE
#define M3_IN2_PIN  GPIO_PIN_8
#define M3_PWM_TIM  htim1
#define M3_PWM_CH   TIM_CHANNEL_3

#define M4_IN1_PORT GPIOE
#define M4_IN1_PIN  GPIO_PIN_12
#define M4_IN2_PORT GPIOE
#define M4_IN2_PIN  GPIO_PIN_10
#define M4_PWM_TIM  htim1
#define M4_PWM_CH   TIM_CHANNEL_4

/* ================== 外部依赖与接口 ================== */
extern TIM_HandleTypeDef htim1; // 声明外部定时器句柄

void Motor_Init(void);
void Motor_SetSpeed(uint8_t motor_id, MotorDirection Mode, float speed);
void Motor_Control(MotorDirection Mode,float speed);


#endif /* MOTOR_H_ */