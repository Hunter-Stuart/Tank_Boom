/**
 * @file    motor_comm_drive.h
 * @brief   高级电机通信驱动头文件（面向 1kHz 确定性控制）
 */

#ifndef MOTOR_COMM_DRIVE_H
#define MOTOR_COMM_DRIVE_H

#include "joint_space_filter.h"
#include "stm32h7xx_hal.h"

#define DRIVE_NUM_JOINTS        FILTER_NUM_JOINTS
#define CANOPEN_BASE_RPDO1      0x200
#define CANOPEN_SYNC_COB_ID     0x080

/** @brief 关节到电机物理量转换参数 */
typedef struct {
    float    rad_to_count_factor; /**< 预计算因子: (Encoder_Resolution * Gear_Ratio) / (2 * PI) */
    int32_t  zero_offset;         /**< 机械零点对应的编码器物理计数值 */
    float    direction_sign;      /**< 方向映射: 1.0f 或 -1.0f */
} JointConvertParam_t;

/** @brief 电机驱动控制主结构体 */
typedef struct {
    JointConvertParam_t convert[DRIVE_NUM_JOINTS];
    uint16_t            control_word[DRIVE_NUM_JOINTS];
    int32_t             target_counts[DRIVE_NUM_JOINTS];
    uint8_t             node_ids[DRIVE_NUM_JOINTS];
} MotorDriveController_t;

/* 初始化与执行函数 */
void Motor_Comm_Drive_Init(MotorDriveController_t* drive);
void Motor_Comm_Drive_Execute(FDCAN_HandleTypeDef* hfdcan, 
                              MotorDriveController_t* drive, 
                              const float q_filtered[DRIVE_NUM_JOINTS]);

#endif /* MOTOR_COMM_DRIVE_H */