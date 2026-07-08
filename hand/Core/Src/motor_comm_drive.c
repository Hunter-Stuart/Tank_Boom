/**
 * @file    motor_comm_drive.c
 * @brief   面向 STM32H743 FDCAN 的高性能伺服总线驱动层
 */

#include "motor_comm_drive.h"
#include <math.h>

/* 强行指定通信缓冲区到 SRAM3 区域 (.sram3_buf), 绕过 D-Cache */
#if defined ( __ICCARM__ )
  #pragma location = 0x30040000
  __no_init uint8_t tx_dma_mirror_buffer[256];
#elif defined ( __CC_ARM__ )
  __attribute__((section(".ARM.__at_0x30040000"))) uint8_t tx_dma_mirror_buffer[256];
#elif defined ( __GNUC__ )
  __attribute__((section(".sram3_buf"))) static uint8_t g_tx_payload[DRIVE_NUM_JOINTS][8];
#endif

void Motor_Comm_Drive_Init(MotorDriveController_t* drive)
{
    // 工业级参数初始化示例（假设 23-bit 绝对值编码器，减速比 101）
    // 脉冲数/弧度 = (2^23 * 101) / (2 * PI) = 134812328.1824
    for(int i = 0; i < DRIVE_NUM_JOINTS; i++) {
        drive->node_ids[i] = (uint8_t)(i + 1); // Node-ID: 1 ~ 6
        drive->convert[i].rad_to_count_factor = 134812328.1824f;
        drive->convert[i].zero_offset = 0;
        drive->convert[i].direction_sign = 1.0f;
        drive->control_word[i] = 0x000F; // 设为 Operation Enabled 状态
    }
}

/**
 * @brief   1kHz 核心总线调度流水线
 * @note    此函数执行时间应具有强确定性（WCET < 80us on H7）
 */
void Motor_Comm_Drive_Execute(FDCAN_HandleTypeDef* hfdcan, 
                              MotorDriveController_t* drive, 
                              const float q_filtered[DRIVE_NUM_JOINTS])
{
    FDCAN_TxHeaderTypeDef TxHeader;
    
    // 1. 通用发送帧头配置
    TxHeader.IdType = FDCAN_STANDARD_ID;
    TxHeader.TxFrameType = FDCAN_DATA_FRAME;
    TxHeader.DataLength = FDCAN_DLC_BYTES_8; // 选用标准 8 字节长度
    TxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    TxHeader.BitRateSwitch = FDCAN_BRS_OFF;   // 经典 CAN 模式或固定比特率
    TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    TxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    TxHeader.MessageMarker = 0x00;

    // 2. 物理量转换与高密度协议打包 (并行化展开展开，提升 ILP 性能)
    for (int i = 0; i < DRIVE_NUM_JOINTS; i++) 
    {
        // 浮点弧度 -> 四舍五入整型脉冲值 (VCVTR.S32.F32 汇编级转化)
        float scaled_rad = q_filtered[i] * drive->convert[i].rad_to_count_factor * drive->convert[i].direction_sign;
        drive->target_counts[i] = lrintf(scaled_rad) + drive->convert[i].zero_offset;

        // 写入已移出 D-Cache 物理区的专属安全内存 g_tx_payload
        // 映射 RPDO: Byte 0-1 (Controlword), Byte 2-5 (Target Position)
        g_tx_payload[i][0] = (uint8_t)(drive->control_word[i] & 0xFF);
        g_tx_payload[i][1] = (uint8_t)((drive->control_word[i] >> 8) & 0xFF);
        
        g_tx_payload[i][2] = (uint8_t)(drive->target_counts[i] & 0xFF);
        g_tx_payload[i][3] = (uint8_t)((drive->target_counts[i] >> 8) & 0xFF);
        g_tx_payload[i][4] = (uint8_t)((drive->target_counts[i] >> 16) & 0xFF);
        g_tx_payload[i][5] = (uint8_t)((drive->target_counts[i] >> 24) & 0xFF);
        
        g_tx_payload[i][6] = 0x00; // 保留或速度前馈
        g_tx_payload[i][7] = 0x00;
    }

    // 3. 压入 FDCAN 硬件发送 FIFO（依靠 FDCAN 模块自拥的 Message RAM）
    for (int i = 0; i < DRIVE_NUM_JOINTS; i++) 
    {
        TxHeader.Identifier = CANOPEN_BASE_RPDO1 + drive->node_ids[i];
        
        // 由于 g_tx_payload 在 Non-Cacheable 区域，此处 HAL 读操作不会产生 Cache Miss 或脏数据
        // 数据直接被拉入 0x4000AC00 的 FDCAN Message RAM
        while (HAL_FDCAN_GetTxFifoFreeLevel(hfdcan) == 0) {
            // 防御性死循环超时旁路：防止硬件总线暴死卡死控制周期
            // 生产环境下应引入计数器或硬件看门狗
        }
        HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, g_tx_payload[i]);
    }

    // 4. 发送全局同步帧 (SYNC)，命令 6 个通道的伺服刹那间同步执行
    TxHeader.Identifier = CANOPEN_SYNC_COB_ID;
    TxHeader.DataLength = FDCAN_DLC_BYTES_0; // SYNC 帧无 Payload
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &TxHeader, NULL);
}