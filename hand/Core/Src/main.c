/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "dma.h"
#include "fdcan.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "kinematics_v4.h"
#include "master_processing.h"
#include "cartesian_interpolation.h"
#include "safety_check.h"
#include "joint_space_filter.h"
#include "motor_comm_drive.h"
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define I2C_RX_SIZE 28
#define CACHE_LINE_SIZE 32
#define dt 0.01f

#pragma pack(push, 1)
typedef struct {
    float x; float y; float z;
    float w; float qx; float qy; float qz;
} I2C_Frame_t;
#pragma pack(pop)

// 使用联合体：强行令标准字节数组与结构体共享内存，且整块内存以4字节对齐
typedef union {
    I2C_Frame_t frame;
    uint8_t raw[CACHE_LINE_SIZE]; // 向上补齐到32字节，防止污染邻居变量
} __attribute__((aligned(32))) I2C_Buffer_t;


/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
// 乒乓双缓冲区
// 通过 section 属性强行分配到 AXI SRAM (D1 域)，确保 DMA 能够物理寻址
// 注：".axi_sram" 需与你的 LinkER 脚本 (.ld) 里的 D1 域名称对应，通常 CubeMX 生成的为 .ARM.__at_0x24000000 或类似的显式 Section
__attribute__((section(".axi_sram"))) __attribute__((aligned(32))) volatile I2C_Buffer_t i2c_ping_pong_buf[2];
volatile uint8_t rx_index = 0;        // 当前 DMA 正在使用的缓冲区索引
volatile uint8_t data_ready_idx = 0xFF; // 就绪待处理的缓冲区索引 (0xFF 表示无数据)


Master_Proc_Context_t processer;
Mapping_Config_t mapping_config;

Cartesian_Interpolator_t interpolator;

IK_LimitsConfig_t robot_config;
IK_Status_t status;
CartesianPose_t target;
CartesianPose_t last_pose;

SafetyStatus_t safety_status;

JointFilterConfig_t filter_config;
FilterStatus_t filter_status;

MotorDriveController_t arm_bus_controller; // 全局总线控制器[cite: 8]

Vec3_t position= {0};
Quat_t orientation= {0};
Vec3_t processed_position= {0};
Quat_t processed_orientation= {0};


Vec3_t init_position={0};
Quat_t init_orientation={0};

volatile uint8_t data_ready=0;
volatile uint8_t control_flag=0;
volatile uint8_t compute_flag=0;


float q_prev[6]={0};
float q_out[6]={0};
float safe_q_out[6]={0};
float final_q_out[6]= {0}; // 最终动力学安全角度

/* 核心历史轨迹缓冲区 */
float q_record_minus1[6] = {0}; // t-1 周期实际发送的角度
float q_record_minus2[6] = {0}; // t-2 周期实际发送的角度
bool  is_filter_initialized = false;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

int Master_Unpack(const I2C_Frame_t *frame, Vec3_t *p_out, Quat_t *q_out) {
    // ------------------------------------------------------------------------
    // 1. Bitwise NaN/Inf 最高安全级防火墙 (必须作为 Step 1 阻断)
    // ------------------------------------------------------------------------
    union { float f; uint32_t u; } bits;
    const float *raw_floats = (const float*)frame;
    
    // 假设 I2C_Frame_t 结构体在内存中是连续的 7 个 float (X, Y, Z, W, QX, QY, QZ)
    for (int i = 0; i < 7; i++) {
        bits.f = raw_floats[i];
        // 检查 single-precision 的 8 位指数位是否全为 1 (0x7F800000u)
        if ((bits.u & 0x7F800000u) == 0x7F800000u) {
            return 0; // 成功捕获硬件噪声导致的毒数据，直接安全丢弃本帧
        }
    }

    // ------------------------------------------------------------------------
    // 2. 姿态全零防护
    // ------------------------------------------------------------------------
    if (frame->w == 0.0f && frame->qx == 0.0f && frame->qy == 0.0f && frame->qz == 0.0f) {
        return 0;
    }

    // ------------------------------------------------------------------------
    // 3. 四元数数学边界校验（此时已绝对安全，数据不可能为 NaN）
    // ------------------------------------------------------------------------
    float q_norm_sq = frame->w * frame->w + frame->qx * frame->qx + 
                      frame->qy * frame->qy + frame->qz * frame->qz;
    if (q_norm_sq < 0.90f || q_norm_sq > 1.10f) {
        return 0; 
    }

    // ------------------------------------------------------------------------
    // 4. 高效解包分发
    // ------------------------------------------------------------------------
    p_out->x = frame->x;   p_out->y = frame->y;   p_out->z = frame->z;
    q_out->w = frame->w;   q_out->x = frame->qx;  q_out->y = frame->qy;  q_out->z = frame->qz;

    return 1; 
}


void HAL_I2C_SlaveRxCpltCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        // 此时操作的是一个独立的、干净的、不与任何变量共享的 32 字节 Cache Line
        SCB_InvalidateDCache_by_Addr((uint32_t*)&i2c_ping_pong_buf[rx_index], CACHE_LINE_SIZE);

        data_ready_idx = rx_index;
        rx_index = !rx_index;

        // 注意：这里让 DMA 接收的长度依然是 28 字节（I2C_PAYLOAD_SIZE），因为上位机只发 28 字节
        HAL_I2C_Slave_Receive_DMA(hi2c, (uint8_t*)i2c_ping_pong_buf[rx_index].raw, I2C_RX_SIZE);
    }
}

// 错误处理回调函数
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c)
{
    if (hi2c->Instance == I2C1)
    {
        uint32_t error_code = HAL_I2C_GetError(hi2c);
        
        // 发生任何物理层错误，强行复位 I2C 状态机
        if (error_code != HAL_I2C_ERROR_NONE)
        {
            __HAL_I2C_DISABLE(hi2c);
            for(__IO uint32_t i = 0; i < 200; i++); 
            __HAL_I2C_ENABLE(hi2c);
            
            //强行重置 HAL 库内部状态机，否则后续 DMA 挂载会直接无视返回错误
            hi2c->State = HAL_I2C_STATE_READY;
            hi2c->ErrorCode = HAL_I2C_ERROR_NONE;
            
            // 重新挂载 DMA 监听
            HAL_I2C_Slave_Receive_DMA(hi2c, (uint8_t*)(uintptr_t)i2c_ping_pong_buf[rx_index].raw, I2C_RX_SIZE);
        }
        
    }
}


void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim == (&htim6))
    {
        if(compute_flag==1)
        {
           status = ik_engine_v4_execute(&target,(const float*)&q_prev,&robot_config,(float*)&q_out);
           if(status == IK_FATAL_NUMERICAL_REJECTED)
           {
            // FATAL: 使用上一帧安全角度，触发紧急停止或告警
            for (int i = 0; i < 6; i++) safe_q_out[i] = q_prev[i];
            compute_flag = 0;
            control_flag = 1;  // 仍然通知主循环执行发送（发送安全角度）
            return;
           }
           safety_status = safety_check_execute(q_out,q_prev,&robot_config,safe_q_out);
        }
        compute_flag=0;
        control_flag=1;
        if (status != IK_FATAL_NUMERICAL_REJECTED) 
        {
            for (int i = 0; i < 6; i++) q_prev[i] = q_out[i];
        } 
    }
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MPU Configuration--------------------------------------------------------*/
  MPU_Config();

  /* Enable the CPU Cache */

  /* Enable I-Cache---------------------------------------------------------*/
  SCB_EnableICache();

  /* Enable D-Cache---------------------------------------------------------*/
  SCB_EnableDCache();

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_FDCAN1_Init();
  MX_I2C1_Init();
  MX_TIM6_Init();
  MX_UART4_Init();
  MX_UART5_Init();
  /* USER CODE BEGIN 2 */
  Master_Processor_Init(&processer,&init_position,&init_orientation);
  Cartesian_Interpolator_Init(&interpolator,0.01f,50.0f,0.1f,&init_position,&init_orientation);
  ik_config_init_defaults(&robot_config);
  Motor_Comm_Drive_Init(&arm_bus_controller);

  rx_index = 0;
  data_ready_idx = 0xFF;
  HAL_I2C_Slave_Receive_DMA(&hi2c1, (uint8_t*)i2c_ping_pong_buf[rx_index].raw, I2C_RX_SIZE);
  HAL_TIM_Base_Start_IT(&htim6);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    // 判断是否有未处理的就绪缓冲区
    if (data_ready_idx != 0xFF)
    {     
      I2C_Frame_t frame_to_process; // 栈本地变量

      // 1. 进入原子临界区，完成索引抢占 + 28字节极速深拷贝
      __disable_irq();
      uint8_t process_idx = data_ready_idx;
      data_ready_idx = 0xFF; 
      
      // H743 的 FPU 寄存器会用 VLDM/VSTM 指令，几纳秒内完美结束拷贝
      frame_to_process = i2c_ping_pong_buf[process_idx].frame; 
      __enable_irq();

      data_ready=Master_Unpack(&frame_to_process, &position, &orientation);
      if(data_ready==1)
      {
          Master_Data_Process(&processer,&mapping_config,&position,&orientation,&processed_position,&processed_orientation);
          Cartesian_Interpolate_Tick(&interpolator,&processed_position,&processed_orientation,&position,&orientation);
          __disable_irq();
          target.pos.x=position.x;
          target.pos.y=position.y;
          target.pos.z=position.z;
          target.ori.x=orientation.x;
          target.ori.y=orientation.y;
          target.ori.z=orientation.z;
          target.ori.w=orientation.w;
          __enable_irq();
          data_ready=0;
          compute_flag=1;
      }
    }
    if(control_flag==1)
    {
      float local_safe_q[6];
      __disable_irq();
      for (int i = 0; i < 6; i++) local_safe_q[i] = safe_q_out[i];
      __enable_irq();
      filter_status = joint_space_filter_execute(local_safe_q,q_record_minus1,q_record_minus2,dt,&filter_config,final_q_out);
      for(int i = 0; i < 6; i++) 
      {
        q_record_minus2[i] = q_record_minus1[i];       // t-1 变为 t-2[cite: 5]
        q_record_minus1[i] = final_q_out[i]; // 当前发送值变为下一帧的 t-1[cite: 5]
      }
      Motor_Comm_Drive_Execute(&hfdcan1, &arm_bus_controller, final_q_out);
      control_flag=0;

    }
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 60;
  RCC_OscInitStruct.PLL.PLLP = 2;
  RCC_OscInitStruct.PLL.PLLQ = 8;
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV1;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

 /* MPU Configuration */

void MPU_Config(void)
{
  MPU_Region_InitTypeDef MPU_InitStruct = {0};

  /* Disables the MPU */
  HAL_MPU_Disable();

  /** Initializes and configures the Region and the memory to be protected
  */
  MPU_InitStruct.Enable = MPU_REGION_ENABLE;
  MPU_InitStruct.Number = MPU_REGION_NUMBER0;
  MPU_InitStruct.BaseAddress = 0x0;
  MPU_InitStruct.Size = MPU_REGION_SIZE_4GB;
  MPU_InitStruct.SubRegionDisable = 0x87;
  MPU_InitStruct.TypeExtField = MPU_TEX_LEVEL0;
  MPU_InitStruct.AccessPermission = MPU_REGION_NO_ACCESS;
  MPU_InitStruct.DisableExec = MPU_INSTRUCTION_ACCESS_DISABLE;
  MPU_InitStruct.IsShareable = MPU_ACCESS_SHAREABLE;
  MPU_InitStruct.IsCacheable = MPU_ACCESS_NOT_CACHEABLE;
  MPU_InitStruct.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;

  HAL_MPU_ConfigRegion(&MPU_InitStruct);
  /* Enables the MPU */
  HAL_MPU_Enable(MPU_PRIVILEGED_DEFAULT);

}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
