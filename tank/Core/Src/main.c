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
#include "motor.h"
#include <stdint.h>
#include <string.h>
#include "jy901s.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
//利用联合体转换浮点数和字节数组
typedef union {
    float f_val;
    uint8_t byte[4];
} FloatUnion;

//定义接收到的控制命令结构体
typedef struct {
    uint8_t  state;      //小车状态
    float    speed;      //目标速度
    uint8_t  laser_ctrl; //激光控制
} CarCtrlCmd_t;
volatile CarCtrlCmd_t CarCmd = { .state = STOP, .speed = 0.0f, .laser_ctrl = 0 };

//编码器计数值
uint32_t encoder_count1=0;
uint32_t encoder_count2=0;
uint32_t encoder_count3=0;
uint32_t encoder_count4=0;

//串口接收数据
__attribute__((section(".d2_sram_data"))) uint8_t message_uart8[100];
//uint8_t *message_uart8 = (uint8_t *)0x30000000;

//状态flag
volatile uint32_t delay_flag=0;

//调试flag
uint8_t message_flag[100]="";
volatile uint32_t uart8_flag=0;
volatile uint32_t uart8_error_flag=0;
volatile uint32_t tim6_flag=0;
volatile uint32_t count=0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MPU_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
uint8_t Parse_Host_Command(uint8_t *rx_buffer)
{
    //检查帧头和帧尾
    if (rx_buffer[0] != 0x55 || rx_buffer[1] != 0xAA || rx_buffer[9] != 0xBB) {
        return 0; // 帧格式错误
    }
    //计算校验和(计算[2]到[7]字节的累加和)
    uint8_t checksum = 0;
    for (int i = 2; i <= 7; i++) {
        checksum += rx_buffer[i];
    }
    //对比校验和
    if (checksum != rx_buffer[8]) {
        return 0; // 校验不通过，数据在传输中受损
    }
    //校验通过，提取数据
    CarCmd.state = rx_buffer[2];
    //提取浮点数 (STM32默认小端模式)
    FloatUnion speed_converter;
    speed_converter.byte[0] = rx_buffer[3];
    speed_converter.byte[1] = rx_buffer[4];
    speed_converter.byte[2] = rx_buffer[5];
    speed_converter.byte[3] = rx_buffer[6];
    CarCmd.speed = speed_converter.f_val;

    CarCmd.laser_ctrl = !rx_buffer[7];
    
    delay_flag=0;
    return 1; //校验通过
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  //uart8_flag++;
  if (huart->Instance == UART8)
  {
    //uart8_flag++;
    //建议在空闲中断中，将数据通过memcpy函数拷贝到FIFO或另一个缓冲区，然后立即重启DMA。不要在中断处理
    
    
    uart8_flag+=Parse_Host_Command(message_uart8);
    
    //重启DMA
    HAL_UARTEx_ReceiveToIdle_DMA(&huart8, message_uart8, sizeof(message_uart8));
    __HAL_DMA_DISABLE_IT(huart8.hdmarx, DMA_IT_HT);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == UART8)
    {
        // 清除溢出错误标志（HAL库内部通常已处理，但显式重启是必要的）
        // 重启接收以恢复通信
        uart8_error_flag=huart->ErrorCode;
        //uart8_error_flag++;
        HAL_UARTEx_ReceiveToIdle_DMA(&huart8, message_uart8, sizeof(message_uart8));
        __HAL_DMA_DISABLE_IT(huart8.hdmarx, DMA_IT_HT);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if(htim->Instance == TIM6)
  {
    tim6_flag++;
    delay_flag++;
    if(delay_flag>100)
    {
      CarCmd.state=STOP;
      CarCmd.speed=0;
      //CarCmd.laser_ctrl=0;
      delay_flag=101;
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
  MX_I2C2_Init();
  MX_I2C3_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM5_Init();
  MX_UART4_Init();
  MX_UART8_Init();
  MX_TIM6_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
  HAL_TIM_Encoder_Start(&htim5, TIM_CHANNEL_ALL);

  Motor_Init();

  HAL_UARTEx_ReceiveToIdle_DMA(&huart8, message_uart8,  sizeof(message_uart8));
  __HAL_DMA_DISABLE_IT(huart8.hdmarx, DMA_IT_HT);

  HAL_TIM_Base_Start_IT(&htim6);

  //HAL_GPIO_WritePin(GPIOE, GPIO_PIN_6, 1);
  //HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, 1);

  //Motor_Control(FORWARD, 40);
  //Motor_SetSpeed(1, FORWARD, 40);
  //HAL_Delay(3000);
  //Motor_SetSpeed(1, STOP, 40);
  //Motor_SetSpeed(2, FORWARD, 40);
  //HAL_Delay(3000);
  //Motor_SetSpeed(2, STOP, 40);
  //Motor_SetSpeed(3, FORWARD, 40);
  //HAL_Delay(3000);
  //Motor_SetSpeed(3, STOP, 40);
  //Motor_SetSpeed(4, FORWARD, 40);
  //HAL_Delay(3000);
  //Motor_SetSpeed(4, STOP, 40);
  

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    count++;
    Motor_Control(CarCmd.state, CarCmd.speed);
    //Motor_SetSpeed(1, FORWARD, 40);
    //sprintf((char*)message_flag,"%d,%d,%ld,%ld,%ld\n",CarCmd.state,(int)CarCmd.speed,uart8_flag,uart8_error_flag,tim6_flag);
    //HAL_UART_Transmit(&huart8, message_flag, strlen((char*)message_flag), 100);
    //HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    //HAL_GPIO_TogglePin(GPIOE, GPIO_PIN_6);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_2, CarCmd.laser_ctrl);
    HAL_Delay(50);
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
