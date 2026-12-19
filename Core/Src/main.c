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
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "mpu6050.h"
#include "encoder.h"
#include "bsp_i2c_oled.h"
#include <stdio.h>
#include "motor.h"
#include "pid.h"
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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
MPU_Raw_t g_mpu_raw; // 六轴原始值
MPU_Phys_t g_mpu_phys; // 换算后的物理量（g / °/s）
uint32_t mpu_tick = 0; // 姿态更新节拍
uint32_t enc_tick = 0; // 编码器打印节拍
uint32_t oled_tick = 0; // OLED 刷新节拍
uint8_t oled_line = 1; // OLED 当前刷新行：1~3 轮换
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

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
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  // MPU6050 初始化：唤醒 + 配置量程；失败则停机（检查接线/供电）
  if (MPU_Init() == 0)
  {
    Error_Handler();
  }
  // 零位标定：标定期间保持小车静止不动
  if (MPU_Calibrate() == 0)
  {
    Error_Handler();
  }
  mpu_tick = HAL_GetTick();

  // 【第一步·编码器】启动左右编码器计数
  Encoder_Init();
  enc_tick = HAL_GetTick();
  printf("Encoder test start. Turn wheels, watch L/R delta.\r\n");

  // 【OLED】初始化显示屏（与 MPU6050 共用 I2C1：OLED 0x3C / MPU 0x68，不冲突）
  OLED_Init();
  OLED_ShowString_Fast_F8X16(0, 2, "BALANCE CAR");
  oled_tick = HAL_GetTick();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    // 每 5ms 读一次六轴并做互补滤波，得到俯仰角与角速度
    if (HAL_GetTick() - mpu_tick >= 5)
    {
      mpu_tick = HAL_GetTick();
      if (MPU_ReadRaw(&g_mpu_raw))
      {
        MPU_ToPhys(&g_mpu_raw, &g_mpu_phys);
        MPU_UpdateAngle(&g_mpu_phys, 0.005f);
      }

      // 【第一步·编码器】同一 5ms 节拍读左右编码器
      Encoder_Update(&g_enc_left, &htim1, ENC_LEFT_DIR, 0.005f);
      Encoder_Update(&g_enc_right, &htim2, ENC_RIGHT_DIR, 0.005f);
    }

    // 【第一步·编码器】每 200ms 打印一次：转轮子看 delta 正负、total 累加
    if (HAL_GetTick() - enc_tick >= 200)
    {
      enc_tick = HAL_GetTick();
      printf("L:%+5d/%+8ld  R:%+5d/%+8ld\r\n",
             g_enc_left.delta, (long)g_enc_left.total,
             g_enc_right.delta, (long)g_enc_right.total);
    }

    // 【OLED】每 50ms 只刷一行（1~3 行轮换），单行 2 次 I2C 传输，不长时间阻塞主循环
    if (HAL_GetTick() - oled_tick >= 50)
    {
      char line[17];
      oled_tick = HAL_GetTick();
      switch (oled_line)
      {
        case 1:
          snprintf(line, sizeof(line), "PITCH:%+4d", (int)MPU_GetFusedPitch());
          break;
        case 2:
          snprintf(line, sizeof(line), "L:%+6d   ", g_enc_left.delta);
          break;
        default:
          snprintf(line, sizeof(line), "R:%+6d   ", g_enc_right.delta);
          break;
      }
      OLED_ShowString_Fast_F8X16(oled_line, 0, line);
      oled_line = (oled_line >= 3) ? 1 : (uint8_t)(oled_line + 1);
    }
    /* USER CODE END 3 */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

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
