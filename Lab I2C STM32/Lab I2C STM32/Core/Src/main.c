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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ssd1306_conf.h"
#include "ssd1306_fonts.h"
#include "ssd1306.h"
#include "mpu6050.h"
#include "complementary_filter.h"
#include "display_ui.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MPU6050_ADDR                MPU6050_I2C_ADDR_AD0_LOW
#define MPU6050_CALIB_SAMPLES       200U    /* Amostras para calibracao de bias do giroscopio */
#define SENSOR_SAMPLE_PERIOD_MS     10U     /* Periodo de leitura do MPU6050 e filtro (100 Hz) */
#define DISPLAY_UPDATE_PERIOD_MS    120U    /* Periodo de atualizacao do display OLED (~8 Hz) */
#define BTN_DEBOUNCE_MS             200U    /* Tempo minimo de debounce para o botao PA0 */
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */
static MPU6050_Handle_t mpu;
static MPU6050_Data_t imu_data;
static ComplementaryFilter_t pose_filter;
static volatile uint8_t btn_page_toggle_req = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  /* USER CODE BEGIN 2 */
  /* 1. Inicializa o display OLED SSD1306 e exibe tela de apresentacao */
  DisplayUI_Init();
  HAL_Delay(800);

  /* 2. Inicializa o MPU6050 (+/- 2g, +/- 250 deg/s) com fallback para AD0=HIGH */
  while (MPU6050_Init(&mpu, &hi2c1, MPU6050_ADDR,
                      MPU6050_ACCEL_RANGE_2G,
                      MPU6050_GYRO_RANGE_250DPS) != HAL_OK)
  {
    if (MPU6050_Init(&mpu, &hi2c1, MPU6050_I2C_ADDR_AD0_HIGH,
                     MPU6050_ACCEL_RANGE_2G,
                     MPU6050_GYRO_RANGE_250DPS) == HAL_OK)
    {
      break;
    }

    DisplayUI_ShowError("MPU6050 ausente!", "Verifique I2C1");
    HAL_Delay(1000);
  }

  /* 3. Calibra o offset (bias) do giroscopio com o conjunto em repouso */
  MPU6050_CalibrateGyro(&mpu, MPU6050_CALIB_SAMPLES, DisplayUI_ShowCalibrating);

  /* 4. Inicializa o filtro complementar e alinha Roll/Pitch com a gravidade */
  ComplementaryFilter_Init(&pose_filter, CF_DEFAULT_ALPHA);
  if (MPU6050_ReadAll(&mpu, &imu_data) == HAL_OK)
  {
    ComplementaryFilter_ResetFromAccel(&pose_filter,
                                       imu_data.accel_g_x,
                                       imu_data.accel_g_y,
                                       imu_data.accel_g_z);
  }

  uint32_t last_sensor_tick  = HAL_GetTick();
  uint32_t last_display_tick = last_sensor_tick;
  DisplayUI_Page_t current_page = UI_PAGE_TELEMETRY;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    uint32_t now = HAL_GetTick();

    /* Tarefa 1: Aquisicao do MPU6050 e atualizacao do filtro complementar */
    if ((now - last_sensor_tick) >= SENSOR_SAMPLE_PERIOD_MS)
    {
      float dt = (float)(now - last_sensor_tick) * 0.001f;
      last_sensor_tick = now;

      if (MPU6050_ReadAll(&mpu, &imu_data) == HAL_OK)
      {
        if ((dt > 0.0f) && (dt < 0.5f))
        {
          ComplementaryFilter_Update(&pose_filter,
                                     imu_data.accel_g_x,
                                     imu_data.accel_g_y,
                                     imu_data.accel_g_z,
                                     imu_data.gyro_dps_x,
                                     imu_data.gyro_dps_y,
                                     imu_data.gyro_dps_z,
                                     dt);
        }
      }
    }

    /* Tarefa 2: Troca de tela ao pressionar o botao KEY da placa (PA0) */
    uint8_t force_display_update = 0U;
    if (btn_page_toggle_req != 0U)
    {
      btn_page_toggle_req = 0U;
      current_page = (current_page == UI_PAGE_TELEMETRY) ? UI_PAGE_ANIMATION : UI_PAGE_TELEMETRY;
      force_display_update = 1U;
    }

    /* Tarefa 3: Atualizacao do display OLED SSD1306 */
    if (force_display_update || ((now - last_display_tick) >= DISPLAY_UPDATE_PERIOD_MS))
    {
      last_display_tick = now;
      DisplayUI_Render(current_page, &imu_data, &pose_filter);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* Botao KEY da WeAct BluePill Plus ligado ao PA0 (ativo em nivel alto -> pull-down interno) */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  GPIO_InitStruct.Pin = KEY_BTN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  HAL_GPIO_Init(KEY_BTN_GPIO_Port, &GPIO_InitStruct);

  HAL_NVIC_SetPriority(EXTI0_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI0_IRQn);
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  static uint32_t last_press_tick = 0U;

  if (GPIO_Pin == KEY_BTN_Pin)
  {
    uint32_t now = HAL_GetTick();
    if ((now - last_press_tick) >= BTN_DEBOUNCE_MS)
    {
      last_press_tick = now;
      btn_page_toggle_req = 1U;
    }
  }
}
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
