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
#include "adc.h"
#include "fdcan.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_DUTY_PERCENT 100U
/* 起動電流で VDS の短絡検出が掛からないよう，デューティを 1 % ずつ上げる */
#define MOTOR_RAMP_STEP_MS 20U
/* 切り分け用．ラッチした故障を RESET の短いパルスで定期的に解除する */
#define FAULT_CLEAR_MS 1000U
#define LED_BLINK_MS 500U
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
typedef struct {
  GPIO_TypeDef *reset_port;
  uint16_t reset_pin;
  GPIO_TypeDef *phase_port;
  uint16_t phase_pin;
  TIM_HandleTypeDef *htim;
  uint32_t channel;
} Motor;

static const Motor motors[] = {
  { RESET_1_GPIO_Port, RESET_1_Pin, PHASE_1_GPIO_Port, PHASE_1_Pin, &htim15, TIM_CHANNEL_1 },
  { RESET_2_GPIO_Port, RESET_2_Pin, PHASE_2_GPIO_Port, PHASE_2_Pin, &htim15, TIM_CHANNEL_2 },
  { RESET_3_GPIO_Port, RESET_3_Pin, PHASE_3_GPIO_Port, PHASE_3_Pin, &htim16, TIM_CHANNEL_1 },
  { RESET_4_GPIO_Port, RESET_4_Pin, PHASE_4_GPIO_Port, PHASE_4_Pin, &htim17, TIM_CHANNEL_1 },
};

/* A3941 は PWMH が High 固定．PWML のデューティで駆動し，PWML Low で同期整流の
   スローディケイ（ブレーキ）になる．RESET Low は V5 が止まり ISO7730 の出力側の電源が
   落ちて RESET を保てないため，常に High にする */
static void Motors_Set(uint32_t percent)
{
  for (uint32_t i = 0; i < sizeof motors / sizeof motors[0]; i++)
  {
    const Motor *m = &motors[i];
    uint32_t duty = (__HAL_TIM_GET_AUTORELOAD(m->htim) + 1U) * percent / 100U;
    __HAL_TIM_SET_COMPARE(m->htim, m->channel, duty);
    HAL_GPIO_WritePin(m->phase_port, m->phase_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(m->reset_port, m->reset_pin, GPIO_PIN_SET);
  }
}

/* RESET を tRES（0.1〜3.5 µs）より短く Low にすると，V5 を止めずにラッチした故障だけが
   解除される．NOP 32個で 0.5〜1.5 µs．割り込みで延びると V5 が止まるので禁止する．
   RESET_1〜3 は同じポートにある */
static void Motors_ClearFault(void)
{
  const uint32_t c = RESET_1_Pin | RESET_2_Pin | RESET_3_Pin;
  __disable_irq();
  RESET_1_GPIO_Port->BRR = c;
  RESET_4_GPIO_Port->BRR = RESET_4_Pin;
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP(); __NOP();
  RESET_1_GPIO_Port->BSRR = c;
  RESET_4_GPIO_Port->BSRR = RESET_4_Pin;
  __enable_irq();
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
  MX_ADC1_Init();
  MX_FDCAN2_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM14_Init();
  MX_TIM15_Init();
  MX_TIM16_Init();
  MX_TIM17_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  if (HAL_ADCEx_Calibration_Start(&hadc1) != HAL_OK
      || HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL) != HAL_OK
      || HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL) != HAL_OK
      || HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL) != HAL_OK
      || HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL) != HAL_OK
      /* RESET_n は Low のままなので A3941 は停止している．PWML のデューティは 0 で始める */
      || HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1) != HAL_OK
      || HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_2) != HAL_OK
      || HAL_TIM_PWM_Start(&htim16, TIM_CHANNEL_1) != HAL_OK
      || HAL_TIM_PWM_Start(&htim17, TIM_CHANNEL_1) != HAL_OK
      || HAL_TIM_PWM_Start(&htim14, TIM_CHANNEL_1) != HAL_OK
      || HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
  {
    Error_Handler();
  }
  HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, GPIO_PIN_SET);

  uint32_t duty = 0;
  Motors_Set(duty);
  uint32_t led_tick = HAL_GetTick();
  uint32_t ramp_tick = led_tick;
  uint32_t fault_tick = led_tick;
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();
    if (now - led_tick >= LED_BLINK_MS)
    {
      led_tick += LED_BLINK_MS;
      HAL_GPIO_TogglePin(LED_1_GPIO_Port, LED_1_Pin);
      HAL_GPIO_TogglePin(LED_2_GPIO_Port, LED_2_Pin);
    }
    if (duty < MOTOR_DUTY_PERCENT && now - ramp_tick >= MOTOR_RAMP_STEP_MS)
    {
      ramp_tick += MOTOR_RAMP_STEP_MS;
      Motors_Set(++duty);
    }
    if (now - fault_tick >= FAULT_CLEAR_MS)
    {
      fault_tick += FAULT_CLEAR_MS;
      Motors_ClearFault();
    }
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 8;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;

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
  /* 初期化の失敗は D15，D16 の同時点灯で示す */
  HAL_GPIO_WritePin(LED_1_GPIO_Port, LED_1_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_2_GPIO_Port, LED_2_Pin, GPIO_PIN_SET);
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
