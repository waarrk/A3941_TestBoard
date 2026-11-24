/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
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

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32g0xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RESET_1_Pin GPIO_PIN_13
#define RESET_1_GPIO_Port GPIOC
#define RESET_2_Pin GPIO_PIN_14
#define RESET_2_GPIO_Port GPIOC
#define RESET_3_Pin GPIO_PIN_15
#define RESET_3_GPIO_Port GPIOC
#define SERVO_PWM_Pin GPIO_PIN_0
#define SERVO_PWM_GPIO_Port GPIOF
#define RESET_4_Pin GPIO_PIN_1
#define RESET_4_GPIO_Port GPIOF
#define VIOUT_1_Pin GPIO_PIN_0
#define VIOUT_1_GPIO_Port GPIOA
#define VIOUT_2_Pin GPIO_PIN_1
#define VIOUT_2_GPIO_Port GPIOA
#define VIOUT_3_Pin GPIO_PIN_3
#define VIOUT_3_GPIO_Port GPIOA
#define VIOUT_4_Pin GPIO_PIN_4
#define VIOUT_4_GPIO_Port GPIOA
#define ENC_A_1_Pin GPIO_PIN_5
#define ENC_A_1_GPIO_Port GPIOA
#define ENC_A_2_Pin GPIO_PIN_6
#define ENC_A_2_GPIO_Port GPIOA
#define ENC_B_2_Pin GPIO_PIN_7
#define ENC_B_2_GPIO_Port GPIOA
#define PHASE_4_Pin GPIO_PIN_2
#define PHASE_4_GPIO_Port GPIOB
#define PWML_1_Pin GPIO_PIN_14
#define PWML_1_GPIO_Port GPIOB
#define PWML_2_Pin GPIO_PIN_15
#define PWML_2_GPIO_Port GPIOB
#define ENC_A_4_Pin GPIO_PIN_8
#define ENC_A_4_GPIO_Port GPIOA
#define ENC_B_4_Pin GPIO_PIN_9
#define ENC_B_4_GPIO_Port GPIOA
#define PHASE_1_Pin GPIO_PIN_10
#define PHASE_1_GPIO_Port GPIOA
#define PHASE_2_Pin GPIO_PIN_11
#define PHASE_2_GPIO_Port GPIOA
#define PHASE_3_Pin GPIO_PIN_12
#define PHASE_3_GPIO_Port GPIOA
#define LED_1_Pin GPIO_PIN_0
#define LED_1_GPIO_Port GPIOD
#define LED_2_Pin GPIO_PIN_1
#define LED_2_GPIO_Port GPIOD
#define IO_1_Pin GPIO_PIN_2
#define IO_1_GPIO_Port GPIOD
#define IO_2_Pin GPIO_PIN_3
#define IO_2_GPIO_Port GPIOD
#define ENC_B_1_Pin GPIO_PIN_3
#define ENC_B_1_GPIO_Port GPIOB
#define ENC_A_3_Pin GPIO_PIN_6
#define ENC_A_3_GPIO_Port GPIOB
#define ENC_B_3_Pin GPIO_PIN_7
#define ENC_B_3_GPIO_Port GPIOB
#define PWML_3_Pin GPIO_PIN_8
#define PWML_3_GPIO_Port GPIOB
#define PWML_4_Pin GPIO_PIN_9
#define PWML_4_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
