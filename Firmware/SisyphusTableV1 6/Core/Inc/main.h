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
#include "stm32g4xx_hal.h"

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
#define DIR_A_Pin GPIO_PIN_0
#define DIR_A_GPIO_Port GPIOC
#define DIR_B_Pin GPIO_PIN_1
#define DIR_B_GPIO_Port GPIOC
#define EN_Pin GPIO_PIN_2
#define EN_GPIO_Port GPIOC
#define SW_MODE_Pin GPIO_PIN_0
#define SW_MODE_GPIO_Port GPIOA
#define POT_X_Pin GPIO_PIN_1
#define POT_X_GPIO_Port GPIOA
#define Heartbeat_Pin GPIO_PIN_4
#define Heartbeat_GPIO_Port GPIOA
#define STEP_A_Pin GPIO_PIN_5
#define STEP_A_GPIO_Port GPIOA
#define STEP_B_Pin GPIO_PIN_6
#define STEP_B_GPIO_Port GPIOA
#define POT_Y_Pin GPIO_PIN_14
#define POT_Y_GPIO_Port GPIOB
#define BTN_PATTERN_Pin GPIO_PIN_7
#define BTN_PATTERN_GPIO_Port GPIOC
#define LIMIT_X_Pin GPIO_PIN_9
#define LIMIT_X_GPIO_Port GPIOC
#define LIMIT_Y_Pin GPIO_PIN_8
#define LIMIT_Y_GPIO_Port GPIOA

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
