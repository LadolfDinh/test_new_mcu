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
#include "stm32f4xx_hal.h"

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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define ENC1_A_Pin GPIO_PIN_2
#define ENC1_A_GPIO_Port GPIOE
#define ENC1_A_EXTI_IRQn EXTI2_IRQn
#define ENC1_B_Pin GPIO_PIN_3
#define ENC1_B_GPIO_Port GPIOE
#define ENC1_B_EXTI_IRQn EXTI3_IRQn
#define ENC2_A_Pin GPIO_PIN_4
#define ENC2_A_GPIO_Port GPIOE
#define ENC2_A_EXTI_IRQn EXTI4_IRQn
#define ENC2_B_Pin GPIO_PIN_5
#define ENC2_B_GPIO_Port GPIOE
#define ENC2_B_EXTI_IRQn EXTI9_5_IRQn
#define BTN_K1_Pin GPIO_PIN_0
#define BTN_K1_GPIO_Port GPIOA
#define LED_D2_Pin GPIO_PIN_1
#define LED_D2_GPIO_Port GPIOA
#define M1_IN1_Pin GPIO_PIN_7
#define M1_IN1_GPIO_Port GPIOE
#define M1_IN2_Pin GPIO_PIN_8
#define M1_IN2_GPIO_Port GPIOE
#define M1_PWM_Pin GPIO_PIN_9
#define M1_PWM_GPIO_Port GPIOE
#define M2_IN3_Pin GPIO_PIN_10
#define M2_IN3_GPIO_Port GPIOE
#define M2_PWM_Pin GPIO_PIN_11
#define M2_PWM_GPIO_Port GPIOE
#define M2_IN4_Pin GPIO_PIN_12
#define M2_IN4_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
