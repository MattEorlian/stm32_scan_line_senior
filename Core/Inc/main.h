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
#include "stm32f1xx_hal.h"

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
#define LEFT_LED_Pin GPIO_PIN_13
#define LEFT_LED_GPIO_Port GPIOC
#define RIGHT_LED_Pin GPIO_PIN_14
#define RIGHT_LED_GPIO_Port GPIOC
#define LEFT_PWM_CH1_Pin GPIO_PIN_0
#define LEFT_PWM_CH1_GPIO_Port GPIOA
#define RIGHT_PWM_CH2_Pin GPIO_PIN_1
#define RIGHT_PWM_CH2_GPIO_Port GPIOA
#define BAT_VOLTAGE_Pin GPIO_PIN_3
#define BAT_VOLTAGE_GPIO_Port GPIOA
#define USER_LED_Pin GPIO_PIN_4
#define USER_LED_GPIO_Port GPIOA
#define KEY_Pin GPIO_PIN_5
#define KEY_GPIO_Port GPIOA
#define RIN2_Pin GPIO_PIN_12
#define RIN2_GPIO_Port GPIOB
#define RIN1_Pin GPIO_PIN_13
#define RIN1_GPIO_Port GPIOB
#define LIN2_Pin GPIO_PIN_14
#define LIN2_GPIO_Port GPIOB
#define LIN1_Pin GPIO_PIN_15
#define LIN1_GPIO_Port GPIOB
#define MPU_EXTI_Pin GPIO_PIN_8
#define MPU_EXTI_GPIO_Port GPIOA
#define MPU_EXTI_EXTI_IRQn EXTI9_5_IRQn
#define TIM1_CH4_IC_Pin GPIO_PIN_11
#define TIM1_CH4_IC_GPIO_Port GPIOA
#define HC_SR04_TRIG_Pin GPIO_PIN_12
#define HC_SR04_TRIG_GPIO_Port GPIOA
#define SIM_SDA_Pin GPIO_PIN_4
#define SIM_SDA_GPIO_Port GPIOB
#define SIM_SCL_Pin GPIO_PIN_5
#define SIM_SCL_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
