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
#define BTN_START_Pin GPIO_PIN_13
#define BTN_START_GPIO_Port GPIOC
#define BTN_START_EXTI_IRQn EXTI15_10_IRQn
#define US_TRIG_F_Pin GPIO_PIN_0
#define US_TRIG_F_GPIO_Port GPIOC
#define US_TRIG_L_Pin GPIO_PIN_1
#define US_TRIG_L_GPIO_Port GPIOC
#define US_TRIG_R_Pin GPIO_PIN_2
#define US_TRIG_R_GPIO_Port GPIOC
#define LD2_Pin GPIO_PIN_5
#define LD2_GPIO_Port GPIOA
#define MOT_ENA_Pin GPIO_PIN_0
#define MOT_ENA_GPIO_Port GPIOB
#define MOT_ENB_Pin GPIO_PIN_1
#define MOT_ENB_GPIO_Port GPIOB
#define MOT_IN1_Pin GPIO_PIN_12
#define MOT_IN1_GPIO_Port GPIOB
#define MOT_IN2_Pin GPIO_PIN_13
#define MOT_IN2_GPIO_Port GPIOB
#define MOT_IN3_Pin GPIO_PIN_14
#define MOT_IN3_GPIO_Port GPIOB
#define MOT_IN4_Pin GPIO_PIN_15
#define MOT_IN4_GPIO_Port GPIOB
#define ENC_L_C1_Pin GPIO_PIN_8
#define ENC_L_C1_GPIO_Port GPIOA
#define ENC_L_C2_Pin GPIO_PIN_9
#define ENC_L_C2_GPIO_Port GPIOA
#define US_ECHO_F_Pin GPIO_PIN_10
#define US_ECHO_F_GPIO_Port GPIOA
#define US_ECHO_F_EXTI_IRQn EXTI15_10_IRQn
#define US_ECHO_L_Pin GPIO_PIN_4
#define US_ECHO_L_GPIO_Port GPIOB
#define US_ECHO_L_EXTI_IRQn EXTI4_IRQn
#define US_ECHO_R_Pin GPIO_PIN_5
#define US_ECHO_R_GPIO_Port GPIOB
#define US_ECHO_R_EXTI_IRQn EXTI9_5_IRQn
#define ENC_R_C1_Pin GPIO_PIN_6
#define ENC_R_C1_GPIO_Port GPIOB
#define ENC_R_C2_Pin GPIO_PIN_7
#define ENC_R_C2_GPIO_Port GPIOB
#define LCD_SCL_Pin GPIO_PIN_8
#define LCD_SCL_GPIO_Port GPIOB
#define LCD_SDA_Pin GPIO_PIN_9
#define LCD_SDA_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
