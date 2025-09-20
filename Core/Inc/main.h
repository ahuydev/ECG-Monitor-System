/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "stm32wbxx_hal.h"
#include "app_conf.h"
#include "app_entry.h"
#include "app_common.h"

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
#define BATT_ADC_IN_Pin GPIO_PIN_3
#define BATT_ADC_IN_GPIO_Port GPIOC
#define BIO_SD_N_Pin GPIO_PIN_2
#define BIO_SD_N_GPIO_Port GPIOC
#define BIO_LDOp_Pin GPIO_PIN_1
#define BIO_LDOp_GPIO_Port GPIOC
#define BIO_LODn_Pin GPIO_PIN_9
#define BIO_LODn_GPIO_Port GPIOB
#define BIO_SIG_OUT_Pin GPIO_PIN_0
#define BIO_SIG_OUT_GPIO_Port GPIOC
#define BUZZER_CTRL_Pin GPIO_PIN_3
#define BUZZER_CTRL_GPIO_Port GPIOB
#define BATT_CHRG_N_Pin GPIO_PIN_12
#define BATT_CHRG_N_GPIO_Port GPIOC
#define BUTTON0_Pin GPIO_PIN_13
#define BUTTON0_GPIO_Port GPIOB
#define BUTTON0_EXTI_IRQn EXTI15_10_IRQn
#define LED_Pin GPIO_PIN_6
#define LED_GPIO_Port GPIOC
#define BUTTON1_Pin GPIO_PIN_4
#define BUTTON1_GPIO_Port GPIOE
#define BUTTON1_EXTI_IRQn EXTI4_IRQn

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
