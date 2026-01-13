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
#include "stm32l4xx_hal.h"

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
#define ADC_CS_Pin GPIO_PIN_4
#define ADC_CS_GPIO_Port GPIOA
#define SD_CARD_SCK_Pin GPIO_PIN_5
#define SD_CARD_SCK_GPIO_Port GPIOA
#define SD_CARD_MIO_Pin GPIO_PIN_6
#define SD_CARD_MIO_GPIO_Port GPIOA
#define SD_CARD_MOSI_Pin GPIO_PIN_7
#define SD_CARD_MOSI_GPIO_Port GPIOA
#define REC_LED_Pin GPIO_PIN_9
#define REC_LED_GPIO_Port GPIOE
#define REC_START_BTN_Pin GPIO_PIN_11
#define REC_START_BTN_GPIO_Port GPIOE
#define REC_START_BTN_EXTI_IRQn EXTI15_10_IRQn
#define SD_card_cs_Pin GPIO_PIN_14
#define SD_card_cs_GPIO_Port GPIOD
#define SD_CARD_detect_Pin GPIO_PIN_15
#define SD_CARD_detect_GPIO_Port GPIOD
#define ADC_SCK_Pin GPIO_PIN_3
#define ADC_SCK_GPIO_Port GPIOB
#define ADC_MISO_Pin GPIO_PIN_4
#define ADC_MISO_GPIO_Port GPIOB
#define ADC_MOSI_Pin GPIO_PIN_5
#define ADC_MOSI_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
