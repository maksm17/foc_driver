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

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define OSC_IN_Pin GPIO_PIN_0
#define OSC_IN_GPIO_Port GPIOF
#define OSC_OUT_Pin GPIO_PIN_1
#define OSC_OUT_GPIO_Port GPIOF
#define ISENSE_A_Pin GPIO_PIN_0
#define ISENSE_A_GPIO_Port GPIOA
#define ISENSE_B_Pin GPIO_PIN_1
#define ISENSE_B_GPIO_Port GPIOA
#define UART_TX_Pin GPIO_PIN_2
#define UART_TX_GPIO_Port GPIOA
#define UART_RX_Pin GPIO_PIN_3
#define UART_RX_GPIO_Port GPIOA
#define ISENSE_C_Pin GPIO_PIN_4
#define ISENSE_C_GPIO_Port GPIOA
#define VBUS_SENSE_Pin GPIO_PIN_5
#define VBUS_SENSE_GPIO_Port GPIOA
#define NTC_Pin GPIO_PIN_6
#define NTC_GPIO_Port GPIOA
#define DRV_EN_Pin GPIO_PIN_10
#define DRV_EN_GPIO_Port GPIOB
#define LED_Pin GPIO_PIN_12
#define LED_GPIO_Port GPIOB
#define PWM_CL_Pin GPIO_PIN_13
#define PWM_CL_GPIO_Port GPIOB
#define PWM_BL_Pin GPIO_PIN_14
#define PWM_BL_GPIO_Port GPIOB
#define PWM_AL_Pin GPIO_PIN_15
#define PWM_AL_GPIO_Port GPIOB
#define PWM_CH_Pin GPIO_PIN_8
#define PWM_CH_GPIO_Port GPIOA
#define PWM_BH_Pin GPIO_PIN_9
#define PWM_BH_GPIO_Port GPIOA
#define PWM_AH_Pin GPIO_PIN_10
#define PWM_AH_GPIO_Port GPIOA
#define CAN_RX_Pin GPIO_PIN_11
#define CAN_RX_GPIO_Port GPIOA
#define CAN_TX_Pin GPIO_PIN_12
#define CAN_TX_GPIO_Port GPIOA
#define SWDIO_Pin GPIO_PIN_13
#define SWDIO_GPIO_Port GPIOA
#define SWCLK_Pin GPIO_PIN_14
#define SWCLK_GPIO_Port GPIOA
#define DRV_CS_Pin GPIO_PIN_15
#define DRV_CS_GPIO_Port GPIOA
#define SPI_SCK_Pin GPIO_PIN_3
#define SPI_SCK_GPIO_Port GPIOB
#define SPI_MISO_Pin GPIO_PIN_4
#define SPI_MISO_GPIO_Port GPIOB
#define SPI_MOSI_Pin GPIO_PIN_5
#define SPI_MOSI_GPIO_Port GPIOB
#define DRV_NFAULT_Pin GPIO_PIN_6
#define DRV_NFAULT_GPIO_Port GPIOB
#define DRV_NFAULT_EXTI_IRQn EXTI9_5_IRQn
#define ENC_CS_Pin GPIO_PIN_7
#define ENC_CS_GPIO_Port GPIOB
#define CAN_STBY_Pin GPIO_PIN_9
#define CAN_STBY_GPIO_Port GPIOB

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
