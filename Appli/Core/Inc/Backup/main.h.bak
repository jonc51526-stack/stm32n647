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

#if defined ( __ICCARM__ )
#  define CMSE_NS_CALL  __cmse_nonsecure_call
#  define CMSE_NS_ENTRY __cmse_nonsecure_entry
#else
#  define CMSE_NS_CALL  __attribute((cmse_nonsecure_call))
#  define CMSE_NS_ENTRY __attribute((cmse_nonsecure_entry))
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32n6xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* Function pointer declaration in non-secure*/
#if defined ( __ICCARM__ )
typedef void (CMSE_NS_CALL *funcptr)(void);
#else
typedef void CMSE_NS_CALL (*funcptr)(void);
#endif

/* typedef for non-secure callback functions */
typedef funcptr funcptr_NS;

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
#define DIN2_Pin GPIO_PIN_6
#define DIN2_GPIO_Port GPIOQ
#define AIN1_Pin GPIO_PIN_1
#define AIN1_GPIO_Port GPIOC
#define CIN1_Pin GPIO_PIN_13
#define CIN1_GPIO_Port GPIOB
#define STBY_Pin GPIO_PIN_7
#define STBY_GPIO_Port GPIOH
#define PWMA_Pin GPIO_PIN_3
#define PWMA_GPIO_Port GPIOQ
#define DIN1_Pin GPIO_PIN_4
#define DIN1_GPIO_Port GPIOQ
#define PWMB_Pin GPIO_PIN_5
#define PWMB_GPIO_Port GPIOQ
#define BIN2_Pin GPIO_PIN_6
#define BIN2_GPIO_Port GPIOD
#define CIN2_Pin GPIO_PIN_1
#define CIN2_GPIO_Port GPIOQ
#define PWMC_Pin GPIO_PIN_7
#define PWMC_GPIO_Port GPIOQ
#define AIN2_Pin GPIO_PIN_2
#define AIN2_GPIO_Port GPIOF
#define PWMD_Pin GPIO_PIN_14
#define PWMD_GPIO_Port GPIOG
#define E3B_Pin GPIO_PIN_9
#define E3B_GPIO_Port GPIOA
#define E3B_EXTI_IRQn EXTI9_IRQn
#define E1B_Pin GPIO_PIN_1
#define E1B_GPIO_Port GPIOA
#define E1B_EXTI_IRQn EXTI1_IRQn
#define E4A_Pin GPIO_PIN_10
#define E4A_GPIO_Port GPIOA
#define E4A_EXTI_IRQn EXTI10_IRQn
#define E4B_Pin GPIO_PIN_11
#define E4B_GPIO_Port GPIOA
#define E4B_EXTI_IRQn EXTI11_IRQn
#define E2A_Pin GPIO_PIN_4
#define E2A_GPIO_Port GPIOB
#define E2A_EXTI_IRQn EXTI4_IRQn
#define BIN1_Pin GPIO_PIN_8
#define BIN1_GPIO_Port GPIOG
#define E3A_Pin GPIO_PIN_8
#define E3A_GPIO_Port GPIOA
#define E3A_EXTI_IRQn EXTI8_IRQn
#define E1A_Pin GPIO_PIN_0
#define E1A_GPIO_Port GPIOA
#define E1A_EXTI_IRQn EXTI0_IRQn
#define E2B_Pin GPIO_PIN_5
#define E2B_GPIO_Port GPIOB
#define E2B_EXTI_IRQn EXTI5_IRQn

/* USER CODE BEGIN Private defines */
#ifndef KEY0_Pin
#define KEY0_Pin GPIO_PIN_6
#define KEY0_GPIO_Port GPIOC
#endif

#ifndef KEY1_Pin
#define KEY1_Pin GPIO_PIN_1
#define KEY1_GPIO_Port GPIOD
#endif

#ifndef KEY2_Pin
#define KEY2_Pin GPIO_PIN_11
#define KEY2_GPIO_Port GPIOG
#endif

#ifndef KEY_UP_Pin
#define KEY_UP_Pin GPIO_PIN_13
#define KEY_UP_GPIO_Port GPIOC
#endif

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
