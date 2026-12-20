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
#include "stm32h7xx_hal.h"

#include "stm32h7xx_ll_adc.h"
#include "stm32h7xx_ll_dma.h"
#include "stm32h7xx_ll_i2c.h"
#include "stm32h7xx_ll_rcc.h"
#include "stm32h7xx_ll_spi.h"
#include "stm32h7xx_ll_tim.h"
#include "stm32h7xx_ll_usart.h"
#include "stm32h7xx_ll_system.h"
#include "stm32h7xx_ll_gpio.h"
#include "stm32h7xx_ll_exti.h"
#include "stm32h7xx_ll_bus.h"
#include "stm32h7xx_ll_cortex.h"
#include "stm32h7xx_ll_utils.h"
#include "stm32h7xx_ll_pwr.h"
#include "stm32h7xx_ll_hsem.h"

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
#define LINE_ADC_SCK_Pin LL_GPIO_PIN_2
#define LINE_ADC_SCK_GPIO_Port GPIOE
#define DRV_L_nCS_Pin LL_GPIO_PIN_3
#define DRV_L_nCS_GPIO_Port GPIOE
#define LINE_ADC_nCS_Pin LL_GPIO_PIN_4
#define LINE_ADC_nCS_GPIO_Port GPIOE
#define LINE_ADC_MISO_Pin LL_GPIO_PIN_5
#define LINE_ADC_MISO_GPIO_Port GPIOE
#define LINE_ADC_MOSI_Pin LL_GPIO_PIN_6
#define LINE_ADC_MOSI_GPIO_Port GPIOE
#define USER_BUTTON_Pin LL_GPIO_PIN_13
#define USER_BUTTON_GPIO_Port GPIOC
#define HSE_IN_Pin LL_GPIO_PIN_0
#define HSE_IN_GPIO_Port GPIOH
#define HSE_OUT_Pin LL_GPIO_PIN_1
#define HSE_OUT_GPIO_Port GPIOH
#define SENGI_Pin LL_GPIO_PIN_2
#define SENGI_GPIO_Port GPIOC
#define SENGO_Pin LL_GPIO_PIN_3
#define SENGO_GPIO_Port GPIOC
#define VBAT_MON_Pin LL_GPIO_PIN_0
#define VBAT_MON_GPIO_Port GPIOA
#define SUCTION_PWM_Pin LL_GPIO_PIN_1
#define SUCTION_PWM_GPIO_Port GPIOA
#define BUZZER_PWM_Pin LL_GPIO_PIN_2
#define BUZZER_PWM_GPIO_Port GPIOA
#define MOTOR_L_IU_Pin LL_GPIO_PIN_4
#define MOTOR_L_IU_GPIO_Port GPIOA
#define MOTOR_L_IV_Pin LL_GPIO_PIN_5
#define MOTOR_L_IV_GPIO_Port GPIOA
#define MOTOR_L_IW_Pin LL_GPIO_PIN_6
#define MOTOR_L_IW_GPIO_Port GPIOA
#define SENCI_Pin LL_GPIO_PIN_7
#define SENCI_GPIO_Port GPIOA
#define SENCO_Pin LL_GPIO_PIN_4
#define SENCO_GPIO_Port GPIOC
#define MOTOR_R_IU_Pin LL_GPIO_PIN_5
#define MOTOR_R_IU_GPIO_Port GPIOC
#define MOTOR_R_IV_Pin LL_GPIO_PIN_0
#define MOTOR_R_IV_GPIO_Port GPIOB
#define MOTOR_R_IW_Pin LL_GPIO_PIN_1
#define MOTOR_R_IW_GPIO_Port GPIOB
#define STATUS_LED_0_Pin LL_GPIO_PIN_2
#define STATUS_LED_0_GPIO_Port GPIOB
#define DRV_DRVOFF_Pin LL_GPIO_PIN_7
#define DRV_DRVOFF_GPIO_Port GPIOE
#define MOTOR_L_PWM_U_Pin LL_GPIO_PIN_9
#define MOTOR_L_PWM_U_GPIO_Port GPIOE
#define MOTOR_L_PWM_V_Pin LL_GPIO_PIN_11
#define MOTOR_L_PWM_V_GPIO_Port GPIOE
#define MOTOR_L_PWM_W_Pin LL_GPIO_PIN_13
#define MOTOR_L_PWM_W_GPIO_Port GPIOE
#define STATUS_LED_1_Pin LL_GPIO_PIN_14
#define STATUS_LED_1_GPIO_Port GPIOE
#define DRV_nSLEEP_Pin LL_GPIO_PIN_10
#define DRV_nSLEEP_GPIO_Port GPIOB
#define DRV_L_nFAULT_Pin LL_GPIO_PIN_12
#define DRV_L_nFAULT_GPIO_Port GPIOB
#define G_SEN_LED_Pin LL_GPIO_PIN_13
#define G_SEN_LED_GPIO_Port GPIOB
#define HALL_L_1_Pin LL_GPIO_PIN_8
#define HALL_L_1_GPIO_Port GPIOD
#define HALL_L_1_EXTI_IRQn EXTI9_5_IRQn
#define HALL_L_2_Pin LL_GPIO_PIN_9
#define HALL_L_2_GPIO_Port GPIOD
#define HALL_L_2_EXTI_IRQn EXTI9_5_IRQn
#define HALL_L_3_Pin LL_GPIO_PIN_10
#define HALL_L_3_GPIO_Port GPIOD
#define HALL_L_3_EXTI_IRQn EXTI15_10_IRQn
#define HALL_R_1_Pin LL_GPIO_PIN_11
#define HALL_R_1_GPIO_Port GPIOD
#define HALL_R_1_EXTI_IRQn EXTI15_10_IRQn
#define ENC_R_A_Pin LL_GPIO_PIN_12
#define ENC_R_A_GPIO_Port GPIOD
#define ENC_R_B_Pin LL_GPIO_PIN_13
#define ENC_R_B_GPIO_Port GPIOD
#define HALL_R_2_Pin LL_GPIO_PIN_14
#define HALL_R_2_GPIO_Port GPIOD
#define HALL_R_2_EXTI_IRQn EXTI15_10_IRQn
#define HALL_R_3_Pin LL_GPIO_PIN_15
#define HALL_R_3_GPIO_Port GPIOD
#define HALL_R_3_EXTI_IRQn EXTI15_10_IRQn
#define MOTOR_R_PWM_U_Pin LL_GPIO_PIN_6
#define MOTOR_R_PWM_U_GPIO_Port GPIOC
#define MOTOR_R_PWM_V_Pin LL_GPIO_PIN_7
#define MOTOR_R_PWM_V_GPIO_Port GPIOC
#define MOTOR_R_PWM_W_Pin LL_GPIO_PIN_8
#define MOTOR_R_PWM_W_GPIO_Port GPIOC
#define EXT_UART_TX_Pin LL_GPIO_PIN_9
#define EXT_UART_TX_GPIO_Port GPIOA
#define EXT_UART_RX_Pin LL_GPIO_PIN_10
#define EXT_UART_RX_GPIO_Port GPIOA
#define L_SEN_LED_Pin LL_GPIO_PIN_11
#define L_SEN_LED_GPIO_Port GPIOA
#define C_SEN_LED_Pin LL_GPIO_PIN_12
#define C_SEN_LED_GPIO_Port GPIOA
#define SWDIO_Pin LL_GPIO_PIN_13
#define SWDIO_GPIO_Port GPIOA
#define SWCLK_Pin LL_GPIO_PIN_14
#define SWCLK_GPIO_Port GPIOA
#define STATUS_LED_2_Pin LL_GPIO_PIN_15
#define STATUS_LED_2_GPIO_Port GPIOA
#define AUX_SPI_SCK_Pin LL_GPIO_PIN_10
#define AUX_SPI_SCK_GPIO_Port GPIOC
#define AUX_SPI_MISO_Pin LL_GPIO_PIN_11
#define AUX_SPI_MISO_GPIO_Port GPIOC
#define AUX_SPI_MOSI_Pin LL_GPIO_PIN_12
#define AUX_SPI_MOSI_GPIO_Port GPIOC
#define DRV_R_nCS_Pin LL_GPIO_PIN_3
#define DRV_R_nCS_GPIO_Port GPIOD
#define DISP_RESH_Pin LL_GPIO_PIN_5
#define DISP_RESH_GPIO_Port GPIOD
#define DRV_INL_EN_Pin LL_GPIO_PIN_6
#define DRV_INL_EN_GPIO_Port GPIOD
#define SWO_Pin LL_GPIO_PIN_3
#define SWO_GPIO_Port GPIOB
#define ENC_L_A_Pin LL_GPIO_PIN_4
#define ENC_L_A_GPIO_Port GPIOB
#define ENC_L_B_Pin LL_GPIO_PIN_5
#define ENC_L_B_GPIO_Port GPIOB
#define EXT_3V3_EN_Pin LL_GPIO_PIN_7
#define EXT_3V3_EN_GPIO_Port GPIOB
#define DISP_SCL_Pin LL_GPIO_PIN_8
#define DISP_SCL_GPIO_Port GPIOB
#define DISP_SDA_Pin LL_GPIO_PIN_9
#define DISP_SDA_GPIO_Port GPIOB
#define DRV_R_nFAULT_Pin LL_GPIO_PIN_0
#define DRV_R_nFAULT_GPIO_Port GPIOE
#define IMU_nCS_Pin LL_GPIO_PIN_1
#define IMU_nCS_GPIO_Port GPIOE

/* USER CODE BEGIN Private defines */

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
