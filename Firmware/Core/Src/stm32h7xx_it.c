/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    stm32h7xx_it.c
 * @brief   Interrupt Service Routines.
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

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_it.h"

#include "main.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#if defined(HUIYA_PRODUCTION) || defined(HUIYA_DIAGNOSTICS) || \
    defined(HUIYA_PLAN_BENCH)
#include "board_safe.h"
#endif
#ifdef HUIYA_PRODUCTION
#include "fast_code.h"
#include "load_board.h"
#include "load_probe.h"
#include "motor_board.h"
#include "uart_board.h"
#endif
#ifdef HUIYA_DIAGNOSTICS
#include "diag_board.h"
#endif
#ifdef HUIYA_TIMING_PROFILE
#include "timing_profile.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
#ifdef HUIYA_PRODUCTION
// The FOC vector runs from ITCM. A section attribute on a
// declaration applies to the generated definition below.
HUIYA_FAST_CODE void ADC_IRQHandler(void);
HUIYA_FAST_CODE void TIM1_UP_IRQHandler(void);
HUIYA_FAST_CODE void TIM8_UP_TIM13_IRQHandler(void);
#endif

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
#if defined(HUIYA_PRODUCTION) || defined(HUIYA_DIAGNOSTICS) || \
    defined(HUIYA_PLAN_BENCH)
static _Noreturn void BoardFaultStop(void) {
  BoardSafeStop();
  for (;;) {
  }
}

void NMI_Handler(void) { BoardFaultStop(); }
void HardFault_Handler(void) { BoardFaultStop(); }
void MemManage_Handler(void) { BoardFaultStop(); }
void BusFault_Handler(void) { BoardFaultStop(); }
void UsageFault_Handler(void) { BoardFaultStop(); }
/* Default_Handler (startup_stm32h7a3xx.s) jumps here for any interrupt
 * without its own handler: outputs off, then the IWDG resets. */
void BoardUnexpectedIrq(void);
void BoardUnexpectedIrq(void) { BoardFaultStop(); }
#endif

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern TIM_HandleTypeDef htim6;

/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers          */
/******************************************************************************/

/******************************************************************************/
/* STM32H7xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32h7xx.s).                    */
/******************************************************************************/

/**
 * @brief This function handles DMA1 stream0 global interrupt.
 */
void DMA1_Stream0_IRQHandler(void) {
  /* USER CODE BEGIN DMA1_Stream0_IRQn 0 */
#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  /* DMA sources are disabled in this initialization-only firmware.
   * Implement LL completion/error flag handling before enabling them. */
  /* USER CODE END DMA1_Stream0_IRQn 0 */
  /* USER CODE BEGIN DMA1_Stream0_IRQn 1 */
#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
  /* USER CODE END DMA1_Stream0_IRQn 1 */
}

/**
 * @brief This function handles DMA1 stream1 global interrupt.
 */
void DMA1_Stream1_IRQHandler(void) {
  /* USER CODE BEGIN DMA1_Stream1_IRQn 0 */
#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  /* DMA sources are disabled; add LL completion/error handling before use. */
  /* USER CODE END DMA1_Stream1_IRQn 0 */
  /* USER CODE BEGIN DMA1_Stream1_IRQn 1 */
#if defined(HUIYA_PRODUCTION) && HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
  /* USER CODE END DMA1_Stream1_IRQn 1 */
}

/**
 * @brief This function handles DMA1 stream2 global interrupt.
 */
void DMA1_Stream2_IRQHandler(void) {
  /* USER CODE BEGIN DMA1_Stream2_IRQn 0 */
#ifdef HUIYA_PRODUCTION
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  UartBoardRxIrq();
  LoadBoardIsrEnd(kLoadIsrUart, &load_mark);
#endif
  /* Production delegates bounded flag handling to uart_board.
   */

  /* USER CODE END DMA1_Stream2_IRQn 0 */
  /* USER CODE BEGIN DMA1_Stream2_IRQn 1 */

  /* USER CODE END DMA1_Stream2_IRQn 1 */
}

/**
 * @brief This function handles DMA1 stream3 global interrupt.
 */
void DMA1_Stream3_IRQHandler(void) {
  /* USER CODE BEGIN DMA1_Stream3_IRQn 0 */
#ifdef HUIYA_PRODUCTION
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  UartBoardTxIrq();
  LoadBoardIsrEnd(kLoadIsrUart, &load_mark);
#endif
  /* Production delegates bounded flag handling to uart_board.
   */

  /* USER CODE END DMA1_Stream3_IRQn 0 */
  /* USER CODE BEGIN DMA1_Stream3_IRQn 1 */

  /* USER CODE END DMA1_Stream3_IRQn 1 */
}

/**
 * @brief This function handles ADC1 and ADC2 global interrupts.
 */
void ADC_IRQHandler(void) {
  /* USER CODE BEGIN ADC_IRQn 0 */
#ifdef HUIYA_PRODUCTION
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  MotorBoardAdcIrq();
  LoadBoardIsrEnd(kLoadIsrFoc, &load_mark);
#endif
#ifdef HUIYA_DIAGNOSTICS
  DiagBoardPwmAdcIrq();
#endif
#ifdef HUIYA_TIMING_PROFILE
  TimingProfileAdcIrq();
#endif
  /* Priority 4: no FreeRTOS API here, including ...FromISR calls.
   * Service both ADCs and clear JEOS/OVR/JQOVF before enabling sources. */
  /* ADC conversions and interrupt sources are disabled.
   * Add LL injected/regular/error flag handling before starting acquisition. */
  /* USER CODE END ADC_IRQn 0 */
  /* USER CODE BEGIN ADC_IRQn 1 */

  /* USER CODE END ADC_IRQn 1 */
}

/**
 * @brief This function handles EXTI line[9:5] interrupts.
 */
void EXTI9_5_IRQHandler(void) {
  /* USER CODE BEGIN EXTI9_5_IRQn 0 */

  /* USER CODE END EXTI9_5_IRQn 0 */
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_8) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_8);
    /* USER CODE BEGIN LL_EXTI_LINE_8 */

    /* USER CODE END LL_EXTI_LINE_8 */
  }
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_9) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_9);
    /* USER CODE BEGIN LL_EXTI_LINE_9 */

    /* USER CODE END LL_EXTI_LINE_9 */
  }
  /* USER CODE BEGIN EXTI9_5_IRQn 1 */

  /* USER CODE END EXTI9_5_IRQn 1 */
}

/**
 * @brief This function handles USART1 global interrupt.
 */
void USART1_IRQHandler(void) {
  /* USER CODE BEGIN USART1_IRQn 0 */
#ifdef HUIYA_PRODUCTION
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  UartBoardUsartIrq();
  LoadBoardIsrEnd(kLoadIsrUart, &load_mark);
#endif
  /* Production delegates bounded flag handling to uart_board.
   */

  /* USER CODE END USART1_IRQn 0 */
  /* USER CODE BEGIN USART1_IRQn 1 */

  /* USER CODE END USART1_IRQn 1 */
}

/**
 * @brief This function handles EXTI line[15:10] interrupts.
 */
void EXTI15_10_IRQHandler(void) {
  /* USER CODE BEGIN EXTI15_10_IRQn 0 */

  /* USER CODE END EXTI15_10_IRQn 0 */
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_10) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_10);
    /* USER CODE BEGIN LL_EXTI_LINE_10 */

    /* USER CODE END LL_EXTI_LINE_10 */
  }
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_11) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_11);
    /* USER CODE BEGIN LL_EXTI_LINE_11 */

    /* USER CODE END LL_EXTI_LINE_11 */
  }
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_14) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_14);
    /* USER CODE BEGIN LL_EXTI_LINE_14 */

    /* USER CODE END LL_EXTI_LINE_14 */
  }
  if (LL_EXTI_IsActiveFlag_0_31(LL_EXTI_LINE_15) != RESET) {
    LL_EXTI_ClearFlag_0_31(LL_EXTI_LINE_15);
    /* USER CODE BEGIN LL_EXTI_LINE_15 */

    /* USER CODE END LL_EXTI_LINE_15 */
  }
  /* USER CODE BEGIN EXTI15_10_IRQn 1 */

  /* USER CODE END EXTI15_10_IRQn 1 */
}

/**
 * @brief This function handles TIM6 global interrupt, DAC1_CH1 and DAC1_CH2
 * underrun error interrupts.
 */
void TIM6_DAC_IRQHandler(void) {
  /* USER CODE BEGIN TIM6_DAC_IRQn 0 */

  /* USER CODE END TIM6_DAC_IRQn 0 */
  HAL_TIM_IRQHandler(&htim6);
  /* USER CODE BEGIN TIM6_DAC_IRQn 1 */

  /* USER CODE END TIM6_DAC_IRQn 1 */
}

/* USER CODE BEGIN 1 */
#ifdef HUIYA_PRODUCTION
HUIYA_FAST_CODE static void PwmUpdateIrq(uint8_t side) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = LoadProbeStampRead(&DWT->CYCCNT);
#endif
  LoadIsrMark load_mark;
  LoadBoardIsrBegin(&load_mark);
  MotorBoardTimerIrq(side);
  LoadBoardIsrEnd(kLoadIsrPwm, &load_mark);
#if HUIYA_LOAD_PROBE
  LoadProbeIrqEnd(probe, &DWT->CYCCNT);
#endif
}
void TIM1_UP_IRQHandler(void) { PwmUpdateIrq(0); }
void TIM8_UP_TIM13_IRQHandler(void) { PwmUpdateIrq(1); }
#endif
#ifdef HUIYA_DIAGNOSTICS
void TIM1_UP_IRQHandler(void) { DiagBoardPwmTimerIrq(kDiagDriverLeft); }
void TIM8_UP_TIM13_IRQHandler(void) { DiagBoardPwmTimerIrq(kDiagDriverRight); }
#endif

/* USER CODE END 1 */
