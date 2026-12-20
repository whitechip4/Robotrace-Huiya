#include "diag_board.h"

#include <string.h>

#include "main.h"
#include "adc_trigger.h"
#include "pwm_window.h"

// Reserved Flash regions from toolchain/huiya_flash.ld. The
// linker asserts pin them to 0x080FC000 (16 KiB, bank 1) and 0x08100000
// (1 MiB, bank 2).
extern const uint8_t __flash_param_start__[];
extern const uint8_t __flash_store_start__[];

enum { kImuMaxBytes = 16, kI2cMaxBytes = 32, kAdsFrames = 18 };
static const size_t kBytesPerCall = 16;
static const uint32_t kImuWaitMs = 1;
static const uint32_t kImuTimeoutMs = 20;
static const uint32_t kStartupTimeoutUs = 20000;
static const uint32_t kSpiFrameTimeoutUs = 20;
static const uint32_t kChipSelectSetupCycles = 32;
static const uint32_t kAdcTimeoutUs = 60;
static const uint32_t kLineSettleUs = 100;
static const uint32_t kLineCsHighUs = 11;
// Settle test: CS low to CS low near the production frame
// (31 SCK, 1.984 us, sensor_board.h), and the last part of the settle waited
// in place so the scan starts at the settle end, not at the next loop pass.
static const uint32_t kLineBurstFrameUs = 2;
static const uint32_t kLineBurstLeadUs = 100;
static const uint32_t kLineTimeoutMs = 20;
// ADS7953 manual mode, program range/GPIO, Range 2 (2 x 2.048 V), DI4 = 0 so
// SDO starts with the channel address of the returned conversion.
static const uint16_t kAdsManualRange2 = 0x1840;
static const uint32_t kI2cTimeoutMs = 20;
static const uint32_t kBuzzerMinHz = 100;
static const uint32_t kBuzzerMaxHz = 10000;
static const uint32_t kSpiErrors =
    SPI_SR_MODF | SPI_SR_OVR | SPI_SR_UDR | SPI_SR_TIFRE;
// Duty limits in 1/10000: the CH4 trigger samples near the counter peak, where
// the low-side FETs must conduct for the DRV8316C current sense.
static const uint32_t kZeroObservationDelayUs = 100;
static const uint32_t kZeroObservationLimitUs = 100000;
static const uint32_t kZeroSequenceDeadlineUs = 5000;
static const uint32_t kMotorDutyMin = 3000;
static const uint32_t kMotorDutyMax = 7000;

typedef enum { kImuIdle, kImuSetup, kImuTransfer, kImuHold } ImuPhase;
typedef enum { kLineIdle, kLineSettle, kLineFrames, kLineMarkers } LinePhase;

typedef struct {
  uint32_t cr1;
  uint32_t cr2;
  uint32_t cfg1;
  uint32_t cfg2;
  uint32_t crc_poly;
  uint32_t i2s_cfg;
} SpiProfile;

typedef struct {
  ADC_TypeDef* adc;
  uint32_t channel;
} AnalogInput;

static const AnalogInput kAnalogInputs[kDiagAnalogCount] = {
    {ADC1, LL_ADC_CHANNEL_16}, {ADC1, LL_ADC_CHANNEL_18},
    {ADC1, LL_ADC_CHANNEL_19}, {ADC1, LL_ADC_CHANNEL_3},
    {ADC2, LL_ADC_CHANNEL_8},  {ADC2, LL_ADC_CHANNEL_9},
    {ADC2, LL_ADC_CHANNEL_5},  {ADC1, LL_ADC_CHANNEL_7},
    {ADC1, LL_ADC_CHANNEL_4},  {ADC2, LL_ADC_CHANNEL_0},
    {ADC2, LL_ADC_CHANNEL_1}};

// TIM1/TIM8 CH1..3 drive INHA..C of the left/right DRV8316C (3x PWM); their
// CH5 TRGO2 starts the injected U/V/W current conversion on ADC1/ADC2.
typedef struct {
  TIM_TypeDef* tim;
  ADC_TypeDef* adc;
  GPIO_TypeDef* ports[3];
  uint32_t pins[3];
} MotorBridge;

static const MotorBridge kMotorBridges[2] = {
    {TIM1,
     ADC1,
     {MOTOR_L_PWM_U_GPIO_Port, MOTOR_L_PWM_V_GPIO_Port,
      MOTOR_L_PWM_W_GPIO_Port},
     {MOTOR_L_PWM_U_Pin, MOTOR_L_PWM_V_Pin, MOTOR_L_PWM_W_Pin}},
    {TIM8,
     ADC2,
     {MOTOR_R_PWM_U_GPIO_Port, MOTOR_R_PWM_V_GPIO_Port,
      MOTOR_R_PWM_W_GPIO_Port},
     {MOTOR_R_PWM_U_Pin, MOTOR_R_PWM_V_Pin, MOTOR_R_PWM_W_Pin}}};

static ImuPhase imu_phase;
static SpiProfile spi_profile;
static uint32_t imu_started_ms;
static uint32_t imu_hold_ms;
static size_t imu_size;
static size_t imu_tx_count;
static size_t imu_rx_count;
static uint8_t imu_tx[kImuMaxBytes];
static uint8_t imu_rx[kImuMaxBytes];
static LinePhase line_phase;
static uint32_t line_settle_us = 100;
static bool line_burst;
static uint8_t line_frame;
static uint8_t line_marker;
static uint32_t line_started_ms;
static uint32_t line_mark;
static uint32_t line_led;  // Cycles just before the LED switch.
static DiagBoardLineScan line_scan;
static uint8_t i2c_data[kI2cMaxBytes];
static size_t i2c_size;
static size_t i2c_sent;
static uint32_t i2c_started_ms;
static bool i2c_active;
static uint32_t cycles_per_us = 1;
static bool analog_ready;
static bool motor_running[2];
static bool bridge_running[2];
static uint32_t uart_errors;
static uint32_t clock_cycles, clock_us, clock_remainder;
static bool zero_observe_active, zero_observe_pending;
static uint8_t observe_side;
static bool ObserveFaultHigh(void) {
  return observe_side == kDiagDriverLeft
             ? LL_GPIO_IsInputPinSet(DRV_L_nFAULT_GPIO_Port,
                                     DRV_L_nFAULT_Pin) != 0U
             : LL_GPIO_IsInputPinSet(DRV_R_nFAULT_GPIO_Port,
                                     DRV_R_nFAULT_Pin) != 0U;
}
static uint32_t zero_observe_started, zero_capture_us, zero_generation;

static volatile bool pwm_observe_active;
static volatile uint32_t pwm_fault;
static uint32_t pwm_started_cycles, pwm_last_cycles, pwm_duration_cycles;
static uint32_t pwm_update_generation, pwm_sample_update;
static uint32_t pwm_active_compare[3], pwm_loaded_compare[3],
    pwm_requested_compare[3];
static uint16_t pwm_offsets[3];
static volatile DiagBoardPwmObservation pwm_observation;
static uint32_t pwm_consumed_generation;
static const uint32_t kPwmMissingUs = 100;
static const uint32_t kPwmMaximumDurationUs = 11000000;
static const uint32_t kPwmRawTripCodes = 745;  // 1 A at 0.6 V/A, 3.3 V/4095.
static const uint32_t kPwmPeriodCycles = 14000;
// CCR5 6580 (PWM2, TRGO2) falls at phase 7420 on the down-count: pwm_window.h.
static const uint32_t kPwmTriggerTicks = kPwmTriggerPhase;
static const uint32_t kPwmSpacingTicks = 5600;  // CCR4, starts TIM8

uint32_t DiagBoardMotorNowUs(void) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  const uint32_t cycles = DWT->CYCCNT;
  const uint32_t delta = cycles - clock_cycles;
  clock_cycles = cycles;
  // Called every superloop iteration, including while idle, so DWT wrap is
  // accumulated before one complete cycle-counter revolution is lost.
  clock_us += delta / cycles_per_us;
  const uint32_t remainder = clock_remainder + delta % cycles_per_us;
  clock_us += remainder / cycles_per_us;
  clock_remainder = remainder % cycles_per_us;
  const uint32_t result = clock_us;
  __set_PRIMASK(mask);
  return result;
}

static uint32_t Cycles(void) { return DWT->CYCCNT; }

static bool Elapsed(uint32_t since, uint32_t us) {
  return (uint32_t)(Cycles() - since) >= us * cycles_per_us;
}

static void Write(GPIO_TypeDef* port, uint32_t pin, bool high) {
  if (high) {
    LL_GPIO_SetOutputPin(port, pin);
  } else {
    LL_GPIO_ResetOutputPin(port, pin);
  }
}

static void DeselectAll(void) {
  LL_GPIO_SetOutputPin(DRV_L_nCS_GPIO_Port, DRV_L_nCS_Pin);
  LL_GPIO_SetOutputPin(DRV_R_nCS_GPIO_Port, DRV_R_nCS_Pin);
  LL_GPIO_SetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
  LL_GPIO_SetOutputPin(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin);
}

static void LowOutput(GPIO_TypeDef* port, uint32_t pin) {
  LL_GPIO_ResetOutputPin(port, pin);
  LL_GPIO_SetPinMode(port, pin, LL_GPIO_MODE_OUTPUT);
}

static void SetSensorLeds(uint8_t leds) {
  Write(L_SEN_LED_GPIO_Port, L_SEN_LED_Pin, (leds & kDiagLedLine) != 0U);
  Write(C_SEN_LED_GPIO_Port, C_SEN_LED_Pin, (leds & kDiagLedCorner) != 0U);
  Write(G_SEN_LED_GPIO_Port, G_SEN_LED_Pin, (leds & kDiagLedGoal) != 0U);
}

static void ResetSpi(void) {
  LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_SPI3);
  LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_SPI3);
}

static void RestoreSpi(void) {
  // CS rises before reset, so a timed-out or aborted frame cannot be accepted
  // as another command. Reset drains hardware state without waiting for EOT.
  LL_GPIO_SetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
  ResetSpi();
  // The saved idle CR1 has SPE/CSTART clear. Restore SSI before MASTER:
  // otherwise H7 latches MODF and clears MASTER even with SPE disabled.
  LL_SPI_WriteReg(SPI3, CR1, spi_profile.cr1);
  SPI3->CR2 = spi_profile.cr2;
  SPI3->CFG1 = spi_profile.cfg1;
  LL_SPI_WriteReg(SPI3, CFG2, spi_profile.cfg2);
  SPI3->CRCPOLY = spi_profile.crc_poly;
  SPI3->I2SCFGR = spi_profile.i2s_cfg;
  imu_phase = kImuIdle;
}

static void ResetI2c(void) {
  // Software reset: PE stays low for at least three APB cycles (RM0455).
  LL_I2C_Disable(I2C1);
  for (int i = 0; i < 3; ++i) {
    (void)LL_I2C_IsEnabled(I2C1);
  }
  LL_I2C_Enable(I2C1);
  i2c_active = false;
}

static void StopBuzzer(void) {
  LL_TIM_DisableAllOutputs(TIM15);
  TIM15->CCER = 0;
  LL_TIM_DisableCounter(TIM15);
  LowOutput(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin);
}

static bool SpiIdle(SPI_TypeDef* spi) {
  return LL_SPI_IsEnabled(spi) == 0U && (spi->CR1 & SPI_CR1_CSTART) == 0U &&
         spi->IER == 0U &&
         (spi->CFG1 & (SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN)) == 0U;
}

// One full-duplex 16-bit frame with CS asserted around it. CS changes only
// while SPE keeps SCK at its idle level. The caller owns pacing between
// frames; this waits at most 20 us for the 1-4 us frame itself.
static bool Transfer16(SPI_TypeDef* spi, GPIO_TypeDef* port, uint32_t pin,
                       uint16_t command, uint16_t* response) {
  LL_SPI_SetTransferSize(spi, 1);
  LL_SPI_SetInternalSSLevel(spi, LL_SPI_SS_LEVEL_HIGH);
  LL_SPI_Enable(spi);
  LL_GPIO_ResetOutputPin(port, pin);
  const uint32_t selected = Cycles();
  while ((uint32_t)(Cycles() - selected) < kChipSelectSetupCycles) {
  }
  LL_SPI_TransmitData16(spi, command);
  LL_SPI_StartMasterTransfer(spi);
  const uint32_t started = Cycles();
  while (LL_SPI_IsActiveFlag_EOT(spi) == 0U &&
         !Elapsed(started, kSpiFrameTimeoutUs)) {
  }
  const bool ok = LL_SPI_IsActiveFlag_EOT(spi) != 0U &&
                  LL_SPI_IsActiveFlag_RXP(spi) != 0U &&
                  (spi->SR & kSpiErrors) == 0U;
  uint16_t word = 0;
  if (ok) {
    word = LL_SPI_ReceiveData16(spi);
  }
  LL_GPIO_SetOutputPin(port, pin);
  LL_SPI_ClearFlag_EOT(spi);
  LL_SPI_ClearFlag_TXTF(spi);
  LL_SPI_Disable(spi);
  if (ok) {
    *response = word;
  }
  return ok;
}

static bool StartAnalog(ADC_TypeDef* adc) {
  // The generated initializer configures but never enables or calibrates.
  if (LL_ADC_IsEnabled(adc) != 0U) {
    return false;
  }
  LL_ADC_StartCalibration(adc, LL_ADC_CALIB_OFFSET_LINEARITY,
                          LL_ADC_SINGLE_ENDED);
  const uint32_t calibration = Cycles();
  while (LL_ADC_IsCalibrationOnGoing(adc) != 0U) {
    if (Elapsed(calibration, kStartupTimeoutUs)) {
      return false;
    }
  }
  // Software reads replace the generated DMA transfer; no DMA stream runs.
  LL_ADC_REG_SetDataTransferMode(adc, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_ClearFlag_ADRDY(adc);
  LL_ADC_Enable(adc);
  const uint32_t enable = Cycles();
  while (LL_ADC_IsActiveFlag_ADRDY(adc) == 0U) {
    if (Elapsed(enable, kStartupTimeoutUs)) {
      return false;
    }
  }
  return true;
}

void DiagBoardInit(void) {
  DiagBoardSafe();
  uart_errors = 0;
  // These diagnostic sources are polled only. In particular a disconnected
  // Hall harness must not consume CPU in the generated EXTI handlers.
  NVIC_DisableIRQ(EXTI9_5_IRQn);
  NVIC_DisableIRQ(EXTI15_10_IRQn);
  NVIC_DisableIRQ(USART1_IRQn);
  LL_USART_DisableDMAReq_RX(USART1);
  LL_USART_DisableDMAReq_TX(USART1);
  LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_EnableCounter(TIM3);
  LL_TIM_EnableCounter(TIM4);
  // DWT is the only microsecond clock; HAL_GetTick has 1 ms resolution.
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cycles_per_us = SystemCoreClock / 1000000U;
  if (cycles_per_us == 0U) {
    cycles_per_us = 1U;
  }
  clock_cycles = Cycles();
  clock_us = clock_remainder = 0;
  analog_ready = StartAnalog(ADC1);
  analog_ready = StartAnalog(ADC2) && analog_ready;
}

void DiagBoardSafe(void) {
  pwm_observe_active = false;
  TIM1->DIER &= ~TIM_DIER_UIE;
  TIM8->DIER &= ~TIM_DIER_UIE;
  ADC1->IER &= ~ADC_IER_JEOSIE;
  ADC2->IER &= ~ADC_IER_JEOSIE;
  TIM1->SR &= ~TIM_SR_UIF;
  TIM8->SR &= ~TIM_SR_UIF;
  // Assert the external inhibit before disabling any bridge input or timer.
  LL_GPIO_SetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_SetPinMode(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin, LL_GPIO_MODE_OUTPUT);
  LowOutput(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  LowOutput(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin);
  LL_TIM_DisableAllOutputs(TIM1);
  LL_TIM_DisableAllOutputs(TIM8);
  LL_TIM_DisableAllOutputs(TIM15);
  TIM1->CCER = 0;
  TIM8->CCER = 0;
  TIM2->CCER = 0;
  TIM15->CCER = 0;
  LL_TIM_DisableCounter(TIM1);
  LL_TIM_DisableCounter(TIM8);
  LL_TIM_DisableCounter(TIM2);
  LL_TIM_DisableCounter(TIM15);
  // GPIO low removes any dependence on timer idle/alternate-function levels.
  LowOutput(MOTOR_L_PWM_U_GPIO_Port, MOTOR_L_PWM_U_Pin);
  LowOutput(MOTOR_L_PWM_V_GPIO_Port, MOTOR_L_PWM_V_Pin);
  LowOutput(MOTOR_L_PWM_W_GPIO_Port, MOTOR_L_PWM_W_Pin);
  LowOutput(MOTOR_R_PWM_U_GPIO_Port, MOTOR_R_PWM_U_Pin);
  LowOutput(MOTOR_R_PWM_V_GPIO_Port, MOTOR_R_PWM_V_Pin);
  LowOutput(MOTOR_R_PWM_W_GPIO_Port, MOTOR_R_PWM_W_Pin);
  LowOutput(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
  StopBuzzer();
  LowOutput(EXT_3V3_EN_GPIO_Port, EXT_3V3_EN_Pin);
  LowOutput(DISP_RESH_GPIO_Port, DISP_RESH_Pin);
  SetSensorLeds(0);
  DiagBoardSetLeds(0);
  for (size_t side = 0; side < 2U; ++side) {
    if (LL_ADC_INJ_IsConversionOngoing(kMotorBridges[side].adc) != 0U) {
      LL_ADC_INJ_StopConversion(kMotorBridges[side].adc);
    }
    motor_running[side] = false;
    bridge_running[side] = false;
  }
  zero_observe_active = zero_observe_pending = false;
  line_phase = kLineIdle;
  line_settle_us = kLineSettleUs;
  line_burst = false;
  if (i2c_active) {
    ResetI2c();
  }
  if (imu_phase != kImuIdle) {
    RestoreSpi();
  }
  DeselectAll();
}

void DiagBoardReadInputs(DiagBoardInputs* output) {
  if (output == NULL) {
    return;
  }
  DiagBoardInputs next = {0};
  next.button_high =
      LL_GPIO_IsInputPinSet(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) != 0;
  next.fault_left_high =
      LL_GPIO_IsInputPinSet(DRV_L_nFAULT_GPIO_Port, DRV_L_nFAULT_Pin) != 0;
  next.fault_right_high =
      LL_GPIO_IsInputPinSet(DRV_R_nFAULT_GPIO_Port, DRV_R_nFAULT_Pin) != 0;
  // Snapshot one GPIO port so the six Hall bits are read at the same instant.
  const uint32_t halls = GPIOD->IDR;
  next.hall_left = (uint8_t)(((halls & HALL_L_1_Pin) != 0 ? 1U : 0U) |
                             ((halls & HALL_L_2_Pin) != 0 ? 2U : 0U) |
                             ((halls & HALL_L_3_Pin) != 0 ? 4U : 0U));
  next.hall_right = (uint8_t)(((halls & HALL_R_1_Pin) != 0 ? 1U : 0U) |
                              ((halls & HALL_R_2_Pin) != 0 ? 2U : 0U) |
                              ((halls & HALL_R_3_Pin) != 0 ? 4U : 0U));
  next.encoder_left = (uint16_t)LL_TIM_GetCounter(TIM3);
  next.encoder_right = (uint16_t)LL_TIM_GetCounter(TIM4);
  next.uart_errors = uart_errors;
  *output = next;
}

static bool PinActive(GPIO_TypeDef* port, uint32_t pin) {
  return LL_GPIO_IsOutputPinSet(port, pin) != 0U ||
         LL_GPIO_GetPinMode(port, pin) != LL_GPIO_MODE_OUTPUT;
}

static bool AdvancedTimerActive(const TIM_TypeDef* tim) {
  return (tim->CR1 & TIM_CR1_CEN) != 0U || tim->CCER != 0U ||
         (tim->BDTR & TIM_BDTR_MOE) != 0U;
}

static uint32_t Outputs(void) {
  uint32_t outputs = 0;
  if (LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) != 0U) {
    outputs |= kDiagOutputDriverAwake;
  }
  if (LL_GPIO_IsOutputPinSet(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) == 0U ||
      LL_GPIO_GetPinMode(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) !=
          LL_GPIO_MODE_OUTPUT ||
      PinActive(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin)) {
    outputs |= kDiagOutputDriverEnabled;
  }
  if (bridge_running[kDiagDriverLeft] || AdvancedTimerActive(TIM1) ||
      PinActive(MOTOR_L_PWM_U_GPIO_Port, MOTOR_L_PWM_U_Pin) ||
      PinActive(MOTOR_L_PWM_V_GPIO_Port, MOTOR_L_PWM_V_Pin) ||
      PinActive(MOTOR_L_PWM_W_GPIO_Port, MOTOR_L_PWM_W_Pin)) {
    outputs |= kDiagOutputMotorLeft;
  }
  if (bridge_running[kDiagDriverRight] || AdvancedTimerActive(TIM8) ||
      PinActive(MOTOR_R_PWM_U_GPIO_Port, MOTOR_R_PWM_U_Pin) ||
      PinActive(MOTOR_R_PWM_V_GPIO_Port, MOTOR_R_PWM_V_Pin) ||
      PinActive(MOTOR_R_PWM_W_GPIO_Port, MOTOR_R_PWM_W_Pin)) {
    outputs |= kDiagOutputMotorRight;
  }
  // TIM2 is a general-purpose timer without BDTR.
  if ((TIM2->CR1 & TIM_CR1_CEN) != 0U || TIM2->CCER != 0U ||
      PinActive(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin)) {
    outputs |= kDiagOutputSuction;
  }
  if (AdvancedTimerActive(TIM15) ||
      PinActive(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin)) {
    outputs |= kDiagOutputBuzzer;
  }
  if (LL_GPIO_IsOutputPinSet(L_SEN_LED_GPIO_Port, L_SEN_LED_Pin) != 0U ||
      LL_GPIO_IsOutputPinSet(C_SEN_LED_GPIO_Port, C_SEN_LED_Pin) != 0U ||
      LL_GPIO_IsOutputPinSet(G_SEN_LED_GPIO_Port, G_SEN_LED_Pin) != 0U) {
    outputs |= kDiagOutputSensorLeds;
  }
  if (LL_GPIO_IsOutputPinSet(DISP_RESH_GPIO_Port, DISP_RESH_Pin) != 0U) {
    outputs |= kDiagOutputDisplay;
  }
  if (LL_GPIO_IsOutputPinSet(EXT_3V3_EN_GPIO_Port, EXT_3V3_EN_Pin) != 0U) {
    outputs |= kDiagOutputExternalPower;
  }
  return outputs;
}

void DiagBoardReadInfo(DiagBoardInfo* output) {
  if (output == NULL) {
    return;
  }
  DiagBoardInfo next = {0};
  next.uid[0] = LL_GetUID_Word0();
  next.uid[1] = LL_GetUID_Word1();
  next.uid[2] = LL_GetUID_Word2();
  next.device_id = DBGMCU->IDCODE;
  next.flash_kib = LL_GetFlashSize();
  next.core_hz = SystemCoreClock;
  next.outputs = Outputs();
  next.safe_outputs = next.outputs == 0U;
  *output = next;
}

void DiagBoardSetLeds(uint8_t mask) {
  GPIO_TypeDef* const ports[] = {STATUS_LED_0_GPIO_Port, STATUS_LED_1_GPIO_Port,
                                 STATUS_LED_2_GPIO_Port};
  const uint32_t pins[] = {STATUS_LED_0_Pin, STATUS_LED_1_Pin,
                           STATUS_LED_2_Pin};
  for (size_t i = 0; i < sizeof(pins) / sizeof(pins[0]); ++i) {
    Write(ports[i], pins[i], (mask & (1U << i)) != 0);
  }
}

static bool StartBuzzer(uint32_t hz) {
  // TIM15 counts SystemCoreClock / (PSC + 1); the generated PSC gives 1 MHz.
  const uint32_t period = SystemCoreClock / (TIM15->PSC + 1U) / hz;
  if (period < 2U || period > 65536U) {
    return false;
  }
  StopBuzzer();
  LL_TIM_SetAutoReload(TIM15, period - 1U);
  LL_TIM_OC_SetCompareCH1(TIM15, period / 2U);
  LL_TIM_SetCounter(TIM15, 0);
  LL_TIM_GenerateEvent_UPDATE(TIM15);
  LL_TIM_CC_EnableChannel(TIM15, LL_TIM_CHANNEL_CH1);
  LL_TIM_EnableAllOutputs(TIM15);
  LL_GPIO_SetPinMode(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin,
                     LL_GPIO_MODE_ALTERNATE);
  LL_TIM_EnableCounter(TIM15);
  return true;
}

#ifdef HUIYA_SUCTION_TEST
bool DiagBoardSetSuctionTest(bool enabled) {
  const uint32_t kCompareTicks = 1400;
  TIM2->CCER = 0;
  LL_TIM_DisableCounter(TIM2);
  LowOutput(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
  LL_TIM_OC_SetCompareCH2(TIM2, 0);
  if (!enabled) {
    return true;
  }
  if (TIM2->PSC != 0U || TIM2->ARR != 13999U) {
    return false;
  }
  // 280 MHz / 14000 = 20 kHz; 1400 / 14000 = exactly 10%.
  LL_TIM_OC_SetCompareCH2(TIM2, kCompareTicks);
  LL_TIM_SetCounter(TIM2, 0);
  LL_TIM_GenerateEvent_UPDATE(TIM2);
  LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH2);
  LL_GPIO_SetPinMode(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin,
                     LL_GPIO_MODE_ALTERNATE);
  LL_TIM_EnableCounter(TIM2);
  return true;
}
#endif

bool DiagBoardSetOutput(DiagBoardOutput output, uint32_t value) {
  switch (output) {
    case kDiagSetSuctionPercent:
      // Do not allow a diagnostic command to raise the requested 2% duty.
      if (value != 0U &&
          (value != 2U || TIM2->PSC != 0U || TIM2->ARR != 13999U)) {
        return false;
      }
      TIM2->CCER = 0;
      LL_TIM_DisableCounter(TIM2);
      LowOutput(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin);
      // 280 of 14000 ticks (ARR 13999, PSC 0) = the fixed 2% at 20 kHz.
      LL_TIM_OC_SetCompareCH2(TIM2, value == 0U ? 0U : 280U);
      LL_TIM_SetCounter(TIM2, 0);
      LL_TIM_GenerateEvent_UPDATE(TIM2);
      if (value != 0U) {
        LL_TIM_CC_EnableChannel(TIM2, LL_TIM_CHANNEL_CH2);
        LL_GPIO_SetPinMode(SUCTION_PWM_GPIO_Port, SUCTION_PWM_Pin,
                           LL_GPIO_MODE_ALTERNATE);
        LL_TIM_EnableCounter(TIM2);
      }
      return true;
    case kDiagSetDriverAwake:
      // Waking powers driver logic only; DRVOFF high keeps every FET off.
      if (value > 1U ||
          LL_GPIO_IsOutputPinSet(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) == 0U) {
        return false;
      }
      Write(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin, value != 0U);
      return true;
    case kDiagSetBuzzerHz:
      if (value == 0U) {
        StopBuzzer();
        return true;
      }
      return value >= kBuzzerMinHz && value <= kBuzzerMaxHz &&
             StartBuzzer(value);
    case kDiagSetDisplayReset:
      if (value > 1U) {
        return false;
      }
      Write(DISP_RESH_GPIO_Port, DISP_RESH_Pin, value != 0U);
      return true;
    case kDiagSetExternalPower:
      if (value > 1U) {
        return false;
      }
      Write(EXT_3V3_EN_GPIO_Port, EXT_3V3_EN_Pin, value != 0U);
      return true;
    default:
      return false;
  }
}

bool DiagBoardReadAnalog(DiagAnalogChannel channel, uint16_t* code) {
  if (!analog_ready || code == NULL ||
      (uint32_t)channel >= (uint32_t)kDiagAnalogCount) {
    return false;
  }
  ADC_TypeDef* const adc = kAnalogInputs[channel].adc;
  if (LL_ADC_REG_IsConversionOngoing(adc) != 0U) {
    return false;
  }
  LL_ADC_REG_SetSequencerLength(adc, LL_ADC_REG_SEQ_SCAN_DISABLE);
  LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1,
                               kAnalogInputs[channel].channel);
  LL_ADC_ClearFlag_EOC(adc);
  LL_ADC_ClearFlag_EOS(adc);
  LL_ADC_ClearFlag_OVR(adc);
  LL_ADC_REG_StartConversion(adc);
  const uint32_t started = Cycles();
  while (LL_ADC_IsActiveFlag_EOC(adc) == 0U) {
    if (Elapsed(started, kAdcTimeoutUs)) {
      LL_ADC_REG_StopConversion(adc);
      return false;
    }
  }
  *code = (uint16_t)LL_ADC_REG_ReadConversionData12(adc);
  return true;
}

static bool LineBusReady(void) {
  return SpiIdle(SPI4) && (SPI4->CFG1 & SPI_CFG1_DSIZE) == 15U &&
         (SPI4->CFG2 & (SPI_CFG2_CPHA | SPI_CFG2_CPOL)) == 0U;
}

static DiagBoardStatus StopLine(DiagBoardStatus status) {
  SetSensorLeds(0);
  line_phase = kLineIdle;
  line_settle_us = kLineSettleUs;
  line_burst = false;
  return status;
}

bool DiagBoardLineSettle(uint32_t settle_us) {
  if (line_phase != kLineIdle ||
      (settle_us != 20U && settle_us != 30U && settle_us != 50U &&
       settle_us != 100U && settle_us != 300U && settle_us != 1000U)) {
    return false;
  }
  line_settle_us = settle_us;
  line_burst = true;
  return true;
}

// Time since line_led in 0.1 us, rounded up.
static uint16_t Since01Us(void) {
  const uint64_t tenths =
      ((uint64_t)(uint32_t)(Cycles() - line_led) * 10U + cycles_per_us - 1U) /
      cycles_per_us;
  return tenths > UINT16_MAX ? UINT16_MAX : (uint16_t)tenths;
}

// One ADS7953 frame of the scan; false on a bus failure.
static bool LineFrame(void) {
  const uint32_t channel = line_frame < kDiagLineChannels ? line_frame : 0U;
  uint16_t word = 0;
  if (!LineBusReady() ||
      !Transfer16(SPI4, LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin,
                  (uint16_t)(kAdsManualRange2 | (channel << 7)), &word)) {
    return false;
  }
  // Manual mode returns the channel programmed two frames earlier, sampled
  // at this frame's CS fall.
  if (line_frame >= 2U) {
    const uint32_t expected = line_frame - 2U;
    line_scan.line[expected] = (uint16_t)(word & 0x0fffU);
    line_scan.sample_01us[expected] = Since01Us();
    if ((uint32_t)(word >> 12) != expected) {
      line_scan.channel_errors =
          (uint16_t)(line_scan.channel_errors | (1U << expected));
    }
  }
  ++line_frame;
  return true;
}

// Starts one marker conversion, as DiagBoardReadAnalog but without waiting.
static bool MarkerStart(uint32_t marker) {
  const AnalogInput* const input =
      &kAnalogInputs[(uint32_t)kDiagAnalogMarkerCi + marker];
  if (LL_ADC_REG_IsConversionOngoing(input->adc) != 0U) {
    return false;
  }
  LL_ADC_REG_SetSequencerLength(input->adc, LL_ADC_REG_SEQ_SCAN_DISABLE);
  LL_ADC_REG_SetSequencerRanks(input->adc, LL_ADC_REG_RANK_1, input->channel);
  LL_ADC_ClearFlag_EOC(input->adc);
  LL_ADC_ClearFlag_EOS(input->adc);
  LL_ADC_ClearFlag_OVR(input->adc);
  LL_ADC_REG_StartConversion(input->adc);
  return true;
}

// CI then CO on ADC1 and GI then GO on ADC2, as the two-rank sequences of the
// production scan. pending[side] is the marker converting there, or
// kDiagMarkerChannels when that side is done.
static bool MarkersStep(uint32_t pending[2]) {
  for (size_t side = 0; side < 2U; ++side) {
    const uint32_t marker = pending[side];
    if (marker >= kDiagMarkerChannels) {
      continue;
    }
    ADC_TypeDef* const adc =
        kAnalogInputs[(uint32_t)kDiagAnalogMarkerCi + marker].adc;
    if (LL_ADC_IsActiveFlag_EOC(adc) == 0U) {
      continue;
    }
    line_scan.marker[marker] = (uint16_t)LL_ADC_REG_ReadConversionData12(adc);
    line_scan.sample_01us[kDiagLineChannels + marker] = Since01Us();
    pending[side] = marker % 2U == 0U ? marker + 1U : kDiagMarkerChannels;
    if (pending[side] < kDiagMarkerChannels && !MarkerStart(pending[side])) {
      return false;
    }
  }
  return true;
}

// Settle test: the whole scan in one poll, near the order and
// pace of sensor_board.c. Each sample's time is recorded, as the CS and
// marker timing differ from there. Blocks for the scan, about
// 100 us.
static DiagBoardStatus LineBurst(DiagBoardLineScan* output) {
  uint32_t pending[2] = {0U, 2U};
  if (!MarkerStart(pending[0]) || !MarkerStart(pending[1])) {
    return StopLine(kDiagBoardIoError);
  }
  uint32_t frame_mark = Cycles();
  while (line_frame < kAdsFrames) {
    if (line_frame > 0U) {
      while (!Elapsed(frame_mark, kLineBurstFrameUs)) {
      }
      frame_mark = Cycles();
    }
    if (!LineFrame() || !MarkersStep(pending)) {
      return StopLine(kDiagBoardIoError);
    }
  }
  const uint32_t waiting = Cycles();
  while (pending[0] < kDiagMarkerChannels || pending[1] < kDiagMarkerChannels) {
    if (!MarkersStep(pending)) {
      return StopLine(kDiagBoardIoError);
    }
    if (Elapsed(waiting, kAdcTimeoutUs)) {
      LL_ADC_REG_StopConversion(ADC1);
      LL_ADC_REG_StopConversion(ADC2);
      return StopLine(kDiagBoardIoError);
    }
  }
  *output = line_scan;
  return StopLine(kDiagBoardDone);
}

bool DiagBoardLineStart(uint32_t now_ms, uint8_t leds) {
  if (line_phase != kLineIdle || leds > 7U || !analog_ready ||
      !LineBusReady()) {
    return false;
  }
  line_scan = (DiagBoardLineScan){0};
  line_frame = 0;
  line_marker = 0;
  line_started_ms = now_ms;
  // Marked before the switch, so every sample time is an upper bound.
  line_led = Cycles();
  line_mark = line_led;
  SetSensorLeds(leds);
  line_phase = kLineSettle;
  return true;
}

DiagBoardStatus DiagBoardLinePoll(uint32_t now_ms, DiagBoardLineScan* output) {
  if (line_phase == kLineIdle) {
    return kDiagBoardIdle;
  }
  if (output == NULL) {
    return StopLine(kDiagBoardIoError);
  }
  if ((uint32_t)(now_ms - line_started_ms) >= kLineTimeoutMs) {
    return StopLine(kDiagBoardTimeout);
  }
  if (line_phase == kLineSettle && line_burst) {
    const uint32_t lead = line_settle_us > kLineBurstLeadUs
                              ? line_settle_us - kLineBurstLeadUs
                              : 0U;
    if (!Elapsed(line_mark, lead)) {
      return kDiagBoardBusy;
    }
    while (!Elapsed(line_mark, line_settle_us)) {
    }
    return LineBurst(output);
  }
  if (line_phase == kLineSettle) {
    if (!Elapsed(line_mark, line_settle_us)) {
      return kDiagBoardBusy;
    }
    line_phase = kLineFrames;
  } else if (line_phase == kLineFrames && !Elapsed(line_mark, kLineCsHighUs)) {
    return kDiagBoardBusy;
  }
  if (line_phase == kLineFrames) {
    if (!LineFrame()) {
      return StopLine(kDiagBoardIoError);
    }
    line_mark = Cycles();
    if (line_frame == kAdsFrames) {
      line_phase = kLineMarkers;
    }
    return kDiagBoardBusy;
  }
  uint16_t code = 0;
  if (!DiagBoardReadAnalog(
          (DiagAnalogChannel)((uint32_t)kDiagAnalogMarkerCi + line_marker),
          &code)) {
    return StopLine(kDiagBoardIoError);
  }
  line_scan.marker[line_marker] = code;
  line_scan.sample_01us[kDiagLineChannels + line_marker] = Since01Us();
  if (++line_marker < kDiagMarkerChannels) {
    return kDiagBoardBusy;
  }
  *output = line_scan;
  return StopLine(kDiagBoardDone);
}

bool DiagBoardDriverTransfer(uint8_t side, uint16_t command,
                             uint16_t* response) {
  // The generated SPI3 profile is the DRV8316C one: mode 1, 16-bit, 5 MHz.
  if (side > kDiagDriverRight || response == NULL || imu_phase != kImuIdle ||
      !SpiIdle(SPI3) || (SPI3->CFG1 & SPI_CFG1_DSIZE) != 15U ||
      (SPI3->CFG2 & (SPI_CFG2_CPHA | SPI_CFG2_CPOL)) != SPI_CFG2_CPHA) {
    return false;
  }
  DeselectAll();
  return side == kDiagDriverLeft ? Transfer16(SPI3, DRV_L_nCS_GPIO_Port,
                                              DRV_L_nCS_Pin, command, response)
                                 : Transfer16(SPI3, DRV_R_nCS_GPIO_Port,
                                              DRV_R_nCS_Pin, command, response);
}

bool DiagBoardBridgeStart(uint8_t side) {
  if (side > kDiagDriverRight || bridge_running[0] || bridge_running[1] ||
      motor_running[0] || motor_running[1] ||
      LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) == 0U ||
      LL_GPIO_GetPinMode(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) !=
          LL_GPIO_MODE_OUTPUT ||
      (Outputs() & (kDiagOutputDriverEnabled | kDiagOutputMotorLeft |
                    kDiagOutputMotorRight)) != 0U) {
    return false;
  }
  const MotorBridge* const bridge = &kMotorBridges[side];
  for (size_t phase = 0; phase < 3U; ++phase) {
    LowOutput(bridge->ports[phase], bridge->pins[phase]);
  }
  // The engine verified 3x PWM here and DRV_OFF on the other side. Timers
  // remain stopped; regular ADC reads can measure SOx during this all-low hold.
  LL_GPIO_ResetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_SetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  bridge_running[side] = true;
  return true;
}

bool DiagBoardBridgeSet(uint8_t side, uint8_t high_mask) {
  if (side > kDiagDriverRight || !bridge_running[side] ||
      (high_mask != 0U && high_mask != 1U && high_mask != 2U &&
       high_mask != 4U)) {
    return false;
  }
  const MotorBridge* const bridge = &kMotorBridges[side];
  // Break the previous static pattern before selecting the next phase.
  for (size_t phase = 0; phase < 3U; ++phase) {
    LL_GPIO_ResetOutputPin(bridge->ports[phase], bridge->pins[phase]);
  }
  for (size_t phase = 0; phase < 3U; ++phase) {
    if ((high_mask & (1U << phase)) != 0U) {
      LL_GPIO_SetOutputPin(bridge->ports[phase], bridge->pins[phase]);
    }
  }
  return true;
}

bool DiagBoardMotorStart(uint8_t side) {
  if (side > kDiagDriverRight || motor_running[0] || motor_running[1] ||
      bridge_running[0] || bridge_running[1] || !analog_ready ||
      LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) == 0U) {
    return false;
  }
  const MotorBridge* const bridge = &kMotorBridges[side];
  if (LL_ADC_REG_IsConversionOngoing(bridge->adc) != 0U ||
      LL_ADC_INJ_IsConversionOngoing(bridge->adc) != 0U) {
    return false;
  }
  // The source write also sets the default rising edge, so the falling edge
  // comes after it; both are read back before the ADC is armed.
  const uint32_t trigger = side == kDiagDriverLeft
                               ? LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2
                               : LL_ADC_INJ_TRIG_EXT_TIM8_TRGO2;
  LL_ADC_INJ_SetTriggerSource(bridge->adc, trigger);
  LL_ADC_INJ_SetTriggerEdge(bridge->adc, LL_ADC_INJ_TRIG_EXT_FALLING);
  // JSQR itself: the LL getter returns 0 for a falling edge (adc_trigger.h).
  if (!AdcInjTriggerIs(bridge->adc, trigger, LL_ADC_INJ_TRIG_EXT_FALLING)) {
    return false;
  }
  // Center-aligned PWM1: the output is high while CNT < CCR, so ARR/2 is 50%.
  const uint32_t half = LL_TIM_GetAutoReload(bridge->tim) / 2U;
  LL_TIM_OC_SetCompareCH1(bridge->tim, half);
  LL_TIM_OC_SetCompareCH2(bridge->tim, half);
  LL_TIM_OC_SetCompareCH3(bridge->tim, half);
  LL_TIM_SetCounter(bridge->tim, 0);
  LL_TIM_GenerateEvent_UPDATE(bridge->tim);
  LL_ADC_ClearFlag_JEOS(bridge->adc);
  LL_ADC_INJ_StartConversion(bridge->adc);
  LL_TIM_CC_EnableChannel(bridge->tim, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2 |
                                           LL_TIM_CHANNEL_CH3);
  LL_TIM_EnableAllOutputs(bridge->tim);
  LL_TIM_EnableCounter(bridge->tim);
  for (size_t i = 0; i < 3U; ++i) {
    LL_GPIO_SetPinMode(bridge->ports[i], bridge->pins[i],
                       LL_GPIO_MODE_ALTERNATE);
  }
  // The other driver stays Hi-Z through its DRV_OFF register bit.
  LL_GPIO_ResetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_SetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  motor_running[side] = true;
  return true;
}

bool DiagBoardMotorSetDuty(uint8_t side, const uint16_t duty[3]) {
  if (side > kDiagDriverRight || duty == NULL || !motor_running[side] ||
      pwm_observe_active) {
    return false;
  }
  TIM_TypeDef* const tim = kMotorBridges[side].tim;
  const uint32_t period = LL_TIM_GetAutoReload(tim);
  uint32_t compare[3];
  for (size_t i = 0; i < 3U; ++i) {
    uint32_t value = duty[i];
    if (value < kMotorDutyMin) {
      value = kMotorDutyMin;
    } else if (value > kMotorDutyMax) {
      value = kMotorDutyMax;
    }
    compare[i] = period * value / 10000U;
  }
  LL_TIM_OC_SetCompareCH1(tim, compare[0]);
  LL_TIM_OC_SetCompareCH2(tim, compare[1]);
  LL_TIM_OC_SetCompareCH3(tim, compare[2]);
  return true;
}

// Independent preparation observation: static all-low, software-triggered
// single sequences. These samples do NOT certify a PWM sensing window, SO
// settling or the driving freshness contract.
bool DiagBoardZeroObserveStart(uint8_t side) {
  if (side > kDiagDriverRight || !analog_ready || zero_observe_active ||
      pwm_observe_active ||
      LL_ADC_REG_IsConversionOngoing(kMotorBridges[side].adc) ||
      LL_ADC_INJ_IsConversionOngoing(kMotorBridges[side].adc)) {
    return false;
  }
  if (!DiagBoardBridgeStart(side)) {
    return false;
  }
  LL_ADC_INJ_SetTriggerSource(kMotorBridges[side].adc,
                              LL_ADC_INJ_TRIG_SOFTWARE);
  observe_side = side;
  zero_observe_active = true;
  zero_observe_pending = false;
  zero_observe_started = DiagBoardMotorNowUs();
  zero_generation = 0;
  return true;
}

DiagBoardStatus DiagBoardZeroObservePoll(DiagBoardZeroObservation* output) {
  if (!zero_observe_active || output == NULL) {
    DiagBoardSafe();
    return kDiagBoardIoError;
  }
  const uint32_t now = DiagBoardMotorNowUs();
  if (now - zero_observe_started >= kZeroObservationLimitUs ||
      !bridge_running[observe_side] || !ObserveFaultHigh()) {
    DiagBoardSafe();
    return kDiagBoardTimeout;
  }
  const MotorBridge* bridge = &kMotorBridges[observe_side];
  bool static_zero =
      LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) &&
      !LL_GPIO_IsOutputPinSet(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) &&
      LL_GPIO_IsOutputPinSet(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin) &&
      !(TIM8->CR1 & TIM_CR1_CEN) && !(TIM1->CR1 & TIM_CR1_CEN);
  for (size_t i = 0; i < 3; ++i) {
    static_zero = static_zero &&
                  LL_GPIO_GetPinMode(bridge->ports[i], bridge->pins[i]) ==
                      LL_GPIO_MODE_OUTPUT &&
                  !LL_GPIO_IsOutputPinSet(bridge->ports[i], bridge->pins[i]);
  }
  if (!static_zero) {
    DiagBoardSafe();
    return kDiagBoardIoError;
  }
  // A fixed observation delay only. It is reported, not treated as measured
  // electrical settling or as motor_zero_prepare certification.
  if (now - zero_observe_started < kZeroObservationDelayUs) {
    return kDiagBoardBusy;
  }
  if (!zero_observe_pending) {
    LL_ADC_ClearFlag_JEOS(kMotorBridges[observe_side].adc);
    zero_capture_us = DiagBoardMotorNowUs();
    LL_ADC_INJ_StartConversion(kMotorBridges[observe_side].adc);
    zero_observe_pending = true;
    return kDiagBoardBusy;
  }
  // This is a diagnostic service deadline, not an asserted ADC conversion
  // time or the validated driving current-hold limit. Reject late completion
  // even when JEOS became available before this delayed poll.
  if (now - zero_capture_us >= kZeroSequenceDeadlineUs) {
    DiagBoardSafe();
    return kDiagBoardTimeout;
  }
  if (LL_ADC_IsActiveFlag_JEOS(kMotorBridges[observe_side].adc) == 0U) {
    return kDiagBoardBusy;
  }
  if (LL_ADC_INJ_IsConversionOngoing(kMotorBridges[observe_side].adc)) {
    DiagBoardSafe();
    return kDiagBoardIoError;
  }
  // No next trigger exists: all three registers belong to this completed
  // software sequence and cannot change while copied.
  DiagBoardZeroObservation next = {.generation = ++zero_generation,
                                   .started_us = zero_capture_us,
                                   .completed_us = now,
                                   .enabled_us = zero_observe_started};
  next.codes[0] = (uint16_t)LL_ADC_INJ_ReadConversionData12(
      kMotorBridges[observe_side].adc, LL_ADC_INJ_RANK_1);
  next.codes[1] = (uint16_t)LL_ADC_INJ_ReadConversionData12(
      kMotorBridges[observe_side].adc, LL_ADC_INJ_RANK_2);
  next.codes[2] = (uint16_t)LL_ADC_INJ_ReadConversionData12(
      kMotorBridges[observe_side].adc, LL_ADC_INJ_RANK_3);
  LL_ADC_ClearFlag_JEOS(kMotorBridges[observe_side].adc);
  zero_observe_pending = false;
  *output = next;
  return kDiagBoardDone;
}

static void PwmInhibit(uint32_t fault) {
  const MotorBridge* const bridge = &kMotorBridges[observe_side];
  // IRQ path: external inhibit first, no waiting, no SPI, no engine state.
  LL_GPIO_SetOutputPin(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin);
  LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  LL_TIM_DisableAllOutputs(bridge->tim);
  LL_TIM_DisableCounter(bridge->tim);
  bridge->tim->DIER &= ~TIM_DIER_UIE;
  bridge->adc->IER &= ~ADC_IER_JEOSIE;
  if (pwm_fault == kDiagPwmFaultNone) {
    pwm_fault = fault;
  }
  pwm_observe_active = false;
}

static bool PwmProfileMatches(void) {
  const MotorBridge* const bridge = &kMotorBridges[observe_side];
  if ((bridge->tim->CR1 & TIM_CR1_CMS) != LL_TIM_COUNTERMODE_CENTER_DOWN ||
      bridge->tim->RCR != 1U ||
      (bridge->tim->CR2 & TIM_CR2_MMS2) != LL_TIM_TRGO2_OC5 ||
      LL_TIM_OC_GetMode(bridge->tim, LL_TIM_CHANNEL_CH4) !=
          LL_TIM_OCMODE_PWM2 ||
      LL_TIM_OC_GetMode(bridge->tim, LL_TIM_CHANNEL_CH5) !=
          LL_TIM_OCMODE_PWM2 ||
      LL_ADC_GetResolution(bridge->adc) != LL_ADC_RESOLUTION_12B ||
      LL_ADC_INJ_GetSequencerLength(bridge->adc) !=
          LL_ADC_INJ_SEQ_SCAN_ENABLE_3RANKS) {
    return false;
  }
  const uint32_t ranks[3] = {LL_ADC_INJ_RANK_1, LL_ADC_INJ_RANK_2,
                             LL_ADC_INJ_RANK_3};
  const uint32_t channels[2][3] = {
      {LL_ADC_CHANNEL_18, LL_ADC_CHANNEL_19, LL_ADC_CHANNEL_3},
      {LL_ADC_CHANNEL_8, LL_ADC_CHANNEL_9, LL_ADC_CHANNEL_5}};
  for (size_t i = 0; i < 3; ++i) {
    if (LL_TIM_OC_GetMode(bridge->tim, i == 0   ? LL_TIM_CHANNEL_CH1
                                       : i == 1 ? LL_TIM_CHANNEL_CH2
                                                : LL_TIM_CHANNEL_CH3) !=
            LL_TIM_OCMODE_PWM1 ||
        __LL_ADC_CHANNEL_TO_DECIMAL_NB(
            LL_ADC_INJ_GetSequencerRanks(bridge->adc, ranks[i])) !=
            __LL_ADC_CHANNEL_TO_DECIMAL_NB(channels[observe_side][i]) ||
        LL_ADC_GetChannelSamplingTime(bridge->adc, channels[observe_side][i]) !=
            LL_ADC_SAMPLINGTIME_16CYCLES_5) {
      return false;
    }
  }
  return true;
}

bool DiagBoardPwmObserveStart(uint8_t side, const uint16_t offsets[3],
                              uint32_t duration_us) {
  if (side > kDiagDriverRight || side != observe_side || offsets == NULL ||
      duration_us == 0 || duration_us > kPwmMaximumDurationUs ||
      !zero_observe_active || zero_observe_pending ||
      !bridge_running[observe_side] ||
      LL_ADC_INJ_IsConversionOngoing(kMotorBridges[observe_side].adc) ||
      !PwmProfileMatches() ||
      LL_GPIO_IsOutputPinSet(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) ||
      !LL_GPIO_IsOutputPinSet(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin) ||
      (TIM8->CR1 & TIM_CR1_CEN) || (TIM1->CR1 & TIM_CR1_CEN) ||
      SystemCoreClock != 280000000U ||
      kMotorBridges[observe_side].tim->PSC != 0U ||
      kMotorBridges[observe_side].tim->ARR != 7000U ||
      kMotorBridges[observe_side].tim->CCR4 != kPwmSpacingTicks ||
      kMotorBridges[observe_side].tim->CCR5 != kPwmTriggerCompare) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    if (offsets[i] < 1800U || offsets[i] > 2300U) {
      return false;
    }
  }
  for (size_t i = 0; i < 3; ++i) {
    const MotorBridge* b = &kMotorBridges[observe_side];
    if (LL_GPIO_GetPinMode(b->ports[i], b->pins[i]) != LL_GPIO_MODE_OUTPUT ||
        LL_GPIO_IsOutputPinSet(b->ports[i], b->pins[i])) {
      return false;
    }
  }
  if (!ObserveFaultHigh()) {
    return false;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  // Verified static all-low -> Hi-Z through INL=0 in 3x PWM mode.
  // DRVOFF remains low: reasserting it here latches the driver's generic
  // FAULT even after the static vector was verified and cleared. PWM/AF are
  // configured while INL_EN stays low; MotorStart releases INL_EN last.
  // Every failure/stop still asserts external DRVOFF first via PwmInhibit/Safe.
  LL_GPIO_ResetOutputPin(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin);
  bridge_running[observe_side] = zero_observe_active = false;
  pwm_observation = (DiagBoardPwmObservation){0};
  pwm_fault = kDiagPwmFaultNone;
  pwm_update_generation = pwm_sample_update = pwm_consumed_generation = 0;
  for (size_t i = 0; i < 3; ++i) {
    pwm_offsets[i] = offsets[i];
    pwm_active_compare[i] = pwm_loaded_compare[i] = pwm_requested_compare[i] =
        3500;
  }
  pwm_started_cycles = pwm_last_cycles = Cycles();
  // 11 s * 280 MHz = 3.08e9 cycles, below one uint32_t revolution.
  // Unsigned elapsed subtraction remains valid across one DWT wrap; all
  // missing-frame/interval trips keep their separate microsecond limits.
  pwm_duration_cycles = duration_us * cycles_per_us;
  // Generated kMotorBridges[observe_side].tim is center-aligned with RCR=1: one
  // update per full period.
  kMotorBridges[observe_side].tim->SR &= ~TIM_SR_UIF;
  kMotorBridges[observe_side].tim->DIER |= TIM_DIER_UIE;
  kMotorBridges[observe_side].adc->IER |= ADC_IER_JEOSIE;
  NVIC_SetPriority(
      (observe_side == kDiagDriverLeft ? TIM1_UP_IRQn : TIM8_UP_TIM13_IRQn), 4);
  NVIC_EnableIRQ(
      (observe_side == kDiagDriverLeft ? TIM1_UP_IRQn : TIM8_UP_TIM13_IRQn));
  pwm_observe_active = true;
  const bool started = DiagBoardMotorStart(observe_side);
  if (!started) {
    PwmInhibit(kDiagPwmFaultWindow);
  }
  // MotorStart's forced update can set UIF; discard that pre-counter event.
  kMotorBridges[observe_side].tim->SR &= ~TIM_SR_UIF;
  __set_PRIMASK(mask);
  return started;
}

static bool PwmCheckDeadline(uint32_t cycles) {
  if (!ObserveFaultHigh()) {
    PwmInhibit(kDiagPwmFaultDriver);
    return false;
  }
  if (cycles - pwm_started_cycles >= pwm_duration_cycles) {
    PwmInhibit(kDiagPwmFaultDuration);
    return false;
  }
  if (cycles - pwm_last_cycles >= kPwmMissingUs * cycles_per_us) {
    PwmInhibit(kDiagPwmFaultDeadline);
    return false;
  }
  return true;
}

void DiagBoardPwmTimerIrq(uint8_t side) {
  const MotorBridge* const bridge = &kMotorBridges[observe_side];
  if (side > kDiagDriverRight || side != observe_side ||
      !(bridge->tim->SR & TIM_SR_UIF)) {
    return;
  }
  bridge->tim->SR &= ~TIM_SR_UIF;
  if (!pwm_observe_active || !PwmCheckDeadline(Cycles())) {
    return;
  }
  ++pwm_update_generation;
  // Hardware just loaded the previous CCR preload. Apply newly requested
  // duties to preload for the NEXT update, and retain the active generation.
  for (size_t i = 0; i < 3; ++i) {
    pwm_active_compare[i] = pwm_loaded_compare[i];
    pwm_loaded_compare[i] = pwm_requested_compare[i];
  }
  LL_TIM_OC_SetCompareCH1(bridge->tim, pwm_loaded_compare[0]);
  LL_TIM_OC_SetCompareCH2(bridge->tim, pwm_loaded_compare[1]);
  LL_TIM_OC_SetCompareCH3(bridge->tim, pwm_loaded_compare[2]);
}

void DiagBoardPwmAdcIrq(void) {
  const MotorBridge* const bridge = &kMotorBridges[observe_side];
  if (!pwm_observe_active || !(bridge->adc->ISR & ADC_ISR_JEOS)) {
    return;
  }
  const uint32_t cycles = Cycles();
  const uint32_t count = bridge->tim->CNT;
  const bool down = (bridge->tim->CR1 & TIM_CR1_DIR) != 0;
  // PWM2 OC5 falls at CNT=6580 on the down-count (phase 7420), independently
  // of CC5IF/CMS. At JEOS, reconstruct elapsed timer ticks from that edge.
  const uint32_t phase = down ? 14000U - count : count;
  const uint32_t age =
      phase >= kPwmTriggerTicks ? phase - kPwmTriggerTicks : UINT32_MAX;
  uint32_t maximum = pwm_active_compare[0];
  for (size_t i = 1; i < 3; ++i) {
    if (pwm_active_compare[i] > maximum) {
      maximum = pwm_active_compare[i];
    }
  }
  const uint32_t end = 14000U - maximum - kPwmTriggerTicks;
  if (!PwmCheckDeadline(cycles)) {
    return;
  }
  // 3 ranks require 2.76 us at ADC 25 MHz. 1 us guards on both
  // switching boundaries; IRQ latency must fit inside the valid low-side
  // window. This image observes duties 0.45 to 0.55 (compare at most 3850)
  // and drives 0.30 to 0.70 without observation, inside the run window of
  // pwm_window.h (compare 5460 at the front guard).
  if (age < kPwmAgeFloorTicks || age + cycles_per_us >= end ||
      kPwmTriggerTicks < maximum + cycles_per_us ||
      (!pwm_observation.frames &&
       cycles - pwm_started_cycles >= 45U * cycles_per_us) ||
      (pwm_observation.frames &&
       (cycles - pwm_last_cycles > kPwmPeriodCycles + 5U * cycles_per_us ||
        pwm_update_generation - pwm_sample_update != 1U))) {
    PwmInhibit(kDiagPwmFaultWindow);
    return;
  }
  DiagBoardPwmObservation next = {0};
  next.codes[0] =
      (uint16_t)LL_ADC_INJ_ReadConversionData12(bridge->adc, LL_ADC_INJ_RANK_1);
  next.codes[1] =
      (uint16_t)LL_ADC_INJ_ReadConversionData12(bridge->adc, LL_ADC_INJ_RANK_2);
  next.codes[2] =
      (uint16_t)LL_ADC_INJ_ReadConversionData12(bridge->adc, LL_ADC_INJ_RANK_3);
  // Reject a preemption/long copy before the active sensing window ends.
  // Thus the three JDR reads cannot extend into another trigger generation.
  if (Cycles() - cycles + age + cycles_per_us >= end ||
      (bridge->adc->ISR & ADC_ISR_JQOVF)) {
    PwmInhibit(kDiagPwmFaultWindow);
    return;
  }
  LL_ADC_ClearFlag_JEOS(bridge->adc);
  // A conversion finishing while this copy runs (or queue overflow) cannot
  // publish a mixed triplet. Reject before publishing or applying another duty.
  if ((bridge->adc->ISR & (ADC_ISR_JEOS | ADC_ISR_JQOVF)) != 0U) {
    PwmInhibit(kDiagPwmFaultWindow);
    return;
  }
  for (size_t i = 0; i < 3; ++i) {
    const int32_t error = (int32_t)next.codes[i] - pwm_offsets[i];
    if (next.codes[i] > 4095U || error >= (int32_t)kPwmRawTripCodes ||
        error <= -(int32_t)kPwmRawTripCodes) {
      PwmInhibit(kDiagPwmFaultCurrent);
      return;
    }
  }
  const uint32_t completed = DiagBoardMotorNowUs();
  const uint32_t after_clock_cycles = Cycles();
  // Include all ISR work after the entry cycle snapshot and round age UP.
  // This is a conservative trigger-edge timestamp, never the later IRQ time.
  const uint32_t age_to_clock = age + after_clock_cycles - cycles;
  next.captured_us =
      completed - (age_to_clock + cycles_per_us - 1U) / cycles_per_us;
  next.completed_us = completed;
  next.frames = next.generation = pwm_observation.frames + 1U;
  const uint32_t interval = (cycles - pwm_last_cycles) / cycles_per_us;
  next.maximum_interval_us = pwm_observation.maximum_interval_us;
  if (pwm_observation.frames && interval > next.maximum_interval_us) {
    next.maximum_interval_us = interval;
  }
  next.valid_mask = 7;
  pwm_last_cycles = cycles;
  pwm_sample_update = pwm_update_generation;
  pwm_observation = next;
}

bool DiagBoardPwmObserveDuty(const uint16_t duty[3]) {
  if (duty == NULL) {
    return false;
  }
  for (size_t i = 0; i < 3; ++i) {
    if (duty[i] < 4500U || duty[i] > 5500U) {
      return false;
    }
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  bool valid = pwm_observe_active && pwm_observation.frames &&
               PwmCheckDeadline(Cycles());
  if (valid) {
    for (size_t i = 0; i < 3; ++i) {
      pwm_requested_compare[i] = 7000U * duty[i] / 10000U;
    }
  }
  __set_PRIMASK(mask);
  return valid;
}

DiagBoardStatus DiagBoardPwmObservePoll(DiagBoardPwmObservation* output) {
  if (output == NULL) {
    PwmInhibit(kDiagPwmFaultWindow);
    return kDiagBoardIoError;
  }
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  if (pwm_observe_active) {
    (void)PwmCheckDeadline(Cycles());
  }
  *output = pwm_observation;
  output->fault_reason = pwm_fault;
  DiagBoardStatus status = kDiagBoardBusy;
  if (pwm_fault) {
    status =
        pwm_fault == kDiagPwmFaultDuration || pwm_fault == kDiagPwmFaultDeadline
            ? kDiagBoardTimeout
            : kDiagBoardIoError;
  } else if (!pwm_observe_active) {
    status = kDiagBoardIoError;
  } else if (output->generation != pwm_consumed_generation) {
    pwm_consumed_generation = output->generation;
    status = kDiagBoardDone;
  }
  __set_PRIMASK(mask);
  return status;
}

bool DiagBoardMotorReadCurrents(uint8_t side, uint16_t codes[3]) {
  if (side > kDiagDriverRight || codes == NULL || !motor_running[side] ||
      pwm_observe_active) {
    return false;
  }
  ADC_TypeDef* const adc = kMotorBridges[side].adc;
  if (LL_ADC_IsActiveFlag_JEOS(adc) == 0U) {
    return false;
  }
  codes[0] = (uint16_t)LL_ADC_INJ_ReadConversionData12(adc, LL_ADC_INJ_RANK_1);
  codes[1] = (uint16_t)LL_ADC_INJ_ReadConversionData12(adc, LL_ADC_INJ_RANK_2);
  codes[2] = (uint16_t)LL_ADC_INJ_ReadConversionData12(adc, LL_ADC_INJ_RANK_3);
  LL_ADC_ClearFlag_JEOS(adc);
  return true;
}

static bool UartError(void) {
  const bool error = LL_USART_IsActiveFlag_PE(USART1) != 0 ||
                     LL_USART_IsActiveFlag_FE(USART1) != 0 ||
                     LL_USART_IsActiveFlag_NE(USART1) != 0 ||
                     LL_USART_IsActiveFlag_ORE(USART1) != 0;
  if (error) {
    if (LL_USART_IsActiveFlag_RXNE_RXFNE(USART1) != 0) {
      (void)LL_USART_ReceiveData8(USART1);
    }
    LL_USART_ClearFlag_PE(USART1);
    LL_USART_ClearFlag_FE(USART1);
    LL_USART_ClearFlag_NE(USART1);
    LL_USART_ClearFlag_ORE(USART1);
    if (uart_errors < UINT32_MAX) {
      ++uart_errors;
    }
  }
  return error;
}

size_t DiagBoardReadUart(uint8_t* data, size_t capacity) {
  if (data == NULL || capacity == 0 || UartError()) {
    return 0;
  }
  const size_t limit = capacity < kBytesPerCall ? capacity : kBytesPerCall;
  size_t count = 0;
  while (count < limit && LL_USART_IsActiveFlag_RXNE_RXFNE(USART1) != 0) {
    if (UartError()) {
      break;
    }
    data[count++] = LL_USART_ReceiveData8(USART1);
  }
  return count;
}

size_t DiagBoardWriteUart(const uint8_t* data, size_t size) {
  if (data == NULL) {
    return 0;
  }
  const size_t limit = size < kBytesPerCall ? size : kBytesPerCall;
  size_t count = 0;
  while (count < limit && LL_USART_IsActiveFlag_TXE_TXFNF(USART1) != 0) {
    LL_USART_TransmitData8(USART1, data[count++]);
  }
  return count;
}

size_t DiagBoardWriteTrace(const uint8_t* data, size_t size) {
  if (data == NULL || (CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0 ||
      (ITM->TCR & ITM_TCR_ITMENA_Msk) == 0 || (ITM->TER & 1U) == 0) {
    return 0;
  }
  const size_t limit = size < kBytesPerCall ? size : kBytesPerCall;
  size_t count = 0;
  while (count < limit && ITM->PORT[0].u32 != 0) {
    ITM->PORT[0].u8 = data[count++];
  }
  return count;
}

bool DiagBoardImuStart(uint32_t now_ms, const uint8_t* tx, size_t size) {
  if (imu_phase != kImuIdle || tx == NULL || size < 2U || size > kImuMaxBytes ||
      !SpiIdle(SPI3)) {
    return false;
  }
  memcpy(imu_tx, tx, size);
  imu_size = size;
  spi_profile = (SpiProfile){.cr1 = SPI3->CR1,
                             .cr2 = SPI3->CR2,
                             .cfg1 = SPI3->CFG1,
                             .cfg2 = SPI3->CFG2,
                             .crc_poly = SPI3->CRCPOLY,
                             .i2s_cfg = SPI3->I2SCFGR};
  DeselectAll();
  ResetSpi();
  SPI3->CFG1 = LL_SPI_BAUDRATEPRESCALER_DIV16 | LL_SPI_DATAWIDTH_8BIT;
  // Match LL_SPI_Init: inactive software NSS must precede selecting master.
  LL_SPI_SetInternalSSLevel(SPI3, LL_SPI_SS_LEVEL_HIGH);
  LL_SPI_WriteReg(SPI3, CFG2, SPI_CFG2_MASTER | SPI_CFG2_SSM);
  LL_SPI_EnableGPIOControl(SPI3);
  LL_SPI_SetTransferSize(SPI3, (uint32_t)size);
  LL_SPI_Enable(SPI3);
  LL_GPIO_ResetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
  imu_phase = kImuSetup;
  imu_started_ms = now_ms;
  imu_tx_count = 0;
  imu_rx_count = 0;
  return true;
}

static void FeedImu(void) {
  while (imu_tx_count < imu_size && LL_SPI_IsActiveFlag_TXP(SPI3) != 0) {
    LL_SPI_TransmitData8(SPI3, imu_tx[imu_tx_count++]);
  }
}

DiagBoardStatus DiagBoardImuPoll(uint32_t now_ms, uint8_t* rx, size_t size) {
  if (imu_phase == kImuIdle) {
    return kDiagBoardIdle;
  }
  if (rx == NULL || size != imu_size || (SPI3->SR & kSpiErrors) != 0) {
    RestoreSpi();
    return kDiagBoardIoError;
  }
  if ((uint32_t)(now_ms - imu_started_ms) >= kImuTimeoutMs) {
    RestoreSpi();
    return kDiagBoardTimeout;
  }
  if (imu_phase == kImuSetup) {
    if ((uint32_t)(now_ms - imu_started_ms) < kImuWaitMs) {
      return kDiagBoardBusy;
    }
    // Preload as much of the frame as the FIFO takes before starting; the
    // master pauses SCK instead of underrunning if more must follow.
    FeedImu();
    LL_SPI_StartMasterTransfer(SPI3);
    imu_phase = kImuTransfer;
    return kDiagBoardBusy;
  }
  if (imu_phase == kImuTransfer) {
    FeedImu();
    while (imu_rx_count < imu_size && LL_SPI_IsActiveFlag_RXP(SPI3) != 0) {
      imu_rx[imu_rx_count++] = LL_SPI_ReceiveData8(SPI3);
    }
    if (imu_rx_count == imu_size && LL_SPI_IsActiveFlag_EOT(SPI3) != 0) {
      imu_phase = kImuHold;
      imu_hold_ms = now_ms;
    }
    return kDiagBoardBusy;
  }
  if ((uint32_t)(now_ms - imu_hold_ms) < kImuWaitMs) {
    return kDiagBoardBusy;
  }
  RestoreSpi();
  memcpy(rx, imu_rx, size);
  return kDiagBoardDone;
}

bool DiagBoardI2cStart(uint32_t now_ms, uint8_t address, const uint8_t* data,
                       size_t size) {
  if (i2c_active || address > 0x7fU || size > kI2cMaxBytes ||
      (size > 0U && data == NULL) || LL_I2C_IsEnabled(I2C1) == 0U ||
      LL_I2C_IsActiveFlag_BUSY(I2C1) != 0U) {
    return false;
  }
  if (size > 0U) {
    memcpy(i2c_data, data, size);
  }
  i2c_size = size;
  i2c_sent = 0;
  i2c_started_ms = now_ms;
  i2c_active = true;
  LL_I2C_ClearFlag_NACK(I2C1);
  LL_I2C_ClearFlag_STOP(I2C1);
  LL_I2C_ClearFlag_BERR(I2C1);
  LL_I2C_ClearFlag_ARLO(I2C1);
  LL_I2C_ClearFlag_TXE(I2C1);
  LL_I2C_HandleTransfer(I2C1, (uint32_t)address << 1, LL_I2C_ADDRSLAVE_7BIT,
                        (uint32_t)size, LL_I2C_MODE_AUTOEND,
                        LL_I2C_GENERATE_START_WRITE);
  return true;
}

DiagBoardStatus DiagBoardI2cPoll(uint32_t now_ms) {
  if (!i2c_active) {
    return kDiagBoardIdle;
  }
  if (LL_I2C_IsActiveFlag_BERR(I2C1) != 0U ||
      LL_I2C_IsActiveFlag_ARLO(I2C1) != 0U) {
    ResetI2c();
    return kDiagBoardIoError;
  }
  if (LL_I2C_IsActiveFlag_NACK(I2C1) != 0U) {
    ResetI2c();
    return kDiagBoardNack;
  }
  if (i2c_sent < i2c_size && LL_I2C_IsActiveFlag_TXIS(I2C1) != 0U) {
    LL_I2C_TransmitData8(I2C1, i2c_data[i2c_sent++]);
    return kDiagBoardBusy;
  }
  if (LL_I2C_IsActiveFlag_STOP(I2C1) != 0U) {
    LL_I2C_ClearFlag_STOP(I2C1);
    i2c_active = false;
    return i2c_sent == i2c_size ? kDiagBoardDone : kDiagBoardIoError;
  }
  if ((uint32_t)(now_ms - i2c_started_ms) >= kI2cTimeoutMs) {
    ResetI2c();
    return kDiagBoardTimeout;
  }
  return kDiagBoardBusy;
}

bool DiagBoardFlashRead(DiagFlashRegion region, uint32_t offset, uint8_t* data,
                        size_t size, uint32_t* corrected) {
  const volatile uint8_t* base = NULL;
  uint32_t limit = 0;
  volatile uint32_t* status = NULL;
  volatile uint32_t* clear = NULL;
  if (region == kDiagFlashParameters) {
    base = __flash_param_start__;
    limit = kDiagFlashParameterBytes;
    status = &FLASH->SR1;
    clear = &FLASH->CCR1;
  } else if (region == kDiagFlashRecords) {
    base = __flash_store_start__;
    limit = kDiagFlashRecordBytes;
    status = &FLASH->SR2;
    clear = &FLASH->CCR2;
  }
  if (base == NULL || data == NULL || corrected == NULL || offset > limit ||
      size > limit - offset) {
    return false;
  }
  *clear = FLASH_CCR_CLR_SNECCERR;
  for (size_t i = 0; i < size; ++i) {
    data[i] = base[offset + i];
  }
  *corrected = (*status & FLASH_SR_SNECCERR) != 0U ? 1U : 0U;
  *clear = FLASH_CCR_CLR_SNECCERR;
  return true;
}
