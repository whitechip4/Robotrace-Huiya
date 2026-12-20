#include "sensor_board.h"

#include <stddef.h>
#include <string.h>

#include "main.h"
/* Ownership: SPI4 with PE4 as its hardware NSS; TIM17 LED deadline; DMA2
   Stream1/3 SPI4 TX/RX, Stream6/7 TIM17_CH1/UP LED words; DMA1 Stream0/1
   ADC1/2 Regular only; TIM5 the set's one-shot for the ON marker ADC.
   DMA2 Stream0/2/4 are no longer used. No
   injected, bridge, suction or diagnostic calls. DMA buffers live in linker
   .dma_ram AHB SRAM (never DTCM). Dedicated cache lines avoid unrelated
   dirty-line invalidation. Initialized at arm. Every acquisition is a set
   (below); the separate scan, LED pulse and stop of the old io are gone. */
static uint32_t pulse_a[8] __attribute__((section(".dma_ram"), aligned(32)));
static uint32_t pulse_b[8] __attribute__((section(".dma_ram"), aligned(32)));
static uint16_t marker_a[16] __attribute__((section(".dma_ram"), aligned(32)));
static uint16_t marker_b[16] __attribute__((section(".dma_ram"), aligned(32)));
/* The set: its own SPI words (101, rounded up to whole cache
   lines) and the ON marker buffers, apart from the OFF ones (marker_a/b). */
static uint16_t set_tx[112] __attribute__((section(".dma_ram"), aligned(32)));
static uint16_t set_rx[112] __attribute__((section(".dma_ram"), aligned(32)));
static uint16_t marker_on_a[16]
    __attribute__((section(".dma_ram"), aligned(32)));
static uint16_t marker_on_b[16]
    __attribute__((section(".dma_ram"), aligned(32)));
static bool ready, battery_active;
/* The one-word flag of the set path: 0 free, else the
   number of the set that holds it, or kSetTaken (SensorBoardTake). */
static volatile uint32_t acquiring;
static uint32_t init_mark, init_phase, cycles_per_us;
static uint32_t calibration_done_us;
static uint32_t time_last_cycles, time_us, time_remainder;
static const uint32_t kSpiErrors =
    SPI_SR_MODF | SPI_SR_OVR | SPI_SR_UDR | SPI_SR_TIFRE;
static const uint32_t kSpiDmaErrors = DMA_LISR_TEIF1 | DMA_LISR_DMEIF1 |
                                      DMA_LISR_FEIF1 | DMA_LISR_TEIF3 |
                                      DMA_LISR_DMEIF3 | DMA_LISR_FEIF3;
// The clock at `cycles`, a DWT read not before the last one taken here.
static uint32_t NowUsAt(uint32_t cycles) {
  const uint32_t delta = cycles - time_last_cycles;
  if ((int32_t)delta < 0) {
    return time_us;  // Read before a later call: not moved back.
  }
  time_last_cycles = cycles;
  time_us += delta / cycles_per_us;
  time_remainder += delta % cycles_per_us;
  if (time_remainder >= cycles_per_us) {
    time_remainder -= cycles_per_us;
    ++time_us;
  }
  return time_us;
}
uint32_t SensorBoardNowUs(void) { return NowUsAt(DWT->CYCCNT); }
static void Off(void) {
  GPIOA->BSRR = (L_SEN_LED_Pin | C_SEN_LED_Pin) << 16;
  GPIOB->BSRR = G_SEN_LED_Pin << 16;
}
static bool MarkerStreamsStopped(void) {
  return !(DMA1_Stream0->CR & DMA_SxCR_EN) && !(DMA1_Stream1->CR & DMA_SxCR_EN);
}
static bool OpticalStreamsStopped(void) {
  return !(DMA2_Stream1->CR & DMA_SxCR_EN) &&
         !(DMA2_Stream3->CR & DMA_SxCR_EN) &&
         !(DMA2_Stream6->CR & DMA_SxCR_EN) && !(DMA2_Stream7->CR & DMA_SxCR_EN);
}
static bool StreamsStopped(void) {
  return MarkerStreamsStopped() && OpticalStreamsStopped();
}
volatile SensorBoardFaults gSensorBoardFaults;
static bool spi_ready, spi_restore_failed, nss_attached;
enum { kScanFailuresBeforeRecovery = 3 };
static unsigned consecutive_scan_failures;
static bool scan_failed, recovery_pending;
static bool recovery_attempted;
static uint32_t last_recovery_us;
static uint32_t stop_flags, previous_stop_flags;
/* A stop disabled a transfer that never suspended (its frame may have been
   cut): the next set is suspect and fails (set_suspect while it runs). */
static bool spi_suspect;
/* Every SPI4 register access goes through LL_SPI_ReadReg/WriteReg or an LL
   call, in program order, so the register model of the unit test sees each
   one (sensor_board_test.c). */
static uint32_t SpiCfg1(void) {
  // CRCSIZE kept at its reset value with CRC off (RM0455 55.11.3, p.2141).
  return LL_SPI_DATAWIDTH_16BIT | (7U << SPI_CFG1_CRCSIZE_Pos) |
         (kSensorBoardSpiDiv == 2   ? LL_SPI_BAUDRATEPRESCALER_DIV2
          : kSensorBoardSpiDiv == 4 ? LL_SPI_BAUDRATEPRESCALER_DIV4
                                    : LL_SPI_BAUDRATEPRESCALER_DIV8);
}
static uint32_t SpiCfg2(void) {
  // Mode 0, MSB first, NSS active low and driven by SPI4.
  return SPI_CFG2_MASTER | SPI_CFG2_AFCNTR | SPI_CFG2_SSOE | SPI_CFG2_SSOM |
         ((uint32_t)kSensorBoardMidi << SPI_CFG2_MIDI_Pos) |
         ((uint32_t)kSensorBoardMssi << SPI_CFG2_MSSI_Pos);
}
static void RecordSpiError(uint32_t sr) {
  if (!(sr & kSpiErrors) || gSensorBoardFaults.first_spi_error.valid) {
    return;
  }
  gSensorBoardFaults.first_spi_error.spi_sr = sr;
  gSensorBoardFaults.first_spi_error.dma_lisr = DMA2->LISR;
  gSensorBoardFaults.first_spi_error.time_us = SensorBoardNowUs();
  gSensorBoardFaults.first_spi_error.previous_stop_flags = previous_stop_flags;
  __DMB();
  gSensorBoardFaults.first_spi_error.valid = 1U;
}
// Flags a disabled, restored SPI4 must not show.
static const uint32_t kSpiStale = kSpiErrors | SPI_SR_SUSP | SPI_SR_EOT;
// SPI4 disabled with the scan configuration and no flag left, read back.
static bool SpiRegsIdle(void) {
  return LL_SPI_ReadReg(SPI4, CR1) == 0U && LL_SPI_ReadReg(SPI4, CR2) == 0U &&
         LL_SPI_ReadReg(SPI4, IER) == 0U &&
         LL_SPI_ReadReg(SPI4, CFG1) == SpiCfg1() &&
         LL_SPI_ReadReg(SPI4, CFG2) == SpiCfg2() &&
         !(LL_SPI_ReadReg(SPI4, SR) & kSpiStale);
}
static bool NssPin(void) {
  return LL_GPIO_GetPinMode(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin) ==
             LL_GPIO_MODE_ALTERNATE &&
         LL_GPIO_GetAFPin_0_7(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin) ==
             LL_GPIO_AF_5;
}
/* PE4's MODER/AFR/PUPDR read-modify-writes with interrupts masked:
   motor_board.c changes the MODER bits of PE9/11/13 from the FOC interrupt,
   and a write here straddling one would undo it (bridge pins left floating).
   A few register accesses only. */
static void NssPinMode(uint32_t mode) {
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  LL_GPIO_SetPinMode(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, mode);
  __set_PRIMASK(primask);
}
/* PE4 to SPI4's NSS with CS never low: first a GPIO driven high, then AF5
   with a pull-up once SPI4, disabled and configured (AFCNTR=1, SSOE=1),
   drives NSS inactive itself (RM0455 55.11.4, p.2143-2144). */
static void NssPinAttach(void) {
  LL_GPIO_SetOutputPin(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin);
  NssPinMode(LL_GPIO_MODE_OUTPUT);
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  LL_GPIO_SetAFPin_0_7(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, LL_GPIO_AF_5);
  LL_GPIO_SetPinPull(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, LL_GPIO_PULL_UP);
  __set_PRIMASK(primask);
  NssPinMode(LL_GPIO_MODE_ALTERNATE);
}
/* SPI4 back to a configured idle after every scan, done or failed, by the
   disable procedure of RM0455 55.4.12 (p.2099-2100): a running transfer is
   suspended (CSUSP, 55.11.1 p.2139) and waited for until CSTART clears,
   at most two frames plus 2 us. Unread RX data is drained before the flags are
   cleared before SPE=0 (SUSP description, 55.11.6 p.2147; IFCR 55.11.7
   p.2149); then the configuration, write protected while SPE=1 (55.11.1),
   is written and read back with the flags. PE4 is put back on AF5 if it is
   off it. RCC reset is reserved for recovery after consecutive failures. */
enum {
  kSpiSuspendUs =
      (2U * kSensorBoardFrameSck * kSensorBoardSckNs + 999U) / 1000U + 2U,
  // Bounds the wait also if the cycle counter does not run.
  kSpiSuspendPolls = 64U * kSpiSuspendUs
};
static const uint32_t kSpiFlagsClear =
    SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC |
    SPI_IFCR_CRCEC | SPI_IFCR_TIFREC | SPI_IFCR_MODFC | SPI_IFCR_TSERFC |
    SPI_IFCR_SUSPC;
static bool SpiSuspend(void) {
  if (!(LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_CSTART)) {
    return true;
  }
  LL_SPI_SuspendMasterTransfer(SPI4);
  const uint32_t start = DWT->CYCCNT;
  for (unsigned i = 0; i < kSpiSuspendPolls; ++i) {
    if (!(LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_CSTART)) {
      return true;
    }
    if (DWT->CYCCNT - start >= kSpiSuspendUs * cycles_per_us) {
      break;
    }
  }
  ++gSensorBoardFaults.suspend_timeouts;
  return false;
}
static void SpiDrainRx(void) {
  // RM0455 55.4.12 and 55.5.2: drain before clearing OVR and disabling.
  // The FIFO is empty and inaccessible at SPE=0 (ES0478 2.17.3).
  if (!(LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_SPE)) {
    return;
  }
  // The same bound also applies if a broken peripheral never clears RXWNE.
  for (unsigned i = 0; i < kSensorBoardFrames; ++i) {
    const uint32_t sr = LL_SPI_ReadReg(SPI4, SR);
    RecordSpiError(sr);
    if (!(sr & (SPI_SR_RXWNE | SPI_SR_RXPLVL))) {
      break;
    }
    (void)LL_SPI_ReceiveData16(SPI4);
  }
}
static void SpiDisable(void) {
  SpiDrainRx();
  LL_SPI_WriteReg(SPI4, IFCR, kSpiFlagsClear);
  LL_SPI_WriteReg(SPI4, CR1, 0U);
  LL_SPI_WriteReg(SPI4, IER, 0U);
  LL_SPI_WriteReg(SPI4, IFCR, kSpiFlagsClear);
  LL_SPI_WriteReg(SPI4, CR2, 0U);
  LL_SPI_WriteReg(SPI4, CFG1, SpiCfg1());
  LL_SPI_WriteReg(SPI4, CFG2, SpiCfg2());
  __DSB();
}
static bool SpiIdle(void) {
  RecordSpiError(LL_SPI_ReadReg(SPI4, SR));
  bool suspended = SpiSuspend();
  SpiDisable();
  const bool cut = !suspended;
  if (cut) {
    stop_flags |= kSensorBoardStopSuspendTimeout;
    /* The transfer did not suspend in time (counted in suspend_timeouts);
       SPE=0 has ended it, abruptly. The procedure once more: with CSTART
       now clear its suspend passes at once, so the stop is judged by the
       read-back below, not by the suspend. A SPI4 that reads back idle is
       no failed stop and no 50 ms sensor fault, but the cut
       may have left the ADS7953 mid-frame, so the next scan is failed on
       purpose. A SPE that does not clear keeps CSTART set, the
       second suspend times out too, and the stop fails. */
    suspended = SpiSuspend();
    SpiDisable();
  }
  const bool regs = SpiRegsIdle();
  if (regs && !NssPin()) {
    // Only over a disabled, configured SPI4: NSS is then driven high.
    NssPinAttach();
    if (nss_attached) {
      ++gSensorBoardFaults.pin_repairs;
    }
  }
  nss_attached = nss_attached || (regs && NssPin());
  spi_ready = suspended && regs && NssPin();
  if (!spi_ready && !spi_restore_failed) {
    ++gSensorBoardFaults.spi_restore_failures;
  }
  spi_restore_failed = !spi_ready;
  spi_suspect = spi_suspect || (cut && spi_ready);
  return spi_ready;
}
// RM0455 17.3: DMAMUX1 channels 0..7 belong to DMA1, including USART1.
static DMAMUX_Channel_TypeDef* Dma1MuxChannel(unsigned channel) {
  return (DMAMUX_Channel_TypeDef*)(DMAMUX1_Channel0_BASE +
                                   channel * sizeof(DMAMUX_Channel_TypeDef));
}
static bool RecoveryDue(void) {
  return !recovery_attempted ||
         SensorBoardNowUs() - last_recovery_us >= kSensorFaultRetryUs;
}
static bool SpiRecover(bool pending_led_on) {
  // RCC resets the whole DMA2 controller. Its only clients are the SPI4
  // and TIM17 optical streams. A pending ON word can only reach here after
  // the normal stop has expired.
  if (!pending_led_on && ((GPIOA->ODR & (L_SEN_LED_Pin | C_SEN_LED_Pin)) ||
                          (GPIOB->ODR & G_SEN_LED_Pin) || TIM17->DIER ||
                          (TIM17->CR1 & TIM_CR1_CEN))) {
    return false;
  }
  RecordSpiError(LL_SPI_ReadReg(SPI4, SR));
  if (!SpiSuspend()) {
    stop_flags |= kSensorBoardStopSuspendTimeout;
    spi_suspect = true;
  }
  LL_GPIO_SetOutputPin(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin);
  NssPinMode(LL_GPIO_MODE_OUTPUT);
  if (LL_GPIO_GetPinMode(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin) !=
          LL_GPIO_MODE_OUTPUT ||
      !(LINE_ADC_nCS_GPIO_Port->ODR & LINE_ADC_nCS_Pin)) {
    return false;
  }
  spi_ready = false;
  nss_attached = false;
  uint32_t dma1_mux[8];
  for (unsigned i = 0; i < 8U; ++i) {
    dma1_mux[i] = Dma1MuxChannel(i)->CCR;
  }
  const uint32_t primask = __get_PRIMASK();
  if (pending_led_on) {
    // Keep the cutoff armed until this short register sequence. Stop new
    // TIM17 requests, drive OFF, then discard DMA2's queued ON word by
    // resetting the controller. Drive OFF again with reset asserted in
    // case a BSRR write was already in flight. Only these accesses are
    // atomic against preemption, which could otherwise stretch that gap.
    __disable_irq();
    TIM17->DIER = 0;
    TIM17->CR1 = 0;
    Off();
    __DSB();
  }
  LL_AHB1_GRP1_ForceReset(LL_AHB1_GRP1_PERIPH_DMA2);
  __DSB();
  if (pending_led_on) {
    Off();
    __DSB();
    __set_PRIMASK(primask);
  }
  LL_APB2_GRP1_ForceReset(LL_APB2_GRP1_PERIPH_SPI4);
  __DSB();
  LL_AHB1_GRP1_ReleaseReset(LL_AHB1_GRP1_PERIPH_DMA2);
  LL_APB2_GRP1_ReleaseReset(LL_APB2_GRP1_PERIPH_SPI4);
  // Read both RCC registers and complete the barrier before touching either
  // peripheral. The previous reset path lost writes across the APB bridge.
  const uint32_t apb2_reset = RCC->APB2RSTR;
  const uint32_t ahb1_reset = RCC->AHB1RSTR;
  __DSB();
  if (ahb1_reset & RCC_AHB1RSTR_DMA2RST) {
    return false;
  }
  for (unsigned i = 0; i < 8U; ++i) {
    DMAMUX_Channel_TypeDef* channel = Dma1MuxChannel(i);
    if (channel->CCR != dma1_mux[i]) {
      channel->CCR = dma1_mux[i];
      ++gSensorBoardFaults.dmamux1_repairs;
    }
  }
  if ((apb2_reset & RCC_APB2RSTR_SPI4RST) || !OpticalStreamsStopped() ||
      DMA2_Stream1->NDTR || DMA2_Stream3->NDTR) {
    return false;
  }
  SpiDisable();
  if (!SpiRegsIdle()) {
    return false;
  }
  NssPinAttach();
  spi_ready = NssPin();
  nss_attached = spi_ready;
  if (spi_ready) {
    spi_restore_failed = false;
  }
  return spi_ready;
}
/* An ON word TIM17 can still write: its counter runs with the request enabled
   and the stream still holds both words. */
static bool LedOnPending(void) {
  if (!(TIM17->CR1 & TIM_CR1_CEN)) {
    return false;
  }
  return ((TIM17->DIER & TIM_DIER_CC1DE) && (DMA2_Stream6->CR & DMA_SxCR_EN) &&
          DMA2_Stream6->NDTR == 2U) ||
         ((TIM17->DIER & TIM_DIER_UDE) && (DMA2_Stream7->CR & DMA_SxCR_EN) &&
          DMA2_Stream7->NDTR == 2U);
}
/* The LED's stop, in an order that keeps a hardware turn-off at every step:
   a CPU halt after any step leaves the LED off, or
   lit with TIM17 still armed to write its OFF words. Disarming waits for any
   ON word still to come (at most 2 us after the arm): cancelling it instead
   could leave a late ON with no OFF behind it. Each step returns false when
   the stop must be tried again later. */
static bool LedLetPendingOnPass(void) {
  if (LedOnPending()) {
    Off();
    return false;
  }
  return true;
}
static bool LedOff(void) {
  // No ON word can come any more: this off is final once written.
  Off();
  __DSB();
  return true;
}
static bool LedDisarm(void) {
  TIM17->DIER = 0;
  TIM17->CR1 = 0;
  return true;
}
static bool LedStreamsStop(void) {
  DMA2_Stream6->CR &= ~DMA_SxCR_EN;
  DMA2_Stream7->CR &= ~DMA_SxCR_EN;
  Off();
  return true;
}
static bool (*const kLedStop[])(void) = {LedLetPendingOnPass, LedOff, LedDisarm,
                                         LedStreamsStop};
enum { kLedStopSteps = sizeof(kLedStop) / sizeof(kLedStop[0]) };
// Runs the first `steps` steps of the LED stop; false to try again later.
static bool LedStop(size_t steps) {
  for (size_t i = 0; i < steps; ++i) {
    if (!kLedStop[i]()) {
      return false;
    }
  }
  return true;
}
/* The end of every release (and of init): SPI4 and
   marker streams stopped, the LED off, SPI4 back to idle, the consecutive
   failure count and the SpiRecover after three. `forced`: the deadline
   passed, a DMA reset is allowed. */
static SensorStatus StopSettle(bool pending_led_on, bool forced) {
  /* EN can clear asynchronously. No rearm is possible until the streams and
     regular ADC conversions have stopped and the LED is confirmed off. */
  DMA2_Stream1->CR &= ~DMA_SxCR_EN;
  DMA2_Stream3->CR &= ~DMA_SxCR_EN;
  if (LL_ADC_REG_IsConversionOngoing(ADC1)) {
    LL_ADC_REG_StopConversion(ADC1);
  }
  if (LL_ADC_REG_IsConversionOngoing(ADC2)) {
    LL_ADC_REG_StopConversion(ADC2);
  }
  DMA1_Stream0->CR &= ~DMA_SxCR_EN;
  DMA1_Stream1->CR &= ~DMA_SxCR_EN;
  Off();
  if (!MarkerStreamsStopped() || LL_ADC_REG_IsConversionOngoing(ADC1) ||
      LL_ADC_REG_IsConversionOngoing(ADC2)) {
    if (!forced) {
      return kSensorBusy;
    }
    /* past the LED cap (the stop deadline) a marker ADC
       or stream that still has not stopped is an error, not the flag held
       for good: sensor.c's fault retries it (take, release) every
       fault_retry_us, the starts refused meanwhile (permit 0, the units
       not idle). The LED is off (Off above).: a battery
       conversion stuck with them is over as well, so the retry's take is
       not refused for good; a start is still refused while ADC1 converts
       (SetHardwareIdle). */
    battery_active = false;
    ++gSensorBoardSetCounters.marker_stop_timeouts;
    return kSensorError;
  }
  const bool dma_reset_required = pending_led_on || !OpticalStreamsStopped();
  if (dma_reset_required) {
    if (!forced) {
      return kSensorBusy;
    }
    recovery_pending = true;
  }
  Off();
  __DSB();
  LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_REG_SetDataTransferMode(ADC2, LL_ADC_REG_DR_TRANSFER);
  battery_active = false;
  // Every stop, not only one with a frame running: a start refused for
  // SPI4's state must still find it restored.
  const bool reset_held =
      recovery_pending && ((RCC->APB2RSTR & RCC_APB2RSTR_SPI4RST) ||
                           (RCC->AHB1RSTR & RCC_AHB1RSTR_DMA2RST));
  bool idle = !dma_reset_required && !reset_held && SpiIdle();
  if (scan_failed || !idle) {
    if (consecutive_scan_failures < kScanFailuresBeforeRecovery) {
      ++consecutive_scan_failures;
    }
    scan_failed = false;
    recovery_pending = recovery_pending ||
                       consecutive_scan_failures == kScanFailuresBeforeRecovery;
  } else {
    recovery_pending = false;
  }
  if (recovery_pending && RecoveryDue()) {
    idle = SpiRecover(pending_led_on);
    last_recovery_us = SensorBoardNowUs();
    recovery_attempted = true;
    if (idle) {
      ++gSensorBoardFaults.recoveries;
      recovery_pending = false;
    } else {
      ++gSensorBoardFaults.recovery_failures;
      if (pending_led_on && LedOnPending()) {
        return kSensorBusy;
      }
    }
  } else if (idle) {
    // SPI4 still reads back correctly. Let the next pair run, even when its
    // predecessor failed and a further RCC reset is not due yet.
    recovery_pending = false;
  }
  previous_stop_flags = stop_flags;
  stop_flags = 0U;
  return idle ? kSensorDone : kSensorError;
}
static void SetReset(void);
bool SensorBoardInit(uint32_t timer_hz) {
  ready = false;
  init_phase = 0;
  consecutive_scan_failures = 0U;
  recovery_attempted = false;
  scan_failed = recovery_pending = false;
  stop_flags = previous_stop_flags = 0U;
  SetReset();
  if (timer_hz < 1000000U || timer_hz % 1000000U) {
    return false;
  }
  /* TIM5 (APB1) and TIM17 (APB2) run from the same kernel clock (both
     prescalers /2, timer_hz): 1 MHz each with the same PSC. */
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);
  LL_DBGMCU_APB1_GRP1_UnFreezePeriph(LL_DBGMCU_APB1_GRP1_TIM5_STOP);
  TIM5->CR1 = 0;
  TIM5->DIER = 0;
  TIM5->SR = 0;
  TIM5->PSC = timer_hz / 1000000U - 1U;
  NVIC_DisableIRQ(SPI4_IRQn);
  NVIC_DisableIRQ(TIM5_IRQn);
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM17);
  LL_DBGMCU_APB2_GRP1_UnFreezePeriph(LL_DBGMCU_APB2_GRP1_TIM17_STOP);
  TIM17->CR1 = 0;
  TIM17->DIER = 0;
  TIM17->CCER = 0;
  TIM17->CCMR1 = 0;
  TIM17->RCR = 0;
  TIM17->PSC = timer_hz / 1000000U - 1U;
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA2);
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cycles_per_us = SystemCoreClock / 1000000U;
  if (!cycles_per_us) {
    return false;
  }
  time_last_cycles = DWT->CYCCNT;
  time_us = 0;
  time_remainder = 0;
  DMA1_Stream0->CR &= ~DMA_SxCR_EN;
  DMA1_Stream1->CR &= ~DMA_SxCR_EN;
  // PE4 (a GPIO held high by the generated init) becomes NSS once SPI4
  // reads back configured; otherwise it stays high and the sensor fails.
  // The LED off and every unit stopped, as a release with nothing running.
  if (LedStop(kLedStopSteps)) {
    (void)StopSettle(false, false);
  }
  if (!SpiIdle()) {
    return false;
  }
  init_mark = SensorBoardNowUs();
  return true;
}
SensorStatus SensorBoardPollInit(uint32_t now) {
  if (ready) {
    return kSensorDone;
  }
  if (now - init_mark >= 20000U) {
    return kSensorError;
  }
  if (init_phase == 0) {
    if (!StreamsStopped() || (DMA1_Stream0->CR & DMA_SxCR_EN) ||
        (DMA1_Stream1->CR & DMA_SxCR_EN)) {
      return kSensorBusy;
    }
    if (LL_ADC_IsEnabled(ADC1) || LL_ADC_IsEnabled(ADC2)) {
      return kSensorError;
    }
    LL_ADC_StartCalibration(ADC1, LL_ADC_CALIB_OFFSET_LINEARITY,
                            LL_ADC_SINGLE_ENDED);
    LL_ADC_StartCalibration(ADC2, LL_ADC_CALIB_OFFSET_LINEARITY,
                            LL_ADC_SINGLE_ENDED);
    init_phase = 1;
    return kSensorBusy;
  }
  if (init_phase == 1) {
    if (LL_ADC_IsCalibrationOnGoing(ADC1) ||
        LL_ADC_IsCalibrationOnGoing(ADC2)) {
      return kSensorBusy;
    }
    calibration_done_us = now;
    init_phase = 2;
    return kSensorBusy;
  }
  if (init_phase == 2) {
    /* More than four ADC kernel cycles after ADCAL clears (25 MHz).
       Keep this asynchronous even when the owner is called back immediately. */
    if (now - calibration_done_us < 1U) {
      return kSensorBusy;
    }
    LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DR_TRANSFER);
    LL_ADC_REG_SetDataTransferMode(ADC2, LL_ADC_REG_DR_TRANSFER);
    LL_ADC_ClearFlag_ADRDY(ADC1);
    LL_ADC_ClearFlag_ADRDY(ADC2);
    LL_ADC_Enable(ADC1);
    LL_ADC_Enable(ADC2);
    init_phase = 3;
    return kSensorBusy;
  }
  if (!LL_ADC_IsActiveFlag_ADRDY(ADC1) || !LL_ADC_IsActiveFlag_ADRDY(ADC2)) {
    return kSensorBusy;
  }
  ready = true;
  return kSensorDone;
}
/* TIM17 stopped with its period ARR + 1 ticks, CCR1 = 1, and DMA2 S6/S7
   holding the two words of group A (CH1) and B (UP), ON then OFF, the
   requests still disabled. The caller sets CNT, then enables both requests,
   then CEN. No ON-producing UG is issued with the requests enabled: a CPU
   halt between such a UG and CEN could latch B ON. */
static void LedArm(uint32_t arr) {
  Off();
  TIM17->CR1 = 0;
  TIM17->DIER = 0;
  TIM17->ARR = arr;
  TIM17->CCR1 = 1;
  TIM17->EGR = TIM_EGR_UG;
  TIM17->SR = 0;
  pulse_a[0] = L_SEN_LED_Pin | C_SEN_LED_Pin;
  pulse_a[1] = pulse_a[0] << 16;
  pulse_b[0] = G_SEN_LED_Pin;
  pulse_b[1] = pulse_b[0] << 16;
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanDCache_by_Addr(pulse_a, 32);
    SCB_CleanDCache_by_Addr(pulse_b, 32);
  }
  __DSB();
  DMA2->HIFCR = DMA_HIFCR_CFEIF6 | DMA_HIFCR_CDMEIF6 | DMA_HIFCR_CTEIF6 |
                DMA_HIFCR_CHTIF6 | DMA_HIFCR_CTCIF6 | DMA_HIFCR_CFEIF7 |
                DMA_HIFCR_CDMEIF7 | DMA_HIFCR_CTEIF7 | DMA_HIFCR_CHTIF7 |
                DMA_HIFCR_CTCIF7;
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_6, LL_DMAMUX1_REQ_TIM17_CH1);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_7, LL_DMAMUX1_REQ_TIM17_UP);
  const uint32_t mode = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_PSIZE_1 |
                        DMA_SxCR_MSIZE_1 | DMA_SxCR_PL_1;
  DMA2_Stream6->CR = mode;
  DMA2_Stream7->CR = mode;
  DMA2_Stream6->FCR = 0;
  DMA2_Stream7->FCR = 0;
  DMA2_Stream6->PAR = (uint32_t)&GPIOA->BSRR;
  DMA2_Stream7->PAR = (uint32_t)&GPIOB->BSRR;
  DMA2_Stream6->M0AR = (uint32_t)pulse_a;
  DMA2_Stream7->M0AR = (uint32_t)pulse_b;
  DMA2_Stream6->NDTR = 2;
  DMA2_Stream7->NDTR = 2;
  DMA2_Stream6->CR |= DMA_SxCR_EN;
  DMA2_Stream7->CR |= DMA_SxCR_EN;
}
static void AdcClear(ADC_TypeDef* a) {
  LL_ADC_ClearFlag_EOC(a);
  LL_ADC_ClearFlag_EOS(a);
  LL_ADC_ClearFlag_OVR(a);
}
// The four marker channels: ADC1 ch7, ch4 and ADC2 ch0, ch1, flags cleared.
static void MarkerSequence(void) {
  LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS);
  LL_ADC_REG_SetSequencerLength(ADC2, LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS);
  LL_ADC_REG_SetSequencerDiscont(ADC1, LL_ADC_REG_SEQ_DISCONT_DISABLE);
  LL_ADC_REG_SetSequencerDiscont(ADC2, LL_ADC_REG_SEQ_DISCONT_DISABLE);
  LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_7);
  LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_2, LL_ADC_CHANNEL_4);
  LL_ADC_REG_SetSequencerRanks(ADC2, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_0);
  LL_ADC_REG_SetSequencerRanks(ADC2, LL_ADC_REG_RANK_2, LL_ADC_CHANNEL_1);
  AdcClear(ADC1);
  AdcClear(ADC2);
}
static void MarkerDmaStart(uint16_t* a, uint16_t* b) {
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)a, sizeof(marker_a));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)b, sizeof(marker_b));
  }
  DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 |
                DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0 | DMA_LIFCR_CFEIF1 |
                DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CHTIF1 |
                DMA_LIFCR_CTCIF1;
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_0, LL_DMAMUX1_REQ_ADC1);
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_1, LL_DMAMUX1_REQ_ADC2);
  const uint32_t mode =
      DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_1;
  DMA1_Stream0->CR = mode;
  DMA1_Stream1->CR = mode;
  DMA1_Stream0->FCR = 0;
  DMA1_Stream1->FCR = 0;
  DMA1_Stream0->PAR = (uint32_t)&ADC1->DR;
  DMA1_Stream1->PAR = (uint32_t)&ADC2->DR;
  DMA1_Stream0->M0AR = (uint32_t)a;
  DMA1_Stream1->M0AR = (uint32_t)b;
  DMA1_Stream0->NDTR = 2;
  DMA1_Stream1->NDTR = 2;
  LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DMA_TRANSFER_LIMITED);
  LL_ADC_REG_SetDataTransferMode(ADC2, LL_ADC_REG_DMA_TRANSFER_LIMITED);
  __DSB();
  DMA1_Stream0->CR |= DMA_SxCR_EN;
  DMA1_Stream1->CR |= DMA_SxCR_EN;
  LL_ADC_REG_StartConversion(ADC1);
  LL_ADC_REG_StartConversion(ADC2);
}
/* SPI4 kernel is PLL2Q = 31.25 MHz: /2 gives 15.625 MHz. The SPI paces and
   frames the ADS7953 by itself (sensor_board.h): DMA only feeds TXDR on TXP
   and empties RXDR on RXP (RM0455 55.4.14, p.2102), so a late stream only
   stretches a gap; a late RX that fills the 4-word RxFIFO (Table 412,
   p.2080) is an overrun, a scan error. Finite normal DMA streams stop after
   the last frame even if the CPU is halted. */
/* SPI4 and its two streams armed for `frames` words, SPE set: the transfer
   begins at CSTART. The buffers are already written and cleaned. */
static void SpiDmaArm(uint16_t* tx, uint16_t* rx, uint32_t frames) {
  DMA2->LIFCR = 0x0f7d0f7dU;
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_1, LL_DMAMUX1_REQ_SPI4_TX);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_3, LL_DMAMUX1_REQ_SPI4_RX);
  DMA2_Stream1->CR = DMA_SxCR_DIR_0 | DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 |
                     DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_1;
  DMA2_Stream1->PAR = (uint32_t)&SPI4->TXDR;
  DMA2_Stream1->M0AR = (uint32_t)tx;
  DMA2_Stream3->CR =
      DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_1;
  DMA2_Stream3->PAR = (uint32_t)&SPI4->RXDR;
  DMA2_Stream3->M0AR = (uint32_t)rx;
  DMA2_Stream1->FCR = 0;
  DMA2_Stream3->FCR = 0;
  DMA2_Stream1->NDTR = frames;
  DMA2_Stream3->NDTR = frames;
  // RM0455 55.4.14 (p.2103): RXDMAEN, the streams, TXDMAEN, then SPE.
  LL_SPI_SetTransferSize(SPI4, frames);
  LL_SPI_EnableDMAReq_RX(SPI4);
  DMA2_Stream3->CR |= DMA_SxCR_EN;
  DMA2_Stream1->CR |= DMA_SxCR_EN;
  LL_SPI_EnableDMAReq_TX(SPI4);
  LL_SPI_Enable(SPI4);
}
// ADC1 channel 16 (the battery divider), one conversion.
static void BatteryBegin(void) {
  LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_REG_SetSequencerLength(ADC1, LL_ADC_REG_SEQ_SCAN_DISABLE);
  LL_ADC_REG_SetSequencerDiscont(ADC1, LL_ADC_REG_SEQ_DISCONT_DISABLE);
  LL_ADC_REG_SetSequencerRanks(ADC1, LL_ADC_REG_RANK_1, LL_ADC_CHANNEL_16);
  AdcClear(ADC1);
  LL_ADC_REG_StartConversion(ADC1);
  battery_active = true;
}
static SensorStatus BatteryRead(uint16_t* out) {
  if (LL_ADC_IsActiveFlag_OVR(ADC1)) {
    return kSensorError;
  }
  if (!LL_ADC_IsActiveFlag_EOC(ADC1) || LL_ADC_REG_IsConversionOngoing(ADC1)) {
    return kSensorBusy;
  }
  *out = (uint16_t)LL_ADC_REG_ReadConversionData12(ADC1);
  LL_ADC_ClearFlag_EOC(ADC1);
  battery_active = false;
  return kSensorDone;
}
/* ---- The set ----
   One OFF+ON pair in one SPI4 transfer of kSensorBoardSetFrames words, the
   LED switched by TIM17 and DMA2 S6/S7 alone, the ON marker ADC started by
   the TIM5 one-shot interrupt, the SPI4 EOT interrupt once per set. */
enum { kSetTaken = UINT32_MAX };
_Static_assert((uint32_t)kSetTaken == (uint32_t)kSensorHeldTaken, "held()");
#define SET_TX(ch) ((uint16_t)(0x1840U | ((uint32_t)(ch) << 7)))
#define SET_TX16                                                               \
  SET_TX(0), SET_TX(1), SET_TX(2), SET_TX(3), SET_TX(4), SET_TX(5), SET_TX(6), \
      SET_TX(7), SET_TX(8), SET_TX(9), SET_TX(10), SET_TX(11), SET_TX(12),     \
      SET_TX(13), SET_TX(14), SET_TX(15)
/* tx frames 0..15: ch 0..15 (OFF); 16..82: ch f % 16 (discarded, they only
   keep the ADS7953 framed while the LED settles); 83..98: ch 0..15 (ON);
   99, 100: ch 0 (trailing, read back the last two ON channels). */
static const uint16_t kSetTx[] = {SET_TX16, SET_TX16,  SET_TX16,  SET_TX16,
                                  SET_TX16, SET_TX(0), SET_TX(1), SET_TX(2),
                                  SET_TX16, SET_TX(0), SET_TX(0)};
_Static_assert(sizeof(kSetTx) / sizeof(kSetTx[0]) == kSensorBoardSetFrames,
               "set tx table length");
_Static_assert(sizeof(set_tx) >= sizeof(kSetTx) &&
                   sizeof(set_rx) >= sizeof(kSetTx),
               "set DMA buffers");
// The channel tag rx[f] must carry (f >= kSensorBoardSetPipeline).
static uint32_t SetTag(unsigned f) {
  return (kSetTx[f - kSensorBoardSetPipeline] >> 7) & 15U;
}
typedef enum { kSetIdle, kSetPolled } SetState;
volatile SensorBoardSetCounters gSensorBoardSetCounters;
static volatile uint32_t permit_word, set_counter;
// The set whose CSTART is written (0 none): the start has finished.
static volatile uint32_t set_running;
// The set the TIM5 interrupt may start the ON markers for (0 none).
static volatile uint32_t set_marker_number;
static volatile uint32_t set_marker_cause;
static volatile bool set_marker_started;
/* TIM17->CNT read just after the ON markers' start, B's off still pending
   (kSetNoCnt: not started, or read past the off). */
static volatile uint32_t set_marker_cnt;
enum { kSetNoCnt = 0xffffffffU };
// Written by the SPI4 interrupt.
static volatile uint32_t set_eot_cycles, set_eot_number;
/* The ON markers seen converted before B's off minus the margin, in
   hardware time (valid with set_eot_number). */
static volatile bool set_eot_marker_done;
static uint32_t set_start_cycles, take_cycles;
static SetState set_state;
static SensorBoardSet set;
static bool set_suspect;
/* The OFF settle before a start counts from the previous scheduled LED off
   (start + A off) in cycles. `settle_due` is cleared by the first start
   that sees the settle over, so a 32-bit wrap long after a set cannot
   refuse a start (only a start tried exactly a wrap later, about 15 s at
   280 MHz with no start in between, can be refused once, for 120 us). */
static uint32_t last_off_cycles;
static volatile bool settle_due;
static void SetReset(void) {
  acquiring = 0U;
  set_running = 0U;
  set_marker_number = 0U;
  set_marker_cause = 0U;
  set_marker_started = false;
  set_marker_cnt = kSetNoCnt;
  set_eot_number = 0U;
  set_state = kSetIdle;
  settle_due = false;
  permit_word = 0U;
  set_suspect = false;
}
void SensorBoardSetPermit(uint32_t permit) { permit_word = permit; }
uint32_t SensorBoardPermit(void) { return permit_word; }
uint32_t SensorBoardSetCount(void) { return set_counter; }
// Every unit a set uses, stopped and configured, read without writing.
static bool SetHardwareIdle(void) {
  return SpiRegsIdle() && NssPin() && StreamsStopped() &&
         !(TIM17->CR1 & TIM_CR1_CEN) && !(TIM5->CR1 & TIM_CR1_CEN) &&
         !LL_ADC_REG_IsConversionOngoing(ADC1) &&
         !LL_ADC_REG_IsConversionOngoing(ADC2);
}
/* Decision: the set path needs SPI4 at /2 (the timing table is asserted for
   it); the /4 and /8 builds are diagnostics of the old scan only, and their
   starts are refused as not ready. */
static bool SetReady(void) {
  return kSensorBoardSpiDiv == 2 && ready && spi_ready && !battery_active;
}
/* A counter two tasks may bump (controlTask's and sensorTask's starts). */
static void Count(volatile uint32_t* counter) {
  __atomic_fetch_add(counter, 1U, __ATOMIC_RELAXED);
}
// The flag from 0 to `value` (LDREX/STREX): false if anyone holds it.
static bool FlagTake(uint32_t value) {
  uint32_t expected = 0U;
  return __atomic_compare_exchange_n(&acquiring, &expected, value, false,
                                     __ATOMIC_SEQ_CST, __ATOMIC_SEQ_CST);
}
static uint32_t NextSetNumber(void) {
  const uint32_t number = set_counter + 1U;
  return number == 0U || number == kSetTaken ? 1U : number;
}
bool SensorBoardStart(uint32_t permit) {
  /* the flag is taken by LDREX/STREX, never with FOC
     masked; PRIMASK only around the three starts below. The checks come
     first (SPI4 reads are slow), then the take; the number and the permit
     are read again once the flag is ours (a failed release zeroes the
     permit before it frees the flag), and a changed one gives it back.
     Only a higher-priority task can see that brief hold, as busy. */
  volatile SensorBoardSetCounters* c = &gSensorBoardSetCounters;
  if (acquiring) {
    Count(&c->refused_busy);
    return false;
  }
  if (!permit || permit != permit_word) {
    Count(&c->refused_permit);
    return false;
  }
  if (!SetHardwareIdle() || !SetReady()) {
    Count(&c->refused_not_ready);
    return false;
  }
  if (settle_due &&
      DWT->CYCCNT - last_off_cycles < kSensorOffSettleUs * cycles_per_us) {
    Count(&c->refused_settle);
    return false;
  }
  const uint32_t number = NextSetNumber();
  if (!FlagTake(number)) {
    Count(&c->refused_busy);
    return false;
  }
  if (permit != permit_word || NextSetNumber() != number) {
    __atomic_store_n(&acquiring, 0U, __ATOMIC_SEQ_CST);
    Count(permit != permit_word ? &c->refused_permit : &c->refused_busy);
    return false;
  }
  settle_due = false;
  set_counter = number;
  Count(&c->started);
  // The flag is ours: configure everything with nothing running.
  set = (SensorBoardSet){.number = number, .permit = permit};
  set_state = kSetIdle;
  set_marker_cause = 0U;
  set_marker_started = false;
  set_marker_cnt = kSetNoCnt;
  set_eot_number = 0U;
  set_suspect = spi_suspect;
  spi_suspect = false;
  memcpy(set_tx, kSetTx, sizeof(kSetTx));
  memset(set_rx, 0, sizeof(set_rx));
  memset(marker_on_a, 0, sizeof(marker_on_a));
  memset(marker_on_b, 0, sizeof(marker_on_b));
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanDCache_by_Addr((uint32_t*)set_tx, sizeof(set_tx));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)set_rx, sizeof(set_rx));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)marker_on_a,
                                      sizeof(marker_on_a));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)marker_on_b,
                                      sizeof(marker_on_b));
  }
  // OFF markers now: the LED is off (settled) until B on at 43 us.
  MarkerSequence();
  MarkerDmaStart(marker_a, marker_b);
  // EOTIE and MODFIE written at SPE=0 (the flags cleared first).
  LL_SPI_WriteReg(SPI4, IFCR, kSpiFlagsClear);
  LL_SPI_WriteReg(SPI4, IER, SPI_IER_EOTIE | SPI_IER_MODFIE);
  SpiDmaArm(set_tx, set_rx, kSensorBoardSetFrames);
  NVIC_ClearPendingIRQ(SPI4_IRQn);
  NVIC_EnableIRQ(SPI4_IRQn);
  LedArm(kSensorBoardSetLedArr);
  TIM17->CNT = kSensorBoardSetLedCnt;  // First UP (B on) 43 ticks after CEN.
  TIM17->DIER = TIM_DIER_CC1DE | TIM_DIER_UDE;
  // TIM5 one-shot: CNT 0, update (the interrupt) after ARR + 1 ticks.
  TIM5->CR1 = 0;
  TIM5->DIER = 0;
  TIM5->ARR = kSensorBoardSetMarkerUs - 1U;
  TIM5->CNT = 0;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0;
  TIM5->DIER = TIM_DIER_UIE;
  NVIC_ClearPendingIRQ(TIM5_IRQn);
  NVIC_EnableIRQ(TIM5_IRQn);
  set_marker_number = number;
  __DSB();
  /* Decision: start_cycles is read just before TIM17 CEN, so it is never
     later than any of the three starts: the scheduled LED off it gives is
     never later than the real one (the OFF settle is never short), and the
     recorded length is at most a few cycles long. The centre is off by
     those cycles, below 0.1 us. */
  const uint32_t primask = __get_PRIMASK();
  __disable_irq();
  set_start_cycles = DWT->CYCCNT;
  TIM17->CR1 = TIM_CR1_CEN;
  TIM5->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
  LL_SPI_StartMasterTransfer(SPI4);
  set_running = number;
  __set_PRIMASK(primask);
  return true;
}
// sensorTask only; the flag by LDREX/STREX.
bool SensorBoardTake(void) {
  if (battery_active || !FlagTake(kSetTaken)) {
    Count(&gSensorBoardSetCounters.refused_busy);
    return false;
  }
  take_cycles = DWT->CYCCNT;
  return true;
}
static bool MarkerAdcIdle(void);
/* TIM17->CNT at the ON markers' earliest start (165 us
   from the start; CNT counts from 0 at B on, 43 us). B's stream can still
   hold its OFF word just after the wrap (B's off, 208 us; the DMA write
   follows the update event): a smaller CNT read with that word pending was
   read past the off. */
enum { kSetMarkerMinCnt = kSensorBoardSetMarkerUs - 1 - kSensorBoardSetBOnUs };
_Static_assert((int)kSetMarkerMinCnt > (int)kSensorBoardSetLedDmaUs,
               "no CNT past the wrap reaches the lower bound");
/* B's off (TIM17's wrap) is at least `after_us` after a TIM17->CNT of
   `cnt` read while B was lit, and that CNT is not past the wrap. */
static bool BeforeBOff(uint32_t cnt, uint32_t after_us) {
  return cnt != kSetNoCnt && cnt >= (uint32_t)kSetMarkerMinCnt &&
         cnt + after_us <= TIM17->ARR + 1U;
}
bool SensorBoardSpiIrq(void) {
  // Masks its own line first: IER = 0 alone once did not stop SPI3.
  NVIC_DisableIRQ(SPI4_IRQn);
  set_eot_cycles = DWT->CYCCNT;
  /* converted, then TIM17->CNT, then
     B's stream still holding its OFF word: the conversion ended before
     that CNT, and that CNT is before B's off (a wrap between shows in the
     count). Under this set's number (written after it). */
  bool done = false;
  if (set_marker_started && MarkerAdcIdle()) {
    const uint32_t cnt = TIM17->CNT;
    done = (TIM17->CR1 & TIM_CR1_CEN) && DMA2_Stream7->NDTR == 1U &&
           BeforeBOff(cnt, kSensorBoardSetMarkerMarginUs);
  }
  set_eot_marker_done = done;
  __DMB();
  set_eot_number = acquiring;
  return true;
}
static bool MarkerAdcIdle(void) {
  return MarkerStreamsStopped() && !DMA1_Stream0->NDTR && !DMA1_Stream1->NDTR &&
         !LL_ADC_REG_IsConversionOngoing(ADC1) &&
         !LL_ADC_REG_IsConversionOngoing(ADC2);
}
void SensorBoardMarkerIrq(void) {
  TIM5->SR = 0;
  TIM5->CR1 = 0;
  const uint32_t number = set_marker_number;
  set_marker_number = 0U;
  if (!number || number != acquiring) {
    return;  // Disarmed by the poll or the release: the set is gone.
  }
  // CNT first: a B off between the two reads then shows in S7's count.
  const uint32_t cnt = TIM17->CNT;
  const uint32_t ndtr_a = DMA2_Stream6->NDTR, ndtr_b = DMA2_Stream7->NDTR;
  if (!(TIM17->CR1 & TIM_CR1_CEN) || ndtr_a != 1U || ndtr_b != 1U ||
      cnt < (uint32_t)kSetMarkerMinCnt || cnt > TIM17->ARR ||
      TIM17->ARR - cnt + 1U <= kSensorBoardSetMarkerGuardUs) {
    set_marker_cause |= kSensorBoardSetMarkerLate;
    return;
  }
  // The OFF markers started at the start, two conversions: done long ago.
  if (!MarkerAdcIdle()) {
    set_marker_cause |= kSensorBoardSetMarkerMissing;
    return;
  }
  DMA1->LIFCR = DMA_LIFCR_CFEIF0 | DMA_LIFCR_CDMEIF0 | DMA_LIFCR_CTEIF0 |
                DMA_LIFCR_CHTIF0 | DMA_LIFCR_CTCIF0 | DMA_LIFCR_CFEIF1 |
                DMA_LIFCR_CDMEIF1 | DMA_LIFCR_CTEIF1 | DMA_LIFCR_CHTIF1 |
                DMA_LIFCR_CTCIF1;
  /* Decision: DMNGT back to DR then to one-shot re-arms the ADC's DMA
     requests after the OFF markers' one-shot transfer completed (the old
     scan wrote DMNGT at every start, proven on the robot); ADSTART is 0
     here, so DMNGT is writable. */
  LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_REG_SetDataTransferMode(ADC2, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_REG_SetDataTransferMode(ADC1, LL_ADC_REG_DMA_TRANSFER_LIMITED);
  LL_ADC_REG_SetDataTransferMode(ADC2, LL_ADC_REG_DMA_TRANSFER_LIMITED);
  DMA1_Stream0->M0AR = (uint32_t)marker_on_a;
  DMA1_Stream1->M0AR = (uint32_t)marker_on_b;
  DMA1_Stream0->NDTR = 2;
  DMA1_Stream1->NDTR = 2;
  __DSB();
  DMA1_Stream0->CR |= DMA_SxCR_EN;
  DMA1_Stream1->CR |= DMA_SxCR_EN;
  LL_ADC_REG_StartConversion(ADC1);
  LL_ADC_REG_StartConversion(ADC2);
  // the start's hardware time, B still lit after the read.
  const uint32_t started = TIM17->CNT;
  set_marker_cnt = DMA2_Stream7->NDTR == 1U ? started : kSetNoCnt;
  set_marker_started = true;
}
/* Both LED streams can write nothing more: each wrote its OFF word (real DMA
   clears EN at a zero count) or stopped on an error. Only then may the CPU
   touch TIM17 or the streams (design 10). */
static bool LedStreamsStopped(void) {
  return !(DMA2_Stream6->CR & DMA_SxCR_EN) && !(DMA2_Stream7->CR & DMA_SxCR_EN);
}
/* stopped with both OFF words written (count 0). A stream
   stopped on an error leaves a count: the LED it drives may still be on
   until the release's Off. */
static bool SetLedDone(void) {
  return LedStreamsStopped() && !DMA2_Stream6->NDTR && !DMA2_Stream7->NDTR;
}
static const uint32_t kSetLedDmaErrors = DMA_HISR_TEIF6 | DMA_HISR_DMEIF6 |
                                         DMA_HISR_FEIF6 | DMA_HISR_TEIF7 |
                                         DMA_HISR_DMEIF7 | DMA_HISR_FEIF7;
static const uint32_t kSetMarkerDmaErrors = DMA_LISR_TEIF0 | DMA_LISR_DMEIF0 |
                                            DMA_LISR_FEIF0 | DMA_LISR_TEIF1 |
                                            DMA_LISR_DMEIF1 | DMA_LISR_FEIF1;
// The record of one measured length (0: the interrupt did not run).
static void LengthRecord(uint32_t cycles) {
  volatile SensorBoardSetCounters* c = &gSensorBoardSetCounters;
  if (!cycles) {
    ++c->length_unmeasured;
    return;
  }
  if (cycles > c->max_length_cycles) {
    c->max_length_cycles = cycles;
  }
  const uint32_t nominal = kSensorBoardSetEotNs * cycles_per_us / 1000U;
  const uint32_t over_us =
      cycles > nominal ? (cycles - nominal) / cycles_per_us : 0U;
  unsigned bin = 0U;
  while (bin + 1U < kSensorBoardSetLengthBins && over_us >= (1U << bin)) {
    ++bin;
  }
  ++c->length_bins[bin];
  c->length +=
      cycles > nominal + kSensorBoardSetLengthToleranceUs * cycles_per_us ? 1U
                                                                          : 0U;
}
SensorStatus SensorBoardSetPoll(SensorBoardSet* out) {
  const uint32_t number = acquiring;
  if (!out || !number || number == kSetTaken) {
    return kSensorError;
  }
  if (set_running != number) {
    return kSensorBusy;  // Its start is still writing (another task).
  }
  if (set_state == kSetPolled) {
    *out = set;
    return set.valid ? kSensorDone : kSensorError;
  }
  const uint32_t elapsed = DWT->CYCCNT - set_start_cycles;
  const bool overdue = elapsed > kSensorBoardSetOverdueUs * cycles_per_us;
  const uint32_t sr = LL_SPI_ReadReg(SPI4, SR);
  const bool errors =
      (sr & kSpiErrors) || (DMA2->LISR & kSpiDmaErrors) ||
      (DMA2->HISR & kSetLedDmaErrors) || (DMA1->LISR & kSetMarkerDmaErrors) ||
      LL_ADC_IsActiveFlag_OVR(ADC1) || LL_ADC_IsActiveFlag_OVR(ADC2);
  const bool eot = set_eot_number == number || (sr & SPI_SR_EOT);
  const bool spi_done = eot && !DMA2_Stream1->NDTR && !DMA2_Stream3->NDTR &&
                        !(LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_CSTART);
  if (!overdue &&
      (!LedStreamsStopped() ||
       (!errors && (!SetLedDone() || !spi_done || !MarkerAdcIdle())))) {
    return kSensorBusy;
  }
  /* Complete (or overdue). A TIM5 interrupt that has not run by now (after
     both LED offs, past the 193 us limit) is disarmed: its markers are
     late. TIM5's own line is masked first, so it cannot start the ADC between the check and here;
     a pending one is cleared by the release. */
  NVIC_DisableIRQ(TIM5_IRQn);
  if (set_marker_number == number) {
    set_marker_number = 0U;
    set_marker_cause |= kSensorBoardSetMarkerLate;
  }
  TIM5->DIER = 0;
  TIM5->CR1 = 0;
  uint32_t cause = set_marker_cause;
  /* the ON markers must be
     converted by B's off minus the margin, in hardware time. Seen so by
     the EOT interrupt, or bounded: the start's TIM17->CNT plus the longest
     conversion (injected included). Otherwise late, also for a set whose
     interrupt did not run (no "unmeasured is valid"). */
  if (set_marker_started &&
      !(set_eot_number == number && set_eot_marker_done) &&
      !BeforeBOff(set_marker_cnt, kSensorBoardSetMarkerConvUs +
                                      kSensorBoardSetMarkerMarginUs)) {
    cause |= kSensorBoardSetMarkerLate;
    ++gSensorBoardSetCounters.marker_eot_late;
  }
  if (!SetLedDone() || !spi_done || !MarkerAdcIdle()) {
    cause |= errors ? 0U : kSensorBoardSetTimeout;
  }
  if (sr & kSpiErrors) {
    RecordSpiError(sr);
    ++gSensorBoardFaults.spi_errors;
    cause |= kSensorBoardSetSpiError;
  }
  if ((DMA2->LISR & kSpiDmaErrors) || (DMA2->HISR & kSetLedDmaErrors) ||
      (DMA1->LISR & kSetMarkerDmaErrors)) {
    ++gSensorBoardFaults.dma_errors;
    cause |= kSensorBoardSetDmaError;
  }
  if (LL_ADC_IsActiveFlag_OVR(ADC1) || LL_ADC_IsActiveFlag_OVR(ADC2)) {
    ++gSensorBoardFaults.adc_overruns;
    cause |= kSensorBoardSetDmaError;
  }
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_InvalidateDCache_by_Addr((uint32_t*)set_rx, sizeof(set_rx));
    SCB_InvalidateDCache_by_Addr((uint32_t*)marker_a, sizeof(marker_a));
    SCB_InvalidateDCache_by_Addr((uint32_t*)marker_b, sizeof(marker_b));
    SCB_InvalidateDCache_by_Addr((uint32_t*)marker_on_a, sizeof(marker_on_a));
    SCB_InvalidateDCache_by_Addr((uint32_t*)marker_on_b, sizeof(marker_on_b));
  }
  __DSB();
  if (spi_done) {
    for (unsigned f = kSensorBoardSetPipeline; f < kSensorBoardSetFrames; ++f) {
      if ((uint32_t)(set_rx[f] >> 12) != SetTag(f)) {
        ++gSensorBoardFaults.tag_mismatches;
        cause |= kSensorBoardSetTagError;
        break;
      }
    }
    /* Decision: the length up
       to the EOT interrupt's DWT is recorded only. The interrupt (NVIC 6)
       can be held back by FOC (NVIC 4) or a BASEPRI section, and that
       cannot be told from a stretched SCK here. Stretch detection comes
       with the hardware-time copy, once the NDTR copies are proven on the
       robot; until then the record only. */
    set.length_cycles =
        set_eot_number == number ? set_eot_cycles - set_start_cycles : 0U;
    LengthRecord(set.length_cycles);
  }
  if (set_suspect) {
    // The first set after a cut transfer: its frames may be misaligned.
    set_suspect = false;
    ++gSensorBoardFaults.suspect_scans;
    cause |= kSensorBoardSetSuspect;
  }
  for (unsigned i = 0; i < kSensorBoardSetChannels; ++i) {
    set.off[i] = set_rx[kSensorBoardSetOffRx + i] & 0xfffU;
    set.on[i] = set_rx[kSensorBoardSetOnRx + i] & 0xfffU;
  }
  memcpy(&set.off[16], marker_a, 2 * sizeof(uint16_t));
  memcpy(&set.off[18], marker_b, 2 * sizeof(uint16_t));
  memcpy(&set.on[16], marker_on_a, 2 * sizeof(uint16_t));
  memcpy(&set.on[18], marker_on_b, 2 * sizeof(uint16_t));
  set.start_cycles = set_start_cycles;
  set.time_cycles =
      set_start_cycles + kSensorBoardSetCenterNs * cycles_per_us / 1000U;
  set.cause = cause;
  set.valid = cause == 0U;
  volatile SensorBoardSetCounters* c = &gSensorBoardSetCounters;
  ++*(set.valid ? &c->valid : &c->invalid);
  c->marker_late += (cause & kSensorBoardSetMarkerLate) ? 1U : 0U;
  c->marker_missing += (cause & kSensorBoardSetMarkerMissing) ? 1U : 0U;
  c->timeout += (cause & kSensorBoardSetTimeout) ? 1U : 0U;
  set_state = kSetPolled;
  *out = set;
  return set.valid ? kSensorDone : kSensorError;
}
SensorStatus SensorBoardRelease(bool failed) {
  const uint32_t number = acquiring;
  if (!number) {
    return kSensorError;
  }
  if (number != kSetTaken && set_running != number) {
    return kSensorBusy;  // Its start is still writing (another task).
  }
  const bool is_set = number != kSetTaken;
  const uint32_t held = DWT->CYCCNT - (is_set ? set_start_cycles : take_cycles);
  // The LED cap past: the stop deadline, as the old Forced stop.
  const bool late = held >= kSensorBoardPulseCapUs * cycles_per_us;
  /* A start is never cancelled: nothing of TIM17 or the LED streams is
     touched before both OFF words are out, unless the LED cap has passed
     (then the old forced path: SpiRecover with the ON word pending). A set
     whose LED went off by itself is released normally however late the
     task comes (a stalled CPU forces nothing). */
  const bool forced = is_set && !LedStreamsStopped() && late;
  if (is_set && !LedStreamsStopped() && !late) {
    return kSensorBusy;
  }
  /* half): the LED went off by the CPU (forced, or
     a stream stopped on an error before its OFF word): the next OFF settle
     counts from now, the CPU's off, not the scheduled one. */
  const bool cpu_off = is_set && (forced || !SetLedDone());
  NVIC_DisableIRQ(TIM5_IRQn);  // Its line, not PRIMASK.
  set_marker_number = 0U;
  TIM5->DIER = 0;
  TIM5->CR1 = 0;
  TIM5->SR = 0;
  NVIC_DisableIRQ(SPI4_IRQn);
  const bool pending_led_on = !LedStop(kLedStopSteps);
  if (pending_led_on && (!late || !RecoveryDue())) {
    return kSensorBusy;
  }
  scan_failed = scan_failed || failed || forced;
  const SensorStatus status = StopSettle(pending_led_on, late);
  if (status == kSensorBusy) {
    return kSensorBusy;  // The flag stays held; the next call goes on.
  }
  if (is_set) {
    /* Decision: a valid set released without `failed` clears the failure
       run (a good pair did so before). */
    if (!failed && status == kSensorDone && set_state == kSetPolled &&
        set.valid) {
      consecutive_scan_failures = 0U;
    }
    gSensorBoardSetCounters.forced_releases += forced ? 1U : 0U;
    // The OFF settle counts from the scheduled off, or from the CPU's off.
    last_off_cycles =
        cpu_off ? DWT->CYCCNT
                : set_start_cycles + kSensorBoardSetAOffUs * cycles_per_us;
    settle_due = true;
  }
  NVIC_ClearPendingIRQ(SPI4_IRQn);
  NVIC_ClearPendingIRQ(TIM5_IRQn);
  set_running = 0U;
  set_state = kSetIdle;
  set_marker_cause = 0U;
  set_eot_number = 0U;
  if (status == kSensorError) {
    /* no start until sensorTask's retry reads SPI4 back idle;
       zeroed before the flag is free, so no start slips in before
       sensor.c's own permit 0. */
    permit_word = 0U;
  }
  __DMB();
  acquiring = 0U;
  return status;
}
bool SensorBoardBatteryStart(void) {
  const uint32_t number = acquiring;
  if (!ready || !number || battery_active ||
      (number != kSetTaken && set_state != kSetPolled) ||
      !MarkerStreamsStopped() || LL_ADC_REG_IsConversionOngoing(ADC1)) {
    return false;
  }
  BatteryBegin();
  return true;
}
SensorStatus SensorBoardBatteryPoll(uint16_t* out) {
  if (!battery_active || !out || !acquiring) {
    return kSensorError;
  }
  return BatteryRead(out);
}
uint32_t SensorBoardHeld(void) { return acquiring; }
/* sensor.c's view of the board (SensorIo). `failed` from sensor.c means
   only "the set was invalid"; the board counts it toward SpiRecover only for
   kSensorBoardSetRecoverCauses (a marker late, a length or a suspect set is
   a timing loss of that set, not a sign of a broken SPI4 or DMA2). */
/* sensorTask's own start. Decision: a start refused because SPI4 or PE4 is
   not in its configured idle (changed since the last release) is repaired
   here, once per refusal, with the flag taken around it, as the old scan
   start did (start_spi, start_repaired): otherwise every start would be
   refused until something else released the flag. controlTask's starts
   never repair (SpiIdle may wait for a suspend). */
static void SetRepair(void) {
  if (acquiring || battery_active || !ready || !StreamsStopped() ||
      (spi_ready && SpiRegsIdle() && NssPin())) {
    return;
  }
  if (!SensorBoardTake()) {
    return;
  }
  ++gSensorBoardFaults.start_spi;
  if (SpiIdle()) {
    ++gSensorBoardFaults.start_repaired;
  }
  __DMB();
  acquiring = 0U;
}
static bool IoStart(void* c, uint32_t permit) {
  (void)c;
  if (SensorBoardStart(permit)) {
    return true;
  }
  SetRepair();
  return false;
}
static bool IoTake(void* c) {
  (void)c;
  return SensorBoardTake();
}
static void IoSetPermit(void* c, uint32_t permit) {
  (void)c;
  SensorBoardSetPermit(permit);
}
static uint32_t IoHeld(void* c) {
  (void)c;
  return SensorBoardHeld();
}
static SensorStatus IoSetPoll(void* c, SensorSet* out) {
  (void)c;
  return SensorBoardSetPoll(out);
}
static SensorStatus IoRelease(void* c, bool failed) {
  (void)c;
  const uint32_t number = acquiring;
  const bool counted = failed && number && number != kSetTaken &&
                       set_state == kSetPolled &&
                       (set.cause & kSensorBoardSetRecoverCauses);
  return SensorBoardRelease(counted);
}
static bool IoBatteryStart(void* c) {
  (void)c;
  return SensorBoardBatteryStart();
}
static SensorStatus IoBatteryPoll(void* c, uint16_t* out) {
  (void)c;
  return SensorBoardBatteryPoll(out);
}
static uint32_t IoNow(void* c) {
  (void)c;
  return SensorBoardNowUs();
}
/* From the DWT read just before TIM17 CEN (set_running: written after it).
   `*cycles` is read after the checks, so never before that start. */
bool SensorBoardHeldAge(uint32_t* cycles, uint32_t* age_us) {
  const uint32_t number = acquiring;
  if (!cycles || !age_us || !number || number == kSetTaken ||
      set_running != number) {
    return false;
  }
  __DMB();
  *cycles = DWT->CYCCNT;
  *age_us = (*cycles - set_start_cycles) / cycles_per_us;
  return true;
}
static bool IoHeldStart(void* c, uint32_t* start_us) {
  (void)c;
  uint32_t cycles, age;
  if (!SensorBoardHeldAge(&cycles, &age)) {
    return false;
  }
  /* the clock and the age each round down, so their
     difference can be 1 us before the set's start; +1 us: never before
     it (at most 2 us after), so the earliest end is never seen early. */
  *start_us = NowUsAt(cycles) - age + 1U;
  return true;
}
SensorIo SensorBoardIo(void) {
  return (SensorIo){.start = IoStart,
                    .take = IoTake,
                    .set_permit = IoSetPermit,
                    .held = IoHeld,
                    .set_poll = IoSetPoll,
                    .release = IoRelease,
                    .battery_start = IoBatteryStart,
                    .battery_poll = IoBatteryPoll,
                    .now = IoNow,
                    .held_start = IoHeldStart};
}
