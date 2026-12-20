#include "optics_probe.h"

#include <stddef.h>

#include "main.h"

// adc_trigger.h uses the ADC types of main.h.
#include "adc_trigger.h"

// Owned during one call: SPI4 with PE4 as its hardware NSS, TIM17 (LED edges),
// TIM5 (progress copies), all of DMA2, DMA1 Stream0/1/7, and the ADC1/2 Regular
// groups. The same peripherals and register values as sensor_board.c, except
// that the transfer is 99 frames long and starts before the LEDs.
//
// DMA2: Stream1 SPI4 TX, Stream3 SPI4 RX, Stream6/7 LED words, and
// Stream0/2/4/5 TIM5 CH1..4 progress copies. The copies read NDTR registers
// through the DMA2 peripheral port: RM0455 Table 2 gives that port access to
// the AHB1 peripherals, and 15.3.5 asks for 32-bit accesses.

#define DMA_BUFFER __attribute__((section(".dma_ram"), aligned(32)))
static uint32_t pulse_a[8] DMA_BUFFER;
static uint32_t pulse_b[8] DMA_BUFFER;
static uint32_t copies[8] DMA_BUFFER;
static uint32_t contention[8] DMA_BUFFER;
static uint16_t spi_tx[112] DMA_BUFFER;
static uint16_t spi_rx[112] DMA_BUFFER;
static uint16_t marker_a[16] DMA_BUFFER;
static uint16_t marker_b[16] DMA_BUFFER;

static const uint32_t kNoCopy = 0xffffffffU;
static const uint32_t kAllDmaFlags =
    0x0f7d0f7dU;  // four streams of LIFCR/HIFCR
static const uint32_t kSpiErrors =
    SPI_SR_MODF | SPI_SR_OVR | SPI_SR_UDR | SPI_SR_TIFRE;
static const uint32_t kAllSpiFlags =
    SPI_IFCR_EOTC | SPI_IFCR_TXTFC | SPI_IFCR_UDRC | SPI_IFCR_OVRC |
    SPI_IFCR_CRCEC | SPI_IFCR_TIFREC | SPI_IFCR_MODFC | SPI_IFCR_TSERFC |
    SPI_IFCR_SUSPC;
// TEIF, DMEIF and FEIF of the streams at bit offsets 0, 6, 16 and 22.
static const uint32_t kStreamErrors = 0x0dU;
static const uint32_t kLedPinsA = L_SEN_LED_Pin | C_SEN_LED_Pin;
static const uint32_t kLedPinsB = G_SEN_LED_Pin;
// Wait limits: 99 frames take 196 us; the markers only have to start. Both
// keep a dead LED stream below 520 us of light.
static const uint32_t kTransferLimitUs = 300;
static const uint32_t kMarkerLimitUs = 10;
static const uint32_t kStopWaitUs = 20;
static const uint32_t kLedSettleUs = 4;  // the last copy and LED-off word
static const uint32_t kLedLimitUs = 20;  // then the CPU forces the LEDs off
// TEIF7, DMEIF7 and FEIF7 of the load stream in DMA1 HISR.
static const uint32_t kLoadErrors = kStreamErrors << 22;
// One word at a time, far longer than any transfer: it never ends by itself.
static const uint32_t kContentionWords = 65535;
static const uint32_t kStopPolls = 2000;  // a stream ends its current word

static DMA_Stream_TypeDef* const kDma2Streams[] = {
    DMA2_Stream0, DMA2_Stream1, DMA2_Stream2, DMA2_Stream3,
    DMA2_Stream4, DMA2_Stream5, DMA2_Stream6, DMA2_Stream7};

typedef struct {
  uint32_t cfg1;
  uint32_t cfg2;
  uint32_t pull;
} BusProfile;

static uint32_t CyclesPerUs(void) {
  const uint32_t cycles = SystemCoreClock / 1000000U;
  return cycles == 0U ? 1U : cycles;
}

// Ends by the cycle counter, or by the poll count if that does not run. One
// poll takes more than four cycles, so the counter always comes first.
typedef struct {
  uint32_t started, cycles, polls;
} Deadline;
static Deadline DeadlineFrom(uint32_t started, uint32_t us) {
  const uint32_t cycles = us * CyclesPerUs();
  return (Deadline){started, cycles, cycles / 4U};
}
static bool Passed(Deadline* deadline) {
  if (deadline->polls == 0U) {
    return true;
  }
  --deadline->polls;
  return DWT->CYCCNT - deadline->started >= deadline->cycles;
}

static bool not_restored;    // latched until reset
static bool leds_held;       // LED streams left running: never touched again
static bool pipeline_known;  // the last two line ADC commands were ours

static void LedsOff(void) {
  LL_GPIO_ResetOutputPin(GPIOA, kLedPinsA);
  LL_GPIO_ResetOutputPin(GPIOB, kLedPinsB);
}

static bool StopStream(DMA_Stream_TypeDef* stream) {
  stream->CR &= ~DMA_SxCR_EN;
  for (uint32_t i = 0; i < kStopPolls; ++i) {
    if ((stream->CR & DMA_SxCR_EN) == 0U) {
      return true;
    }
  }
  return false;
}

static bool LedsDone(void) {
  return DMA2_Stream6->NDTR == 0U && DMA2_Stream7->NDTR == 0U &&
         ((GPIOA->ODR & kLedPinsA) | (GPIOB->ODR & kLedPinsB)) == 0U;
}

// TIM17 stays armed until the LEDs are low and no stream can raise them: if
// the CPU stops on the way, the LED-off words still come. A stream that does
// not stop may hold an LED-on word, which only a DMA2 reset discards.
static bool StopLeds(void) {
  LedsOff();
  __DSB();
  bool stopped = StopStream(DMA2_Stream6);
  stopped = StopStream(DMA2_Stream7) && stopped;
  if (!stopped) {
    LL_AHB1_GRP1_ForceReset(LL_AHB1_GRP1_PERIPH_DMA2);
    (void)RCC->AHB1RSTR;
    __DSB();
  }
  LedsOff();
  __DSB();
  TIM17->DIER = 0;
  TIM17->CR1 = 0;
  TIM5->DIER = 0;
  TIM5->CR1 = 0;
  if (!stopped) {
    // This also resets DMAMUX settings of other tests, so nothing may run on.
    LL_AHB1_GRP1_ReleaseReset(LL_AHB1_GRP1_PERIPH_DMA2);
    __DSB();
    not_restored = true;
  }
  return stopped;
}

void OpticsProbeSafe(void) {
  pipeline_known = false;
  if (leds_held) {
    LedsOff();
    return;
  }
  (void)StopLeds();
}

static bool Inhibited(const TIM_TypeDef* tim) {
  return (tim->BDTR & TIM_BDTR_MOE) == 0U && tim->CCER == 0U &&
         (tim->CR1 & TIM_CR1_CEN) == 0U;
}

static bool Idle(bool load) {
  if ((LL_SPI_ReadReg(SPI4, CR1) & (SPI_CR1_SPE | SPI_CR1_CSTART)) != 0U ||
      LL_SPI_ReadReg(SPI4, IER) != 0U || LL_ADC_IsEnabled(ADC1) == 0U ||
      LL_ADC_IsEnabled(ADC2) == 0U ||
      LL_ADC_REG_IsConversionOngoing(ADC1) != 0U ||
      LL_ADC_REG_IsConversionOngoing(ADC2) != 0U) {
    return false;
  }
  return !load ||
         (Inhibited(TIM1) && Inhibited(TIM8) &&
          LL_GPIO_IsOutputPinSet(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) != 0U &&
          LL_GPIO_IsOutputPinSet(DRV_nSLEEP_GPIO_Port, DRV_nSLEEP_Pin) == 0U &&
          LL_ADC_INJ_IsConversionOngoing(ADC1) == 0U &&
          LL_ADC_INJ_IsConversionOngoing(ADC2) == 0U);
}

static void SetPin(uint32_t mode) {
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  LL_GPIO_SetPinMode(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, mode);
  __set_PRIMASK(mask);
}

// PE4 is high at every step: output high, SPI4 with its NSS output at the
// inactive level, then the alternate function. SSI stays set so the mode
// change can never latch a mode fault.
static BusProfile TakeBus(void) {
  const BusProfile saved = {
      LL_SPI_ReadReg(SPI4, CFG1), LL_SPI_ReadReg(SPI4, CFG2),
      LL_GPIO_GetPinPull(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin)};
  LL_GPIO_SetOutputPin(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin);
  SetPin(LL_GPIO_MODE_OUTPUT);
  LL_SPI_WriteReg(SPI4, CR1, SPI_CR1_SSI);
  LL_SPI_WriteReg(SPI4, IFCR, kAllSpiFlags);
  LL_SPI_WriteReg(SPI4, CFG1,
                  LL_SPI_DATAWIDTH_16BIT | (7U << SPI_CFG1_CRCSIZE_Pos) |
                      LL_SPI_BAUDRATEPRESCALER_DIV2);
  LL_SPI_WriteReg(SPI4, CFG2,
                  SPI_CFG2_MASTER | SPI_CFG2_AFCNTR | SPI_CFG2_SSOE |
                      SPI_CFG2_SSOM | (15U << SPI_CFG2_MIDI_Pos) |
                      (2U << SPI_CFG2_MSSI_Pos));
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  LL_GPIO_SetAFPin_0_7(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, LL_GPIO_AF_5);
  LL_GPIO_SetPinPull(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, LL_GPIO_PULL_UP);
  __set_PRIMASK(mask);
  SetPin(LL_GPIO_MODE_ALTERNATE);
  return saved;
}

static void ReturnBus(const BusProfile* saved) {
  LL_GPIO_SetOutputPin(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin);
  SetPin(LL_GPIO_MODE_OUTPUT);
  LL_SPI_WriteReg(SPI4, CFG1, saved->cfg1);
  LL_SPI_WriteReg(SPI4, CFG2, saved->cfg2);
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  LL_GPIO_SetPinPull(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin, saved->pull);
  __set_PRIMASK(mask);
}

// An aborted transfer is suspended first; SPE then drops between frames.
static bool StopSpi(void) {
  bool stopped = true;
  if ((LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_CSTART) != 0U) {
    LL_SPI_WriteReg(SPI4, CR1, LL_SPI_ReadReg(SPI4, CR1) | SPI_CR1_CSUSP);
    Deadline limit = DeadlineFrom(DWT->CYCCNT, kStopWaitUs);
    while ((LL_SPI_ReadReg(SPI4, CR1) & SPI_CR1_CSTART) != 0U) {
      if (Passed(&limit)) {
        stopped = false;
        break;
      }
    }
  }
  for (uint32_t i = 0; i < 8U && (LL_SPI_ReadReg(SPI4, SR) &
                                  (SPI_SR_RXWNE | SPI_SR_RXPLVL)) != 0U;
       ++i) {
    (void)LL_SPI_ReadReg(SPI4, RXDR);
  }
  LL_SPI_WriteReg(SPI4, IFCR, kAllSpiFlags);
  LL_SPI_WriteReg(SPI4, CR1, SPI_CR1_SSI);
  LL_SPI_WriteReg(SPI4, IER, 0);
  LL_SPI_WriteReg(SPI4, IFCR, kAllSpiFlags);
  LL_SPI_WriteReg(SPI4, CR2, 0);
  LL_SPI_WriteReg(
      SPI4, CFG1,
      LL_SPI_ReadReg(SPI4, CFG1) & ~(SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN));
  __DSB();
  return stopped;
}

static uint32_t Channel(uint32_t frame) {
  return frame < 16U ? frame : (frame - 1U) & 15U;
}

static void SetStream(DMA_Stream_TypeDef* stream, uint32_t mode,
                      volatile void* peripheral, void* memory, uint32_t count) {
  stream->CR = mode;
  stream->FCR = 0;
  stream->PAR = (uint32_t)peripheral;
  stream->M0AR = (uint32_t)memory;
  stream->NDTR = count;
}

static void SetupTimers(const OpticsProbeRequest* request) {
  const uint32_t prescaler = SystemCoreClock / 1000000U - 1U;
  const uint32_t width = (uint32_t)request->off_us - request->on_us;
  TIM17->CR1 = 0;
  TIM17->CR2 = 0;
  TIM17->DIER = 0;
  TIM17->CCER = 0;
  TIM17->CCMR1 = 0;
  TIM17->RCR = 0;
  TIM17->PSC = prescaler;
  TIM17->ARR = width - 1U;
  TIM17->CCR1 = 1;
  TIM17->EGR = TIM_EGR_UG;
  TIM17->SR = 0;
  // The first overflow comes on_us after CEN and the second one width later,
  // so the LEDs go off without the CPU. GPIOA follows GPIOB by one tick.
  TIM17->CNT = width - request->on_us;
  TIM5->CR1 = 0;
  TIM5->CR2 = 0;
  TIM5->SMCR = 0;
  TIM5->DIER = 0;
  TIM5->CCER = 0;
  TIM5->CCMR1 = 0;
  TIM5->CCMR2 = 0;
  TIM5->PSC = prescaler;
  TIM5->ARR = 0xffffffffU;
  TIM5->CCR1 = request->on_us;
  TIM5->CCR2 = request->off_us;
  TIM5->CCR3 = request->edges ? (uint32_t)request->on_us + kOpticsAfterUs
                              : request->off_us;
  TIM5->CCR4 = request->edges ? (uint32_t)request->off_us + kOpticsAfterUs
                              : request->off_us;
  TIM5->EGR = TIM_EGR_UG;
  TIM5->SR = 0;
}

static void SetupDma(const OpticsProbeRequest* request) {
  pulse_a[0] = kLedPinsA;
  pulse_a[1] = kLedPinsA << 16;
  pulse_b[0] = kLedPinsB;
  pulse_b[1] = kLedPinsB << 16;
  for (uint32_t i = 0; i < 4U; ++i) {
    copies[i] = kNoCopy;
  }
  for (uint32_t i = 0; i < kOpticsFrames; ++i) {
    // ADS7953 manual mode, program range/GPIO, Range 2, DI4 = 0.
    spi_tx[i] = (uint16_t)(0x1840U | (Channel(i) << 7));
    spi_rx[i] = 0;
  }
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
    SCB_CleanDCache_by_Addr(pulse_a, sizeof(pulse_a));
    SCB_CleanDCache_by_Addr(pulse_b, sizeof(pulse_b));
    SCB_CleanDCache_by_Addr((uint32_t*)spi_tx, sizeof(spi_tx));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)spi_rx, sizeof(spi_rx));
    SCB_CleanInvalidateDCache_by_Addr(copies, sizeof(copies));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)marker_a, sizeof(marker_a));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)marker_b, sizeof(marker_b));
  }
  DMA2->LIFCR = kAllDmaFlags;
  DMA2->HIFCR = kAllDmaFlags;
  DMA1->LIFCR = 0x00000f7dU;  // streams 0 and 1 only
  DMA1->HIFCR = 0x0f400000U;  // stream 7 only
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_0, LL_DMAMUX1_REQ_TIM5_CH1);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_1, LL_DMAMUX1_REQ_SPI4_TX);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_2, LL_DMAMUX1_REQ_TIM5_CH2);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_3, LL_DMAMUX1_REQ_SPI4_RX);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_4, LL_DMAMUX1_REQ_TIM5_CH3);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_5, LL_DMAMUX1_REQ_TIM5_CH4);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_6, LL_DMAMUX1_REQ_TIM17_CH1);
  LL_DMA_SetPeriphRequest(DMA2, LL_DMA_STREAM_7, LL_DMAMUX1_REQ_TIM17_UP);
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_0, LL_DMAMUX1_REQ_ADC1);
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_1, LL_DMAMUX1_REQ_ADC2);
  const uint32_t words = DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1 | DMA_SxCR_PL_1;
  const uint32_t copy = words | DMA_SxCR_PL_0;
  const uint32_t halves =
      DMA_SxCR_MINC | DMA_SxCR_PSIZE_0 | DMA_SxCR_MSIZE_0 | DMA_SxCR_PL_1;
  SetStream(DMA2_Stream0, copy, &DMA2_Stream3->NDTR, &copies[0], 1);
  SetStream(DMA2_Stream2, copy, &DMA2_Stream3->NDTR, &copies[1], 1);
  SetStream(DMA2_Stream4, copy,
            request->edges ? &DMA2_Stream3->NDTR : &DMA1_Stream0->NDTR,
            &copies[2], 1);
  SetStream(DMA2_Stream5, copy,
            request->edges ? &DMA2_Stream3->NDTR : &DMA1_Stream1->NDTR,
            &copies[3], 1);
  SetStream(DMA2_Stream1, halves | DMA_SxCR_DIR_0, &SPI4->TXDR, spi_tx,
            kOpticsFrames);
  SetStream(DMA2_Stream3, halves, &SPI4->RXDR, spi_rx, kOpticsFrames);
  SetStream(DMA2_Stream6, words | DMA_SxCR_DIR_0 | DMA_SxCR_MINC, &GPIOA->BSRR,
            pulse_a, 2);
  SetStream(DMA2_Stream7, words | DMA_SxCR_DIR_0 | DMA_SxCR_MINC, &GPIOB->BSRR,
            pulse_b, 2);
  SetStream(DMA1_Stream0, halves, &ADC1->DR, marker_a, 2);
  SetStream(DMA1_Stream1, halves, &ADC2->DR, marker_b, 2);
  // Low priority, so the marker streams go first. Memory to memory needs the
  // FIFO (RM0455 15.3).
  SetStream(DMA1_Stream7, DMA_SxCR_DIR_1 | DMA_SxCR_PSIZE_1 | DMA_SxCR_MSIZE_1,
            &contention[0], &contention[1], kContentionWords);
  DMA1_Stream7->FCR = DMA_SxFCR_DMDIS | DMA_SxFCR_FTH;
  __DSB();
}

// CI then CO on ADC1, GI then GO on ADC2, as in sensor_board.c.
static void SetupMarker(ADC_TypeDef* adc, uint32_t first, uint32_t second) {
  LL_ADC_REG_SetSequencerLength(adc, LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS);
  LL_ADC_REG_SetSequencerDiscont(adc, LL_ADC_REG_SEQ_DISCONT_DISABLE);
  LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_1, first);
  LL_ADC_REG_SetSequencerRanks(adc, LL_ADC_REG_RANK_2, second);
  LL_ADC_ClearFlag_EOC(adc);
  LL_ADC_ClearFlag_EOS(adc);
  LL_ADC_ClearFlag_OVR(adc);
  LL_ADC_REG_SetDataTransferMode(adc, LL_ADC_REG_DMA_TRANSFER_LIMITED);
}

// The DMA request is taken back and the flags cleared even when the stop was
// late, so the ADC never keeps asking a stopped stream. OVR is read first.
static bool StopMarker(ADC_TypeDef* adc, bool* overrun) {
  bool stopped = true;
  if (LL_ADC_REG_IsConversionOngoing(adc) != 0U) {
    LL_ADC_REG_StopConversion(adc);
    Deadline limit = DeadlineFrom(DWT->CYCCNT, kStopWaitUs);
    while (LL_ADC_REG_IsConversionOngoing(adc) != 0U) {
      if (Passed(&limit)) {
        stopped = false;
        break;
      }
    }
  }
  if (LL_ADC_IsActiveFlag_OVR(adc) != 0U) {
    *overrun = true;
  }
  LL_ADC_REG_SetDataTransferMode(adc, LL_ADC_REG_DR_TRANSFER);
  LL_ADC_ClearFlag_EOC(adc);
  LL_ADC_ClearFlag_EOS(adc);
  LL_ADC_ClearFlag_OVR(adc);
  return stopped;
}

// The trigger setup of DiagBoardMotorStart, without its channels, main output
// or pins: the timer only times the ADC.
static bool StartLoad(TIM_TypeDef* tim, ADC_TypeDef* adc, uint32_t trigger) {
  LL_ADC_INJ_SetTriggerSource(adc, trigger);
  LL_ADC_INJ_SetTriggerEdge(adc, LL_ADC_INJ_TRIG_EXT_FALLING);
  if (!AdcInjTriggerIs(adc, trigger, LL_ADC_INJ_TRIG_EXT_FALLING)) {
    return false;
  }
  LL_TIM_SetCounter(tim, 0);
  LL_TIM_GenerateEvent_UPDATE(tim);
  LL_ADC_ClearFlag_JEOS(adc);
  LL_ADC_INJ_StartConversion(adc);
  LL_TIM_EnableCounter(tim);
  return true;
}

// False when the injected group did not stop.
static bool StopLoad(TIM_TypeDef* tim, ADC_TypeDef* adc) {
  bool stopped = true;
  LL_TIM_DisableCounter(tim);
  if (LL_ADC_INJ_IsConversionOngoing(adc) != 0U) {
    LL_ADC_INJ_StopConversion(adc);
    Deadline limit = DeadlineFrom(DWT->CYCCNT, kStopWaitUs);
    while (LL_ADC_INJ_IsConversionOngoing(adc) != 0U) {
      if (Passed(&limit)) {
        stopped = false;
        break;
      }
    }
  }
  LL_ADC_ClearFlag_JEOS(adc);
  tim->SR &= ~TIM_SR_UIF;
  return stopped;
}

// Position in the center-aligned period: up from 0, then down again.
static uint16_t LoadPosition(const TIM_TypeDef* tim) {
  const uint32_t count = tim->CNT;
  const uint32_t position =
      (tim->CR1 & TIM_CR1_DIR) != 0U ? kOpticsLoadPeriod - count : count;
  return (uint16_t)(position % kOpticsLoadPeriod);
}
static void CountInjected(ADC_TypeDef* adc, uint16_t* count) {
  if (LL_ADC_IsActiveFlag_JEOS(adc) != 0U) {
    LL_ADC_ClearFlag_JEOS(adc);
    ++*count;
  }
}

static uint32_t Transfer(const OpticsProbeRequest* request,
                         OpticsProbeResult* result, Deadline* pulse) {
  const uint32_t per_us = CyclesPerUs();
  uint32_t flags = 0;
  // RM0455 55.4.14: RXDMAEN, the streams, TXDMAEN, then SPE.
  LL_SPI_WriteReg(SPI4, CR2, kOpticsFrames);
  LL_SPI_WriteReg(SPI4, CFG1, LL_SPI_ReadReg(SPI4, CFG1) | SPI_CFG1_RXDMAEN);
  for (uint32_t i = 0; i < 8U; ++i) {
    if (i != 1U) {
      kDma2Streams[i]->CR |= DMA_SxCR_EN;
    }
  }
  DMA1_Stream0->CR |= DMA_SxCR_EN;
  DMA1_Stream1->CR |= DMA_SxCR_EN;
  DMA2_Stream1->CR |= DMA_SxCR_EN;
  LL_SPI_WriteReg(SPI4, CFG1, LL_SPI_ReadReg(SPI4, CFG1) | SPI_CFG1_TXDMAEN);
  LL_SPI_WriteReg(SPI4, CR1, SPI_CR1_SSI | SPI_CR1_SPE);
  TIM5->DIER =
      TIM_DIER_CC1DE | TIM_DIER_CC2DE | TIM_DIER_CC3DE | TIM_DIER_CC4DE;
  TIM17->DIER = TIM_DIER_CC1DE | TIM_DIER_UDE;
  if (request->load) {
    DMA1_Stream7->CR |= DMA_SxCR_EN;
  }
  __DSB();
  uint32_t load_left = 0;
  if (request->load) {
    result->load_position[0] = LoadPosition(TIM1);
    result->load_position[1] = LoadPosition(TIM8);
    LL_ADC_ClearFlag_JEOS(ADC1);
    LL_ADC_ClearFlag_JEOS(ADC2);
    load_left = DMA1_Stream7->NDTR;
  }
  const uint32_t started = DWT->CYCCNT;
  *pulse = DeadlineFrom(started, request->off_us + kLedLimitUs);
  TIM5->CR1 = TIM_CR1_CEN;
  TIM17->CR1 = TIM_CR1_CEN;
  const uint32_t transfer = DWT->CYCCNT;
  LL_SPI_WriteReg(SPI4, CR1, SPI_CR1_SSI | SPI_CR1_SPE | SPI_CR1_CSTART);
  result->start_cycles = DWT->CYCCNT - started;
  const uint32_t marker = request->marker_us * per_us;
  const uint32_t marker_limit = request->marker_us + kMarkerLimitUs;
  Deadline limit =
      DeadlineFrom(started, marker_limit > kTransferLimitUs ? marker_limit
                                                            : kTransferLimitUs);
  bool marker_started = false;
  bool done = false;
  do {
    const uint32_t status = LL_SPI_ReadReg(SPI4, SR);
    const uint32_t now = DWT->CYCCNT;
    if (!done && (status & SPI_SR_EOT) != 0U) {
      done = true;
      result->cycles = now - transfer;
      result->marker_eot[0] = (uint16_t)DMA1_Stream0->NDTR;
      result->marker_eot[1] = (uint16_t)DMA1_Stream1->NDTR;
      if (request->load) {
        // Still enabled at EOT: it ran all the way, without a DMA error.
        const uint32_t left = DMA1_Stream7->NDTR;
        result->load_words = load_left - left;
        if ((DMA1_Stream7->CR & DMA_SxCR_EN) == 0U || left >= load_left ||
            (DMA1->HISR & kLoadErrors) != 0U ||
            result->injected[0] < kOpticsMinInjected ||
            result->injected[1] < kOpticsMinInjected) {
          flags |= kOpticsLoadMissing;
        }
      }
    }
    if ((status & kSpiErrors) != 0U) {
      flags |= kOpticsSpiError;
      break;
    }
    if (!marker_started && now - started >= marker) {
      LL_ADC_REG_StartConversion(ADC1);
      LL_ADC_REG_StartConversion(ADC2);
      result->marker_cycles = DWT->CYCCNT - started;
      marker_started = true;
    }
    if (request->load && !done) {
      CountInjected(ADC1, &result->injected[0]);
      CountInjected(ADC2, &result->injected[1]);
    }
    if (done && marker_started && DMA2_Stream3->NDTR == 0U) {
      break;
    }
  } while (!Passed(&limit));
  if (!done || !marker_started || DMA2_Stream3->NDTR != 0U) {
    flags |= kOpticsTimeout;
  }
  return flags;
}

// Whatever the transfer did, TIM17 and its DMA switch the LEDs off. Their
// streams are not stopped here: one may still hold an LED-on word, and only
// its LED-off word, one TIM17 period later at most, ends it. The CPU drives
// the pins low once the pulse deadline is past. True when both LED-off words
// are out and the pins are low; *late when that took the CPU.
static bool WaitLeds(const OpticsProbeRequest* request, Deadline* pulse,
                     bool* late) {
  const uint32_t width = (uint32_t)request->off_us - request->on_us;
  // The same polls count down all three: they end in this order even when
  // the cycle counter does not run.
  Deadline settle =
      DeadlineFrom(pulse->started, request->off_us + kLedSettleUs);
  Deadline last =
      DeadlineFrom(pulse->started, request->off_us + width + kLedLimitUs);
  for (;;) {
    if (Passed(&settle) && LedsDone()) {
      return true;
    }
    // The CPU may stop between two reads: the LEDs may be off by now.
    if (!*late && Passed(pulse)) {
      if (LedsDone()) {
        return true;
      }
      LedsOff();
      *late = true;
    }
    if (Passed(&last)) {
      LedsOff();
      *late = true;
      return LedsDone();
    }
  }
}

static bool Restored(const BusProfile* saved, bool load) {
  for (uint32_t i = 0; i < 8U; ++i) {
    if ((kDma2Streams[i]->CR & DMA_SxCR_EN) != 0U) {
      return false;
    }
  }
  return ((DMA1_Stream0->CR | DMA1_Stream1->CR | DMA1_Stream7->CR) &
          DMA_SxCR_EN) == 0U &&
         ((GPIOA->ODR & kLedPinsA) | (GPIOB->ODR & kLedPinsB)) == 0U &&
         LL_SPI_ReadReg(SPI4, CFG1) == saved->cfg1 &&
         LL_SPI_ReadReg(SPI4, CFG2) == saved->cfg2 &&
         LL_GPIO_GetPinMode(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin) ==
             LL_GPIO_MODE_OUTPUT &&
         LL_GPIO_IsOutputPinSet(LINE_ADC_nCS_GPIO_Port, LINE_ADC_nCS_Pin) !=
             0U &&
         LL_ADC_REG_GetDataTransferMode(ADC1) == LL_ADC_REG_DR_TRANSFER &&
         LL_ADC_REG_GetDataTransferMode(ADC2) == LL_ADC_REG_DR_TRANSFER &&
         Idle(load);
}

static uint32_t Collect(bool edges, OpticsProbeResult* result) {
  uint32_t flags = 0;
  const uint32_t low = DMA2->LISR;
  const uint32_t high = DMA2->HISR;
  // Streams 1, 3, 6, 7 and the two marker streams; then the four copies.
  if ((low & ((kStreamErrors << 6) | (kStreamErrors << 22))) != 0U ||
      (high & ((kStreamErrors << 16) | (kStreamErrors << 22))) != 0U ||
      (DMA1->LISR & (kStreamErrors | (kStreamErrors << 6))) != 0U) {
    flags |= kOpticsDmaError;
  }
  if ((low & (kStreamErrors | (kStreamErrors << 16))) != 0U ||
      (high & (kStreamErrors | (kStreamErrors << 6))) != 0U) {
    flags |= kOpticsCopyDmaError;
  }
  if ((SCB->CCR & SCB_CCR_DC_Msk) != 0U) {
    SCB_InvalidateDCache_by_Addr((uint32_t*)spi_rx, sizeof(spi_rx));
    SCB_InvalidateDCache_by_Addr(copies, sizeof(copies));
  }
  uint16_t values[4];
  for (uint32_t i = 0; i < 4U; ++i) {
    values[i] = copies[i] == kNoCopy ? kOpticsMissing : (uint16_t)copies[i];
    if (copies[i] == kNoCopy) {
      flags |= kOpticsCopyMissing;
    }
  }
  result->line_on = values[0];
  result->line_off = values[1];
  for (uint32_t i = 0; i < 2U; ++i) {
    result->marker_off[i] = edges ? kOpticsMissing : values[2U + i];
    result->line_after[i] = edges ? values[2U + i] : kOpticsMissing;
  }
  // A missing copy is counted above, not here.
  if (!edges && ((values[2] != 0U && values[2] != kOpticsMissing) ||
                 (values[3] != 0U && values[3] != kOpticsMissing))) {
    flags |= kOpticsMarkerLate;
  }
  for (uint32_t i = 0; i < kOpticsFrames; ++i) {
    result->words[i] = spi_rx[i];
    // Response i answers command i - 2; 0 and 1 answer the last two commands
    // of the previous transfer.
    const uint32_t command = i >= 2U ? i - 2U : kOpticsFrames - 2U + i;
    if ((i >= 2U || pipeline_known) &&
        (uint32_t)(spi_rx[i] >> 12) != Channel(command)) {
      flags |= kOpticsTagError;
    }
  }
  return flags;
}

bool OpticsProbeRun(const OpticsProbeRequest* request,
                    OpticsProbeResult* result) {
  if (request == NULL || result == NULL || not_restored ||
      !OpticsProbeValid(request) || !Idle(request->load)) {
    return false;
  }
  *result = (OpticsProbeResult){0};
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1 | LL_AHB1_GRP1_PERIPH_DMA2);
  LL_AHB2_GRP1_EnableClock(LL_AHB2_GRP1_PERIPH_AHBSRAM1);
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM5);
  LL_APB2_GRP1_EnableClock(LL_APB2_GRP1_PERIPH_TIM17);
  // A halt by the debugger must not leave the LEDs on.
  LL_DBGMCU_APB1_GRP1_UnFreezePeriph(LL_DBGMCU_APB1_GRP1_TIM5_STOP);
  LL_DBGMCU_APB2_GRP1_UnFreezePeriph(LL_DBGMCU_APB2_GRP1_TIM17_STOP);
  bool stopped = StopLeds();
  stopped = StopStream(DMA1_Stream0) && stopped;
  stopped = StopStream(DMA1_Stream1) && stopped;
  stopped = StopStream(DMA1_Stream7) && stopped;
  for (uint32_t i = 0; i < 8U; ++i) {
    stopped = StopStream(kDma2Streams[i]) && stopped;
  }
  if (!stopped) {
    not_restored = true;
    result->flags = kOpticsNotRestored;
    return true;
  }
  SetupTimers(request);
  SetupDma(request);
  SetupMarker(ADC1, LL_ADC_CHANNEL_7, LL_ADC_CHANNEL_4);
  SetupMarker(ADC2, LL_ADC_CHANNEL_0, LL_ADC_CHANNEL_1);
  const BusProfile saved = TakeBus();
  uint32_t flags = 0;
  Deadline pulse = {0};
  // Nothing may stretch the measured times. Only the load phase and the
  // transfer are masked, and every wait in them is bounded.
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  bool loaded = true;
  if (request->load) {
    loaded = StartLoad(TIM1, ADC1, LL_ADC_INJ_TRIG_EXT_TIM1_TRGO2) &&
             StartLoad(TIM8, ADC2, LL_ADC_INJ_TRIG_EXT_TIM8_TRGO2);
    Deadline phase = DeadlineFrom(DWT->CYCCNT, request->load_delay_us);
    while (!Passed(&phase)) {
    }
  }
  if (loaded) {
    flags = Transfer(request, result, &pulse);
  }
  __set_PRIMASK(mask);
  bool late = false;
  const bool leds_done = !loaded || WaitLeds(request, &pulse, &late);
  if (late || !leds_done) {
    flags |= kOpticsLedStuck;
  }
  // Every part is stopped, whatever the others did; the LED streams and TIM17
  // only once both LED-off words are out.
  leds_held = !leds_done;
  if (leds_done) {
    stopped = StopLeds();
  } else {
    LedsOff();
    TIM5->DIER = 0;
    TIM5->CR1 = 0;
  }
  stopped = StopSpi() && stopped;
  ReturnBus(&saved);
  if (request->load) {
    stopped = StopLoad(TIM1, ADC1) && stopped;
    stopped = StopLoad(TIM8, ADC2) && stopped;
  }
  bool overrun = false;
  stopped = StopMarker(ADC1, &overrun) && stopped;
  stopped = StopMarker(ADC2, &overrun) && stopped;
  if (overrun) {
    flags |= kOpticsMarkerAdcError;
  }
  for (uint32_t i = 0; i < 8U; ++i) {
    if (leds_done || (i != 6U && i != 7U)) {
      stopped = StopStream(kDma2Streams[i]) && stopped;
    }
  }
  stopped = StopStream(DMA1_Stream0) && stopped;
  stopped = StopStream(DMA1_Stream1) && stopped;
  stopped = StopStream(DMA1_Stream7) && stopped;
  if (!stopped) {
    flags |= kOpticsTimeout;
  }
  // A late LED-off word ends this test for the power cycle, like a part that
  // is not free.
  if (!stopped || (flags & kOpticsLedStuck) != 0U ||
      !Restored(&saved, request->load)) {
    flags |= kOpticsNotRestored;
    not_restored = true;
  }
  if (loaded) {
    result->unchecked = !pipeline_known;
    flags |= Collect(request->edges, result);
  }
  pipeline_known = loaded && (flags & kOpticsFailed) == 0U;
  result->flags = flags;
  return loaded || (flags & kOpticsNotRestored) != 0U;
}
