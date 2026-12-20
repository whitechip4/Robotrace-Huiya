#include "device_board.h"

#include <string.h>

#include "main.h"
#include "timing_probe.h"

enum { kImuMaxBytes = 17, kI2cMaxBytes = 32 };
static const uint32_t kSpiErrors =
    SPI_SR_MODF | SPI_SR_OVR | SPI_SR_UDR | SPI_SR_TIFRE;
typedef enum { kImuIdle, kImuSetup, kImuTransfer, kImuHold } ImuPhase;
typedef struct {
  uint32_t cr1, cr2, cfg1, cfg2, crc_poly, i2s_cfg;
} SpiProfile;
static ImuPhase imu_phase;
static ImuPhase driver_phase;
static uint16_t driver_command, driver_response;
static uint64_t driver_started_us, driver_last_us;
static uint32_t driver_edge_cycles;
static SpiProfile spi_profile;
static uint64_t imu_started_us, imu_last_us, imu_timeout_us;
static uint32_t imu_edge_cycles, imu_guard_cycles;
static size_t imu_size;
// DMA1 Stream4/5 own SPI3 RX/TX. Dedicated cache lines in DMA-accessible SRAM.
static uint8_t imu_tx[32] __attribute__((section(".dma_ram"), aligned(32)));
static uint8_t imu_rx[32] __attribute__((section(".dma_ram"), aligned(32)));
// Longest completed IMU transfer since power-on, start to data copied (us).
// Every image, read over SWD; failed transfers are not counted.
volatile uint32_t gDeviceBoardImuMaxUs;
#ifdef HUIYA_TIMING_PROFILE
// First active failure only: 0 reason<<16|phase (reason1 IO,2 timeout,3
// cancel,4 configuration readback), 1 SPI SR,2 CR1,3 CFG1,4 DMA4 CR,5 NDTR,6
// DMA5 CR,7 NDTR,8 DMA HISR, 9 elapsed us,10 started_us low,11 last_us low,12
// observed now_us low, 13 size<<8|command_tx0,14 timeout us,15 cycles since
// last CS/hold edge.
volatile uint32_t gTimingImuMetrics[16];
static void RecordImuFailure(uint32_t reason, uint64_t observed_us) {
  if (imu_phase == kImuIdle || gTimingImuMetrics[0] != 0U) {
    return;
  }
  gTimingImuMetrics[1] = SPI3->SR;
  gTimingImuMetrics[2] = SPI3->CR1;
  gTimingImuMetrics[3] = SPI3->CFG1;
  gTimingImuMetrics[4] = DMA1_Stream4->CR;
  gTimingImuMetrics[5] = DMA1_Stream4->NDTR;
  gTimingImuMetrics[6] = DMA1_Stream5->CR;
  gTimingImuMetrics[7] = DMA1_Stream5->NDTR;
  gTimingImuMetrics[8] = DMA1->HISR;
  gTimingImuMetrics[9] = (uint32_t)(observed_us - imu_started_us);
  gTimingImuMetrics[10] = (uint32_t)imu_started_us;
  gTimingImuMetrics[11] = (uint32_t)imu_last_us;
  gTimingImuMetrics[12] = (uint32_t)observed_us;
  gTimingImuMetrics[13] = ((uint32_t)imu_size << 8) | imu_tx[0];
  gTimingImuMetrics[14] = (uint32_t)imu_timeout_us;
  gTimingImuMetrics[15] = DWT->CYCCNT - imu_edge_cycles;
  __DMB();
  gTimingImuMetrics[0] = (reason << 16) | (uint32_t)imu_phase;
}
#else
#define RecordImuFailure(reason, observed_us) ((void)0)
#endif
static bool ImuDmaStopped(void) {
  return !(DMA1_Stream4->CR & DMA_SxCR_EN) && !(DMA1_Stream5->CR & DMA_SxCR_EN);
}
static void StopImuDma(void) {
  SPI3->CFG1 &= ~(SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN);
  DMA1_Stream4->CR &= ~DMA_SxCR_EN;
  DMA1_Stream5->CR &= ~DMA_SxCR_EN;
  __DSB();
}
static void StartImuDma(void) {
  DMA1->HIFCR = 0x00000f7dU;  // Stream4/5 FE/DME/TE/HT/TC flags only.
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_4, LL_DMAMUX1_REQ_SPI3_RX);
  LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_5, LL_DMAMUX1_REQ_SPI3_TX);
  DMA1_Stream4->CR = DMA_SxCR_MINC | DMA_SxCR_PL_1;
  DMA1_Stream5->CR = DMA_SxCR_MINC | DMA_SxCR_PL_1 | DMA_SxCR_DIR_0;
  DMA1_Stream4->FCR = 0;
  DMA1_Stream5->FCR = 0;
  DMA1_Stream4->PAR = (uintptr_t)&SPI3->RXDR;
  DMA1_Stream5->PAR = (uintptr_t)&SPI3->TXDR;
  DMA1_Stream4->M0AR = (uintptr_t)imu_rx;
  DMA1_Stream5->M0AR = (uintptr_t)imu_tx;
  DMA1_Stream4->NDTR = (uint32_t)imu_size;
  DMA1_Stream5->NDTR = (uint32_t)imu_size;
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_CleanDCache_by_Addr((uint32_t*)imu_tx, sizeof(imu_tx));
    SCB_CleanInvalidateDCache_by_Addr((uint32_t*)imu_rx, sizeof(imu_rx));
  }
  __DSB();
  DMA1_Stream4->CR |= DMA_SxCR_EN;
  DMA1_Stream5->CR |= DMA_SxCR_EN;
  SPI3->CFG1 |= SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN;
}
// DMA1 Stream6 owns I2C1 TX; this buffer has exclusive cache-line ownership.
static uint8_t i2c_data[kI2cMaxBytes]
    __attribute__((section(".dma_ram"), aligned(32)));
static size_t i2c_size;
static void StopI2cDma(void) {
  I2C1->CR1 &= ~I2C_CR1_TXDMAEN;
  DMA1_Stream6->CR &= ~DMA_SxCR_EN;
  __DSB();
}
static uint64_t i2c_started_us, i2c_last_us;
static bool i2c_active;
static void DeselectAll(void) {
  LL_GPIO_SetOutputPin(DRV_L_nCS_GPIO_Port, DRV_L_nCS_Pin);
  LL_GPIO_SetOutputPin(DRV_R_nCS_GPIO_Port, DRV_R_nCS_Pin);
  LL_GPIO_SetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
}
static void ResetSpi(void) {
  LL_APB1_GRP1_ForceReset(LL_APB1_GRP1_PERIPH_SPI3);
  (void)RCC->APB1LRSTR;
  __DSB();
  LL_APB1_GRP1_ReleaseReset(LL_APB1_GRP1_PERIPH_SPI3);
  (void)RCC->APB1LRSTR;
  __DSB();
  // Bridge reset deassertion into the peripheral APB clock domain before its
  // first configuration write. Hot instruction/data caches remove the old
  // accidental delay; without synchronization CFG1 can retain reset values.
  for (unsigned read = 0; read < 3U; ++read) {
    (void)SPI3->CR1;
  }
  __DSB();
}

static void RestoreSpi(void) {
  // CS rises before reset, so a timed-out or aborted frame cannot be accepted
  // as another command. Reset drains hardware state without waiting for EOT.
  LL_GPIO_SetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
  StopImuDma();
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
  StopI2cDma();
  // Software reset: PE stays low for at least three APB cycles (RM0455).
  LL_I2C_Disable(I2C1);
  for (int i = 0; i < 3; ++i) {
    (void)LL_I2C_IsEnabled(I2C1);
  }
  LL_I2C_Enable(I2C1);
  i2c_active = false;
}

static bool SpiIdle(SPI_TypeDef* spi) {
  return LL_SPI_IsEnabled(spi) == 0U && (spi->CR1 & SPI_CR1_CSTART) == 0U &&
         spi->IER == 0U &&
         (spi->CFG1 & (SPI_CFG1_RXDMAEN | SPI_CFG1_TXDMAEN)) == 0U;
}

static bool stream_on;
// SPI3 lock (DeviceBoardDriverLock): the driver IC owns SPI3. A take that
// stopped the stream owes a restart on return (retried every return until
// the start succeeds), then one new sample.
static bool driver_lock, driver_resume, driver_wait_sample;
static uint32_t driver_resume_samples;
static bool driver_lock_timed;
static uint32_t driver_lock_cycles;
static bool ImuStartBytes(uint64_t now_us, const uint8_t* tx, size_t size,
                          uint64_t timeout_us);
bool DeviceBoardImuStart(uint64_t now_us, const Lsm6dsv16xRequest* request,
                         uint64_t timeout_us) {
  if (request == NULL || stream_on || driver_lock ||
      request->size > sizeof(request->tx)) {
    return false;
  }
  return ImuStartBytes(now_us, request->tx, request->size, timeout_us);
}
static bool ImuStartBytes(uint64_t now_us, const uint8_t* tx, size_t size,
                          uint64_t timeout_us) {
  if (timeout_us < 3U || timeout_us > 3000U || SystemCoreClock < 1000000U) {
    return false;
  }
  if (driver_phase != kImuIdle || imu_phase != kImuIdle || tx == NULL ||
      size < 2U || size > kImuMaxBytes || !SpiIdle(SPI3) || !ImuDmaStopped()) {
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
  DMA1->HIFCR = 0x00000f7dU;
  ResetSpi();
  SPI3->CFG1 = LL_SPI_BAUDRATEPRESCALER_DIV16 | LL_SPI_DATAWIDTH_8BIT;
  // Match LL_SPI_Init: inactive software NSS must precede selecting master.
  LL_SPI_SetInternalSSLevel(SPI3, LL_SPI_SS_LEVEL_HIGH);
  LL_SPI_WriteReg(SPI3, CFG2, SPI_CFG2_MASTER | SPI_CFG2_SSM);
  LL_SPI_EnableGPIOControl(SPI3);
  LL_SPI_SetTransferSize(SPI3, (uint32_t)size);
  __DSB();
  const uint32_t cfg1_mask = SPI_CFG1_MBR | SPI_CFG1_DSIZE | SPI_CFG1_RXDMAEN |
                             SPI_CFG1_TXDMAEN | SPI_CFG1_FTHLV | SPI_CFG1_CRCEN;
  if ((SPI3->CFG1 & cfg1_mask) !=
          (LL_SPI_BAUDRATEPRESCALER_DIV16 | LL_SPI_DATAWIDTH_8BIT) ||
      SPI3->CFG2 != (SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_AFCNTR) ||
      (SPI3->CR1 & SPI_CR1_SSI) == 0U || SPI3->CR2 != (uint32_t)size) {
    imu_phase = kImuSetup;
    imu_started_us = now_us;
    imu_last_us = now_us;
    imu_timeout_us = timeout_us;
    RecordImuFailure(4U, now_us);
    RestoreSpi();
    return false;
  }
  LL_SPI_Enable(SPI3);
  LL_GPIO_ResetOutputPin(IMU_nCS_GPIO_Port, IMU_nCS_Pin);
  __DSB();
  // Sample the physical edge, not the caller's earlier service timestamp.
  imu_edge_cycles = DWT->CYCCNT;
  imu_guard_cycles = (SystemCoreClock + 999999U) / 1000000U;
  imu_phase = kImuSetup;
  imu_started_us = now_us;
  imu_last_us = now_us;
  imu_timeout_us = timeout_us;

  return true;
}

bool DeviceBoardImuWaitGuard(void) {
  if (imu_phase != kImuSetup && imu_phase != kImuHold) {
    return false;
  }
  // Bounded even if the counter does not move.
  for (uint32_t i = 0; i < imu_guard_cycles; ++i) {
    if ((uint32_t)(DWT->CYCCNT - imu_edge_cycles) >= imu_guard_cycles) {
      break;
    }
  }
  return true;
}

DeviceBoardStatus DeviceBoardImuPoll(uint64_t now_us, uint8_t* rx,
                                     size_t size) {
  if (imu_phase == kImuIdle) {
    return kDeviceBoardIdle;
  }
  if (now_us < imu_last_us || rx == NULL || size != imu_size ||
      (SPI3->SR & kSpiErrors) != 0 || (DMA1->HISR & 0x0000034dU) != 0) {
    RecordImuFailure(1U, now_us);
    RestoreSpi();
    return kDeviceBoardIoError;
  }
  imu_last_us = now_us;
  // A transfer that has ended is taken even if seen after its deadline (a
  // lost end interrupt, seen by the next 500 us period); the deadline only
  // abandons a transfer still running. The hold is the 1 us CS guard.
  if (imu_phase == kImuTransfer && ImuDmaStopped() && DMA1_Stream4->NDTR == 0 &&
      DMA1_Stream5->NDTR == 0 && LL_SPI_IsActiveFlag_EOT(SPI3) != 0) {
    imu_phase = kImuHold;
    imu_edge_cycles = DWT->CYCCNT;
  }
  if (imu_phase != kImuHold &&
      (uint64_t)(now_us - imu_started_us) >= imu_timeout_us) {
    RecordImuFailure(2U, now_us);
    RestoreSpi();
    return kDeviceBoardTimeout;
  }
  if (imu_phase == kImuSetup) {
    if ((uint32_t)(DWT->CYCCNT - imu_edge_cycles) < imu_guard_cycles) {
      return kDeviceBoardBusy;
    }
    // Arm both streams before clocks start; the CPU never feeds SPI bytes.
    StartImuDma();
    // The interrupt wakes the service at the end; a lost one costs a timer
    // wake.
    SPI3->IER = SPI_IER_EOTIE;
    LL_SPI_StartMasterTransfer(SPI3);
    imu_phase = kImuTransfer;
    return kDeviceBoardBusy;
  }
  if (imu_phase == kImuTransfer) {
    return kDeviceBoardBusy;
  }
  if ((uint32_t)(DWT->CYCCNT - imu_edge_cycles) < imu_guard_cycles) {
    return kDeviceBoardBusy;
  }
  RestoreSpi();
  if (SCB->CCR & SCB_CCR_DC_Msk) {
    SCB_InvalidateDCache_by_Addr((uint32_t*)imu_rx, sizeof(imu_rx));
  }
  memcpy(rx, imu_rx, size);
  const uint64_t elapsed_us = now_us - imu_started_us;
  if (elapsed_us > gDeviceBoardImuMaxUs) {
    gDeviceBoardImuMaxUs =
        elapsed_us > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed_us;
  }
  return kDeviceBoardDone;
}

bool DeviceBoardI2cStart(uint64_t now_us, uint8_t address, const uint8_t* data,
                         size_t size) {
  if (i2c_active || (DMA1_Stream6->CR & DMA_SxCR_EN) ||
      (I2C1->CR1 & I2C_CR1_TXDMAEN) || address > 0x7fU || size > kI2cMaxBytes ||
      (size > 0U && data == NULL) || LL_I2C_IsEnabled(I2C1) == 0U ||
      LL_I2C_IsActiveFlag_BUSY(I2C1) != 0U) {
    return false;
  }
  if (size > 0U) {
    memcpy(i2c_data, data, size);
  }
  i2c_size = size;

  i2c_started_us = now_us;
  i2c_last_us = now_us;
  i2c_active = true;
  LL_I2C_ClearFlag_NACK(I2C1);
  LL_I2C_ClearFlag_STOP(I2C1);
  LL_I2C_ClearFlag_BERR(I2C1);
  LL_I2C_ClearFlag_ARLO(I2C1);
  LL_I2C_ClearFlag_TXE(I2C1);
  DMA1->HIFCR = 0x003d0000U;  // Stream6 FE/DME/TE/HT/TC only.
  if (size > 0U) {
    LL_DMA_SetPeriphRequest(DMA1, LL_DMA_STREAM_6, LL_DMAMUX1_REQ_I2C1_TX);
    DMA1_Stream6->CR = DMA_SxCR_MINC | DMA_SxCR_DIR_0;
    DMA1_Stream6->FCR = 0;
    DMA1_Stream6->PAR = (uintptr_t)&I2C1->TXDR;
    DMA1_Stream6->M0AR = (uintptr_t)i2c_data;
    DMA1_Stream6->NDTR = (uint32_t)size;
    if (SCB->CCR & SCB_CCR_DC_Msk) {
      SCB_CleanDCache_by_Addr((uint32_t*)i2c_data, sizeof(i2c_data));
    }
    __DSB();
    DMA1_Stream6->CR |= DMA_SxCR_EN;
    I2C1->CR1 |= I2C_CR1_TXDMAEN;
  }
  LL_I2C_HandleTransfer(I2C1, (uint32_t)address << 1, LL_I2C_ADDRSLAVE_7BIT,
                        (uint32_t)size, LL_I2C_MODE_AUTOEND,
                        LL_I2C_GENERATE_START_WRITE);
  return true;
}

DeviceBoardStatus DeviceBoardI2cPoll(uint64_t now_us) {
  if (!i2c_active) {
    return kDeviceBoardIdle;
  }
  if (now_us < i2c_last_us || now_us - i2c_started_us >= 20000U) {
    ResetI2c();
    return kDeviceBoardTimeout;
  }
  i2c_last_us = now_us;
  if (LL_I2C_IsActiveFlag_BERR(I2C1) != 0U ||
      LL_I2C_IsActiveFlag_ARLO(I2C1) != 0U ||
      (DMA1->HISR & 0x000d0000U) != 0U) {
    ResetI2c();
    return kDeviceBoardIoError;
  }
  if (LL_I2C_IsActiveFlag_NACK(I2C1) != 0U) {
    ResetI2c();
    return kDeviceBoardNack;
  }
  if (LL_I2C_IsActiveFlag_STOP(I2C1) != 0U) {
    LL_I2C_ClearFlag_STOP(I2C1);
    const bool complete = i2c_size == 0U || (DMA1_Stream6->NDTR == 0U &&
                                             !(DMA1_Stream6->CR & DMA_SxCR_EN));
    StopI2cDma();
    i2c_active = false;
    return complete ? kDeviceBoardDone : kDeviceBoardIoError;
  }
  return kDeviceBoardBusy;
}

bool DeviceBoardImuAvailable(void) {
  return !stream_on && !driver_lock && driver_phase == kImuIdle &&
         imu_phase == kImuIdle && SpiIdle(SPI3) && ImuDmaStopped();
}
void DeviceBoardImuCancel(void) {
  if (stream_on) {
    DeviceBoardImuStreamStop();  // Also aborts the read in flight.
  }
  driver_resume = driver_wait_sample = false;  // Restart nothing on return.
  if (imu_phase != kImuIdle) {
    RecordImuFailure(3U, imu_last_us);
    RestoreSpi();
  }
}
void DeviceBoardI2cCancel(void) {
  if (i2c_active) {
    ResetI2c();
  }
}
void DeviceBoardDisplayReset(bool released) {
  if (released) {
    LL_GPIO_SetOutputPin(DISP_RESH_GPIO_Port, DISP_RESH_Pin);
  } else {
    LL_GPIO_ResetOutputPin(DISP_RESH_GPIO_Port, DISP_RESH_Pin);
  }
}
void DeviceBoardInit(void) {
  LL_AHB1_GRP1_EnableClock(LL_AHB1_GRP1_PERIPH_DMA1);
  LL_TIM_CC_EnableChannel(TIM3, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_CC_EnableChannel(TIM4, LL_TIM_CHANNEL_CH1 | LL_TIM_CHANNEL_CH2);
  LL_TIM_EnableCounter(TIM3);
  LL_TIM_EnableCounter(TIM4);
}
void DeviceBoardReadInputs(DeviceBoardInputs* output) {
  if (output == NULL) {
    return;
  }
  *output = (DeviceBoardInputs){
      .button_high =
          LL_GPIO_IsInputPinSet(USER_BUTTON_GPIO_Port, USER_BUTTON_Pin) != 0U,
      .fault_left_high =
          LL_GPIO_IsInputPinSet(DRV_L_nFAULT_GPIO_Port, DRV_L_nFAULT_Pin) != 0U,
      .fault_right_high =
          LL_GPIO_IsInputPinSet(DRV_R_nFAULT_GPIO_Port, DRV_R_nFAULT_Pin) != 0U,
      .encoder_left = (uint16_t)LL_TIM_GetCounter(TIM3),
      .encoder_right = (uint16_t)LL_TIM_GetCounter(TIM4)};
}

static void DriverRestore(void) {
  DeselectAll();
  RestoreSpi();
  driver_phase = kImuIdle;
}

// ---- SPI3 lock
// One try-lock, owned by the IMU (background reads or a task transfer) or by
// the driver IC. Only the sensor task takes and returns it; the interrupts
// neither take nor wait for it. A failed take returns at once.
static void StreamHalt(void);
bool DeviceBoardDriverLock(void) {
  if (driver_lock) {
    return false;  // Never nested.
  }
  if (stream_on) {
    StreamHalt();  // Masks both interrupts, then aborts the read in flight.
    driver_resume = true;
  } else if (driver_phase != kImuIdle || imu_phase != kImuIdle ||
             !SpiIdle(SPI3) || !ImuDmaStopped()) {
    return false;  // A task IMU transfer owns the bus: never wait for it.
  }
  driver_lock = true;
  driver_wait_sample = false;
  // Record only: the hold runs to the return's first true.
  driver_lock_cycles = DWT->CYCCNT;
  driver_lock_timed = true;
  return true;
}
// The hold just ended: record it (count and maximum, nothing decides on it).
static void DriverHoldEnd(void) {
  if (!driver_lock_timed) {
    return;
  }
  driver_lock_timed = false;
  const uint32_t per_us = SystemCoreClock / 1000000U;
  if (per_us != 0U) {
    TimingSpi3Hold((DWT->CYCCNT - driver_lock_cycles) / per_us);
  }
}
bool DeviceBoardDriverRelease(void) {
  if (driver_lock) {
    if (driver_phase != kImuIdle) {
      DriverRestore();  // CS high, SPI3 back to the IMU's idle profile.
    }
    driver_lock = false;
  }
  if (driver_resume) {
    if (!DeviceBoardImuStreamStart()) {
      return false;  // Nothing stops: the next return retries.
    }
    driver_resume = false;
    driver_wait_sample = true;
    driver_resume_samples = gDeviceBoardImuStream.new_samples;
  }
  if (driver_wait_sample) {
    if (stream_on &&
        gDeviceBoardImuStream.new_samples == driver_resume_samples) {
      return false;
    }
    driver_wait_sample = false;
  }
  DriverHoldEnd();
  return true;
}
bool DeviceBoardDriverLocked(void) { return driver_lock || driver_resume; }
bool DeviceBoardDriverStart(uint64_t now_us, uint8_t side, uint16_t command) {
  if (side > 1U || driver_phase != kImuIdle) {
    return false;
  }
  // The first frame of a sequence takes the lock; the sequence's owner
  // returns it (DeviceBoardDriverRelease), never per frame.
  if (!driver_lock && !DeviceBoardDriverLock()) {
    return false;
  }
  spi_profile = (SpiProfile){SPI3->CR1,  SPI3->CR2,     SPI3->CFG1,
                             SPI3->CFG2, SPI3->CRCPOLY, SPI3->I2SCFGR};
  DeselectAll();
  ResetSpi();
  SPI3->CFG1 = LL_SPI_BAUDRATEPRESCALER_DIV16 | LL_SPI_DATAWIDTH_16BIT;
  LL_SPI_SetInternalSSLevel(SPI3, LL_SPI_SS_LEVEL_HIGH);
  LL_SPI_WriteReg(SPI3, CFG2, SPI_CFG2_MASTER | SPI_CFG2_SSM | SPI_CFG2_CPHA);
  LL_SPI_EnableGPIOControl(SPI3);
  LL_SPI_SetTransferSize(SPI3, 1);
  LL_SPI_Enable(SPI3);
  driver_command = command;
  driver_started_us = driver_last_us = now_us;
  LL_GPIO_ResetOutputPin(side == 0U ? DRV_L_nCS_GPIO_Port : DRV_R_nCS_GPIO_Port,
                         side == 0U ? DRV_L_nCS_Pin : DRV_R_nCS_Pin);
  __DSB();
  driver_edge_cycles = DWT->CYCCNT;
  driver_phase = kImuSetup;
  return true;
}
DeviceBoardStatus DeviceBoardDriverPoll(uint64_t now_us, uint16_t* response) {
  if (driver_phase == kImuIdle) {
    return kDeviceBoardIdle;
  }
  if (response == NULL || now_us < driver_last_us ||
      (SPI3->SR & kSpiErrors) != 0U) {
    DriverRestore();
    return kDeviceBoardIoError;
  }
  driver_last_us = now_us;
  if (now_us - driver_started_us >= 1000U) {
    DriverRestore();
    return kDeviceBoardTimeout;
  }
  if (DWT->CYCCNT - driver_edge_cycles < SystemCoreClock / 1000000U) {
    return kDeviceBoardBusy;
  }
  if (driver_phase == kImuSetup) {
    if (!LL_SPI_IsActiveFlag_TXP(SPI3)) {
      return kDeviceBoardBusy;
    }
    LL_SPI_TransmitData16(SPI3, driver_command);
    LL_SPI_StartMasterTransfer(SPI3);
    driver_phase = kImuTransfer;
  } else if (driver_phase == kImuTransfer) {
    if (!LL_SPI_IsActiveFlag_RXP(SPI3) || !LL_SPI_IsActiveFlag_EOT(SPI3)) {
      return kDeviceBoardBusy;
    }
    driver_response = LL_SPI_ReceiveData16(SPI3);
    driver_edge_cycles = DWT->CYCCNT;
    driver_phase = kImuHold;
  } else {
    *response = driver_response;
    DriverRestore();
    return kDeviceBoardDone;
  }
  return kDeviceBoardBusy;
}

// ---- IMU stream
// ------------------------------------------------- Both interrupts run at
// priority 7 and do not preempt each other; the sensor task never touches the
// IMU transfer state while stream_on is set (every task entry point above
// refuses or stops the stream first). The driver IC's lock stops the stream
// for its whole sequence and restarts it on return (DeviceBoardDriverLock).
enum { kStreamBytes = kDeviceBoardImuFrameBytes + 1 };
static const uint8_t kStreamTx[kStreamBytes] = {0x80U | 0x1eU};  // STATUS_REG
static const uint8_t kStatusZeroBits = 0x78U;  // See lsm6dsv16x.c.
static uint32_t stream_cycles_last, stream_remainder;
static uint64_t stream_us;
static uint32_t stream_new_cycles;
static bool stream_has_new;
static uint32_t stream_not_ready_run;  // Not-ready frames since the last new.
static volatile uint32_t stream_sequence;
// The sequence when the stream last started: a frame left over from before
// (published but not taken) is never handed to the new session.
static uint32_t stream_start_sequence;
static DeviceBoardImuFrame stream_frame;
volatile DeviceBoardImuStreamStats gDeviceBoardImuStream;
// The previous good frame's gyro then accel bytes.
enum { kStreamGyro = 5, kStreamAccel = 11 };  // Offsets in rx (cmd slot 0).
static uint8_t stream_last[12];
static bool stream_has_last;

// Six output bytes equal: two fixed-size copies, no loop.
static bool StreamSame(const uint8_t* a, const uint8_t* b) {
  uint32_t a32, b32;
  uint16_t a16, b16;
  memcpy(&a32, a, sizeof(a32));
  memcpy(&b32, b, sizeof(b32));
  memcpy(&a16, a + 4, sizeof(a16));
  memcpy(&b16, b + 4, sizeof(b16));
  return a32 == b32 && a16 == b16;
}

// The interrupts' own microsecond clock for the transfer deadlines: a
// remainder carried like the task's clock, never a 64-bit division.
static uint64_t StreamNowUs(void) {
  const uint32_t per_us = SystemCoreClock / 1000000U;
  const uint32_t cycles = DWT->CYCCNT;
  const uint32_t delta = (cycles - stream_cycles_last) + stream_remainder;
  stream_cycles_last = cycles;
  stream_us += delta / per_us;
  stream_remainder = delta % per_us;
  return stream_us;
}

// Moves the read on as far as it can without waiting for the bus: through
// the 1 us CS guards, not through the transfer itself.
static DeviceBoardStatus StreamAdvance(uint64_t now_us,
                                       uint8_t rx[kStreamBytes]) {
  DeviceBoardStatus status = DeviceBoardImuPoll(now_us, rx, kStreamBytes);
  for (int i = 0; i < 2 && status == kDeviceBoardBusy; ++i) {
    if (!DeviceBoardImuWaitGuard()) {
      break;
    }
    status = DeviceBoardImuPoll(now_us, rx, kStreamBytes);
  }
  return status;
}

static bool StreamFinish(DeviceBoardStatus status,
                         const uint8_t rx[kStreamBytes]) {
  if (status == kDeviceBoardBusy || status == kDeviceBoardIdle) {
    return false;
  }
  if (status != kDeviceBoardDone) {
    ++gDeviceBoardImuStream.errors;
    if (status == kDeviceBoardTimeout) {
      ++gDeviceBoardImuStream.timeouts;
    } else {
      ++gDeviceBoardImuStream.transfer_errors;
    }
    return false;
  }
  // The hold mark is the moment the transfer was seen complete.
  const uint32_t done = imu_edge_cycles;
  uint8_t flags = rx[1];
  ++gDeviceBoardImuStream.frames;
  if ((flags & kStatusZeroBits) == 0U) {
    // STATUS is read first; a sample that lands while the rest is
    // read has its flag cleared by that very read. Its output differs from
    // the previous good frame, so a change also counts as new, per sensor.
    const uint8_t chip = (uint8_t)(flags & 3U);
    uint8_t ready = chip;
    if (stream_has_last) {
      if (!StreamSame(&rx[kStreamGyro], &stream_last[0])) {
        ready |= 2U;
      }
      if (!StreamSame(&rx[kStreamAccel], &stream_last[6])) {
        ready |= 1U;
      }
    }
    memcpy(stream_last, &rx[kStreamGyro], sizeof(stream_last));
    stream_has_last = true;
    if (chip == 2U) {
      ++gDeviceBoardImuStream.status_gyro_only;
    } else if (chip == 1U) {
      ++gDeviceBoardImuStream.status_accel_only;
    }
    if (ready != chip) {
      ++gDeviceBoardImuStream.new_by_change;
    }
    if ((ready & 2U) != 0U) {
      ++gDeviceBoardImuStream.new_gyro;
    }
    flags = (uint8_t)(flags | ready);
    if (ready == 0U) {
      ++gDeviceBoardImuStream.not_ready;
      // Record only: how long the not-ready run has gone on.
      ++stream_not_ready_run;
      TimingImuNotReady(stream_not_ready_run);
      // Nothing new: keep the slot for a frame the task has not taken yet.
      return false;
    } else {
      ++gDeviceBoardImuStream.new_samples;
      stream_not_ready_run = 0;
      if (stream_has_new) {
        const uint32_t gap_us =
            (done - stream_new_cycles) / (SystemCoreClock / 1000000U);
        TimingImuGap(gap_us);  // Record only.
        if (gap_us > gDeviceBoardImuStream.max_gap_us) {
          gDeviceBoardImuStream.max_gap_us = gap_us;
        }
        if (gap_us > kDeviceBoardImuLongGapUs) {
          ++gDeviceBoardImuStream.long_gaps;
        }
      }
      stream_has_new = true;
      stream_new_cycles = done;
    }
  } else {
    stream_not_ready_run = 0;  // A bad status frame ends a not-ready run.
  }
  // Odd while writing: a reader that saw an odd or changed count retries.
  stream_sequence = stream_sequence + 1U;
  __DMB();
  stream_frame.done_cycles = done;
  memcpy(stream_frame.data, &rx[1], kDeviceBoardImuFrameBytes);
  stream_frame.data[0] = flags;
  __DMB();
  stream_sequence = stream_sequence + 1U;
  return true;
}

bool DeviceBoardImuStreamStart(void) {
  if (stream_on) {
    return true;
  }
  if (SystemCoreClock < 1000000U || !DeviceBoardImuAvailable()) {
    return false;
  }
  stream_cycles_last = DWT->CYCCNT;
  stream_remainder = 0;
  stream_us = 0;
  stream_has_new = false;
  stream_has_last = false;  // A stop may span samples: trust STATUS first.
  stream_not_ready_run = 0;
  stream_start_sequence = stream_sequence;  // Both interrupts are masked.
  gDeviceBoardImuStream.max_gap_us = 0;
  LL_APB1_GRP1_EnableClock(LL_APB1_GRP1_PERIPH_TIM12);
  TIM12->CR1 = 0;
  TIM12->DIER = 0;
  // APB1 timer clock = SystemCoreClock (as TIM7): 1 MHz count.
  TIM12->PSC = SystemCoreClock / 1000000U - 1U;
  TIM12->ARR = kDeviceBoardImuStreamPeriodUs - 1U;
  TIM12->CNT = 0;
  TIM12->EGR = TIM_EGR_UG;  // Loads PSC now.
  TIM12->SR = 0;
  NVIC_ClearPendingIRQ(TIM8_BRK_TIM12_IRQn);
  NVIC_ClearPendingIRQ(SPI3_IRQn);
  stream_on = true;
  __DSB();
  TIM12->DIER = TIM_DIER_UIE;
  TIM12->CR1 = TIM_CR1_CEN;
  NVIC_EnableIRQ(TIM8_BRK_TIM12_IRQn);
  return true;
}

void DeviceBoardImuStreamStop(void) {
  StreamHalt();
  // A stop asked by the IMU's owner: the driver's return restarts nothing.
  driver_resume = driver_wait_sample = false;
}

static void StreamHalt(void) {
  // Mask both lines before touching shared state: after this neither
  // interrupt can run, so the abort below cannot race them.
  NVIC_DisableIRQ(TIM8_BRK_TIM12_IRQn);
  NVIC_DisableIRQ(SPI3_IRQn);
  __DSB();
  __ISB();
  TIM12->CR1 = 0;
  TIM12->DIER = 0;
  TIM12->SR = 0;
  stream_on = false;
  if (imu_phase != kImuIdle) {
    RestoreSpi();  // CS high, DMA off, SPI3 reset to its idle profile.
  }
  NVIC_ClearPendingIRQ(TIM8_BRK_TIM12_IRQn);
  NVIC_ClearPendingIRQ(SPI3_IRQn);
}

bool DeviceBoardImuStreamActive(void) { return stream_on; }

bool DeviceBoardImuStreamTake(uint32_t* seen, DeviceBoardImuFrame* output) {
  if (seen == NULL || output == NULL) {
    return false;
  }
  for (int attempt = 0; attempt < 3; ++attempt) {
    const uint32_t before = stream_sequence;
    __DMB();
    if (before == *seen || before == stream_start_sequence) {
      return false;
    }
    if ((before & 1U) != 0U) {
      continue;
    }
    DeviceBoardImuFrame copy;
    copy.done_cycles = stream_frame.done_cycles;
    memcpy(copy.data, stream_frame.data, sizeof(copy.data));
    __DMB();
    if (stream_sequence == before) {
      copy.sequence = before;
      *output = copy;
      *seen = before;
      return true;
    }
  }
  return false;
}

uint64_t DeviceBoardImuReceivedUs(uint64_t now_us, uint32_t cycles_now,
                                  uint32_t done_cycles,
                                  uint32_t cycles_per_us) {
  const int32_t lag = (int32_t)(cycles_now - done_cycles);
  if (lag <= 0 || cycles_per_us == 0U) {
    return now_us;
  }
  const uint64_t lag_us = (uint32_t)lag / cycles_per_us;
  return lag_us > now_us ? 0U : now_us - lag_us;
}

bool DeviceBoardImuStreamTimerIrq(void) {
  TIM12->SR = 0;
  if (!stream_on) {
    return false;
  }
  ++gDeviceBoardImuStream.ticks;
  const uint64_t now_us = StreamNowUs();
  uint8_t rx[kStreamBytes];
  bool published = false;
  if (imu_phase != kImuIdle) {
    // The end interrupt was missed or the read hangs: the deadline decides.
    const DeviceBoardStatus late = StreamAdvance(now_us, rx);
    if (late == kDeviceBoardDone) {
      ++gDeviceBoardImuStream.timer_finished;  // Record only.
    }
    published = StreamFinish(late, rx);
    if (imu_phase != kImuIdle) {
      ++gDeviceBoardImuStream.overruns;
      return published;
    }
  }
  if (driver_phase != kImuIdle || !SpiIdle(SPI3) || !ImuDmaStopped()) {
    ++gDeviceBoardImuStream.skipped_busy;
    return published;
  }
  if (!ImuStartBytes(now_us, kStreamTx, kStreamBytes,
                     kDeviceBoardImuStreamTimeoutUs)) {
    ++gDeviceBoardImuStream.errors;
    ++gDeviceBoardImuStream.start_errors;
    return published;
  }
  NVIC_ClearPendingIRQ(SPI3_IRQn);
  NVIC_EnableIRQ(SPI3_IRQn);
  // Through the CS setup guard to the DMA start; the end interrupt finishes.
  const DeviceBoardStatus status = StreamAdvance(now_us, rx);
  return StreamFinish(status, rx) || published;
}

bool DeviceBoardImuStreamSpiIrq(void) {
  // Masked until the next start, as before: on the robot, clearing IER did
  // not stop this interrupt.
  NVIC_DisableIRQ(SPI3_IRQn);
  if (!stream_on || imu_phase != kImuTransfer) {
    return false;
  }
  uint8_t rx[kStreamBytes];
  // EOT can lead the RX DMA's last byte by a few bus cycles: wait at most
  // the CS guard (1 us) for the streams to drain before leaving it to the
  // next timer period.
  const uint32_t begin = DWT->CYCCNT;
  DeviceBoardStatus status = kDeviceBoardBusy;
  for (uint32_t i = 0; i <= imu_guard_cycles; ++i) {
    status = StreamAdvance(StreamNowUs(), rx);
    if (imu_phase != kImuTransfer ||
        (uint32_t)(DWT->CYCCNT - begin) >= imu_guard_cycles) {
      break;
    }
  }
  return StreamFinish(status, rx);
}
