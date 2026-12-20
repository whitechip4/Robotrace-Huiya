#include "motor_probe.h"

#include <math.h>
#include <string.h>

#include "foc.h"
#include "main.h"
#include "motor_sample.h"

volatile uint32_t gMotorProbeMetrics[80];
static MotorSampleState samples[2];
static Foc controllers[2];
static uint32_t generation;
static uint64_t previous_us;
static uint32_t previous_cycles;
static bool has_previous;
static bool running;

static bool Phase(TIM_TypeDef* timer, uint32_t* phase) {
  for (unsigned attempt = 0; attempt < 3; ++attempt) {
    const uint32_t before = timer->CR1;
    const uint32_t count = timer->CNT;
    const uint32_t after = timer->CR1;
    if ((before & TIM_CR1_CEN) == 0U || count > 7000U) {
      return false;
    }
    if (((before ^ after) & TIM_CR1_DIR) != 0U) {
      ++gMotorProbeMetrics[63];
      continue;  // A real CNT0 crossing is a deadline miss, not a guard fault.
    }
    *phase = (before & TIM_CR1_DIR) != 0U ? 14000U - count : count;
    return true;
  }
  return false;
}

static bool PinsConfigured(void) {
  return LL_GPIO_GetPinMode(DRV_DRVOFF_GPIO_Port, DRV_DRVOFF_Pin) ==
             LL_GPIO_MODE_OUTPUT &&
         LL_GPIO_GetPinMode(DRV_INL_EN_GPIO_Port, DRV_INL_EN_Pin) ==
             LL_GPIO_MODE_OUTPUT;
}
static bool OutputsDisabled(void) {
  return (DRV_DRVOFF_GPIO_Port->ODR & DRV_DRVOFF_Pin) != 0U &&
         (DRV_DRVOFF_GPIO_Port->IDR & DRV_DRVOFF_Pin) != 0U &&
         (DRV_INL_EN_GPIO_Port->ODR & DRV_INL_EN_Pin) == 0U &&
         (DRV_INL_EN_GPIO_Port->IDR & DRV_INL_EN_Pin) == 0U &&
         TIM1->CCER == 0U && TIM8->CCER == 0U &&
         (TIM1->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE)) == 0U &&
         (TIM8->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE)) == 0U;
}
static bool PreloadsEnabled(TIM_TypeDef* timer) {
  return (timer->CCMR1 & (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE)) ==
             (TIM_CCMR1_OC1PE | TIM_CCMR1_OC2PE) &&
         (timer->CCMR2 & TIM_CCMR2_OC3PE) != 0U && timer->ARR > 0U &&
         timer->ARR <= 65535U;
}
static bool Fail(bool safety) {
  ++gMotorProbeMetrics[3];
  if (safety) {
    ++gMotorProbeMetrics[4];
  }
  running = false;
  gMotorProbeMetrics[0] = 3;
  return false;
}
bool MotorProbeInit(void) {
  running = false;
  memset((void*)gMotorProbeMetrics, 0, sizeof(gMotorProbeMetrics));
  gMotorProbeMetrics[1] = 0x53594E54U;
  gMotorProbeMetrics[9] = SystemCoreClock;
  gMotorProbeMetrics[8] = SystemCoreClock / 20000U;
  for (unsigned at = 52; at < 56; ++at) {
    gMotorProbeMetrics[at] = UINT32_MAX;
  }
  gMotorProbeMetrics[66] = UINT32_MAX;
  gMotorProbeMetrics[67] = UINT32_MAX;
  if (!PinsConfigured() || !OutputsDisabled() || !PreloadsEnabled(TIM1) ||
      !PreloadsEnabled(TIM8) || SystemCoreClock != 280000000U ||
      TIM1->PSC != 0U || TIM8->PSC != 0U || TIM1->ARR != 7000U ||
      TIM8->ARR != 7000U || TIM1->RCR != 1U || TIM8->RCR != 1U ||
      (DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U) {
    return Fail(true);
  }
  // Explicit arithmetic fixtures ONLY. These are not measured offsets,
  // current gains, motor constants or a real rotor reference.
  const MotorSampleConfig sample = {.offset_code = {2048, 2048, 2048},
                                    .amps_per_code = {0.001f, 0.001f, 0.001f},
                                    .counts_per_rev = 4096,
                                    .pole_pairs = 6,
                                    .encoder_sign = 1,
                                    .reference_count = 0,
                                    .electrical_offset_rad = 0.25f,
                                    .max_age_us = 50,
                                    .max_encoder_gap_us = 100,
                                    .current_calibrated = true,
                                    .angle_calibrated = true};
  const FocConfig foc = {.period_us = 50,
                         .max_step_us = 100,
                         .max_sample_age_us = 50,
                         .kp_v_per_a = 8,
                         .ki_v_per_as = 100,
                         .current_limit_a = 1,
                         .trip_current_a = 2,
                         .min_bus_v = 5,
                         .max_bus_v = 17,
                         .min_duty = 0.05f,
                         .max_duty = 0.70f};
  for (unsigned side = 0; side < 2; ++side) {
    if (!MotorSampleInit(&samples[side], &sample) ||
        !FocInit(&controllers[side], &foc)) {
      return Fail(false);
    }
  }
  generation = 0;
  previous_us = 0;
  previous_cycles = 0;
  has_previous = false;
  running = true;
  gMotorProbeMetrics[0] = 1;
  return true;
}
void MotorProbeStop(void) {
  running = false;
  if (gMotorProbeMetrics[0] == 1U) {
    gMotorProbeMetrics[0] = 2;
  }
}
bool MotorProbeStep(uint64_t now_us) {
  const uint32_t begin = DWT->CYCCNT;
  if (!running) {
    return false;
  }
  uint32_t entry_phase[2];
  if (!Phase(TIM1, &entry_phase[0]) || !Phase(TIM8, &entry_phase[1])) {
    return Fail(true);
  }
  for (unsigned side = 0; side < 2; ++side) {
    const uint32_t margin = 14000U - entry_phase[side];
    gMotorProbeMetrics[48U + side] = entry_phase[side];
    if (margin < gMotorProbeMetrics[52U + side]) {
      gMotorProbeMetrics[52U + side] = margin;
    }
    if (entry_phase[side] > gMotorProbeMetrics[58U + side]) {
      gMotorProbeMetrics[58U + side] = entry_phase[side];
    }
    if (entry_phase[side] < 7000U) {
      ++gMotorProbeMetrics[62];
    }
  }
  if (has_previous) {
    if (now_us <= previous_us || now_us - previous_us > UINT32_MAX) {
      return Fail(false);
    }
    const uint32_t gap_cycles = begin - previous_cycles;
    gMotorProbeMetrics[47] = gap_cycles;
    const uint32_t gap = gap_cycles / (SystemCoreClock / 1000000U);
    if (gap > gMotorProbeMetrics[39]) {
      gMotorProbeMetrics[39] = gap;
    }
    if (gap_cycles > gMotorProbeMetrics[8]) {
      ++gMotorProbeMetrics[40];
    }
  }
  previous_us = now_us;
  previous_cycles = begin;
  has_previous = true;
  gMotorProbeMetrics[41] = (uint32_t)now_us;
  gMotorProbeMetrics[42] = (uint32_t)(now_us >> 32);
  const uint32_t halls = GPIOD->IDR;
  gMotorProbeMetrics[18] = halls;
  const uint8_t hall[2] = {(uint8_t)(((halls & HALL_L_1_Pin) != 0U ? 1U : 0U) |
                                     ((halls & HALL_L_2_Pin) != 0U ? 2U : 0U) |
                                     ((halls & HALL_L_3_Pin) != 0U ? 4U : 0U)),
                           (uint8_t)(((halls & HALL_R_1_Pin) != 0U ? 1U : 0U) |
                                     ((halls & HALL_R_2_Pin) != 0U ? 2U : 0U) |
                                     ((halls & HALL_R_3_Pin) != 0U ? 4U : 0U))};
  gMotorProbeMetrics[16] = TIM3->CNT;
  gMotorProbeMetrics[17] = TIM4->CNT;
  ADC_TypeDef* const adc[2] = {ADC1, ADC2};
  TIM_TypeDef* const timers[2] = {TIM1, TIM8};
  uint32_t compares[2][3];
  uint32_t sample_cycles[2];
  uint32_t foc_cycles[2];
  ++generation;
  gMotorProbeMetrics[38] = generation;
  const uint32_t calculation_begin = DWT->CYCCNT;
  for (unsigned side = 0; side < 2; ++side) {
    const uint32_t side_begin = DWT->CYCCNT;
    gMotorProbeMetrics[10U + side * 3U] = adc[side]->JDR1;
    gMotorProbeMetrics[11U + side * 3U] = adc[side]->JDR2;
    gMotorProbeMetrics[12U + side * 3U] = adc[side]->JDR3;
    gMotorProbeMetrics[19U + side] = hall[side];
    const uint16_t synthetic_count = (uint16_t)(generation * (side + 1U));
    gMotorProbeMetrics[36U + side] = synthetic_count;
    const int32_t wave = (int32_t)(generation % 512U) - 256;
    // Generated bounded test currents; the actual ADCs remain separate words.
    MotorSampleInput raw = {
        .adc = {(uint16_t)(2048 + wave), (uint16_t)(2048 - wave / 2),
                (uint16_t)(2048 - wave + wave / 2)},
        .encoder_count = synthetic_count,
        .hall_code = hall[side],
        .sampled_us = now_us,
        .generation = generation,
        .adc_valid = true,
        .encoder_valid = true,
        .hall_valid = true};
    MotorSampleOutput converted;
    const uint32_t sample_begin = DWT->CYCCNT;
    const bool sample_ok =
        MotorSampleStep(&samples[side], &raw, now_us, &converted);
    sample_cycles[side] = DWT->CYCCNT - sample_begin;
    if (!sample_ok) {
      gMotorProbeMetrics[46] |= 1U << side;
      return Fail(false);
    }
    gMotorProbeMetrics[22U + side] = (converted.current_valid ? 1U : 0U) |
                                     (converted.angle_valid ? 2U : 0U) |
                                     (converted.delta_valid ? 4U : 0U) |
                                     (converted.hall_valid ? 8U : 0U);
    FocInput input = {
        .phase_a = {converted.phase_a[0], converted.phase_a[1],
                    converted.phase_a[2]},
        .electrical_angle_rad = converted.electrical_angle_rad,
        .bus_v = 7.4f,
        .id_ref_a = 0,
        .iq_ref_a = 0.35f + 0.65f * (float)(generation % 256U) / 255.0f,
        .sampled_us = now_us,
        .generation = generation,
        .sample_valid = converted.current_valid && converted.angle_valid,
        .calibrated = true,
        .driver_fault = false,
        .enable = true};
    FocOutput result;
    const uint32_t foc_begin = DWT->CYCCNT;
    const bool ok = FocStep(&controllers[side], &input, now_us, &result);
    foc_cycles[side] = DWT->CYCCNT - foc_begin;
    gMotorProbeMetrics[30U + side] = (uint32_t)result.fault;
    if (result.saturated) {
      ++gMotorProbeMetrics[60U + side];
    }
    if (!ok || !result.enabled) {
      gMotorProbeMetrics[46] |= 1U << side;
      return Fail(false);
    }
    for (unsigned phase = 0; phase < 3; ++phase) {
      if (!isfinite(result.duty[phase]) || result.duty[phase] < 0.0f ||
          result.duty[phase] > 1.0f) {
        return Fail(false);
      }
      compares[side][phase] =
          (uint32_t)(result.duty[phase] * (float)timers[side]->ARR);
    }
    gMotorProbeMetrics[43U + side] = DWT->CYCCNT - side_begin;
  }
  const uint32_t calculation_cycles = DWT->CYCCNT - calculation_begin;
  if (calculation_cycles > gMotorProbeMetrics[45]) {
    gMotorProbeMetrics[45] = calculation_cycles;
  }
  // Recheck immediately before ANY compare write. Preload means no software
  // update event is needed, and external bridge enables remain disabled.
  if (!OutputsDisabled() || !PreloadsEnabled(TIM1) || !PreloadsEnabled(TIM8)) {
    return Fail(true);
  }
  for (unsigned side = 0; side < 2; ++side) {
    gMotorProbeMetrics[32U + side] = timers[side]->CNT;
    gMotorProbeMetrics[34U + side] = timers[side]->CR1;
    timers[side]->CCR1 = compares[side][0];
    timers[side]->CCR2 = compares[side][1];
    timers[side]->CCR3 = compares[side][2];
    for (unsigned phase = 0; phase < 3; ++phase) {
      gMotorProbeMetrics[24U + side * 3U + phase] = compares[side][phase];
    }
  }
  __DSB();
  // Both bridges must finish before the same next CNT0 update. DWT catches a
  // full phase wrap too. Its interval starts before entry phase reads, so this
  // cross-check is conservative by the small snapshot overhead.
  uint32_t finish_phase[2];
  if (!Phase(TIM1, &finish_phase[0]) || !Phase(TIM8, &finish_phase[1])) {
    return Fail(true);
  }
  const uint32_t write_cycles = DWT->CYCCNT - begin;
  for (unsigned side = 0; side < 2; ++side) {
    gMotorProbeMetrics[50U + side] = finish_phase[side];
    const bool late = finish_phase[side] < entry_phase[side] ||
                      write_cycles >= 14000U - entry_phase[side];
    const uint32_t margin = late ? 0U : 14000U - finish_phase[side];
    if (late) {
      ++gMotorProbeMetrics[56U + side];
      if (gMotorProbeMetrics[64U + side] == 0U) {
        gMotorProbeMetrics[64U + side] = generation;
      }
      if (generation > 1U) {
        ++gMotorProbeMetrics[68U + side];
      }
    }
    if (margin < gMotorProbeMetrics[54U + side]) {
      gMotorProbeMetrics[54U + side] = margin;
    }
    if (generation > 1U && margin < gMotorProbeMetrics[66U + side]) {
      gMotorProbeMetrics[66U + side] = margin;
    }
  }
  // Keep these additional stage metric stores off the CCR deadline path.
  for (unsigned side = 0; side < 2; ++side) {
    if (sample_cycles[side] > gMotorProbeMetrics[72U + side]) {
      gMotorProbeMetrics[72U + side] = sample_cycles[side];
    }
    if (foc_cycles[side] > gMotorProbeMetrics[74U + side]) {
      gMotorProbeMetrics[74U + side] = foc_cycles[side];
    }
    gMotorProbeMetrics[76U + side] = sample_cycles[side];
    gMotorProbeMetrics[78U + side] = foc_cycles[side];
  }
  ++gMotorProbeMetrics[2];
  const uint32_t cycles = DWT->CYCCNT - begin;
  if (generation == 1U) {
    gMotorProbeMetrics[71] = cycles;
  } else if (cycles > gMotorProbeMetrics[70]) {
    gMotorProbeMetrics[70] = cycles;
  }
  gMotorProbeMetrics[6] = cycles;
  if (cycles > gMotorProbeMetrics[5]) {
    gMotorProbeMetrics[5] = cycles;
  }
  if (cycles > gMotorProbeMetrics[8]) {
    ++gMotorProbeMetrics[7];
  }
  return true;
}
