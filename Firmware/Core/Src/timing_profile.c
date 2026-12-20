#include "timing_profile.h"

#include <string.h>

#include "fast_code.h"
#include "foc.h"
#include "line_follow.h"
#include "line_track.h"
#include "main.h"
#include "pwm_window.h"
#include "odometry.h"
#include "speed_profile.h"
#include "trace_board.h"
#include "velocity.h"
#include "yaw_reference.h"
#if HUIYA_TIMING_MOTOR
#include "motor_probe.h"
#include "timing_stack.h"
#include "timing_work.h"
static uint32_t motor_paired;
#if HUIYA_TRACE_ENABLED
#include "fault_map.h"
static uint32_t trace_pair, trace_late_left, trace_late_right;
static uint32_t trace_saturated_left, trace_saturated_right;
static void TraceTimingFast(bool failed) {
  const uint32_t pair = gMotorProbeMetrics[38];
  if (!failed && pair == trace_pair) {
    return;
  }
  trace_pair = pair;
  const uint32_t cycles_per_us = SystemCoreClock / 1000000U;
  if (cycles_per_us == 0) {
    return;
  }
  const uint32_t left = gMotorProbeMetrics[48], right = gMotorProbeMetrics[49];
  const uint32_t phase = left > right ? left : right;
  const TraceBoardFastInput input = {
      .current_age_us = gMotorProbeMetrics[47] / cycles_per_us,
      .elapsed_us = gMotorProbeMetrics[6] / cycles_per_us,
      .budget_us = phase < 14000U ? (14000U - phase) / cycles_per_us : 0,
      .fault = FaultFromFoc((FocFault)(gMotorProbeMetrics[30]
                                           ? gMotorProbeMetrics[30]
                                           : gMotorProbeMetrics[31])),
      .flags = (uint16_t)(0x8000U | (failed ? 4U : 1U)),
      .source = kTraceBoardSourceSyntheticFoc,
      .fresh = !failed,
      .deadline_missed = trace_late_left != gMotorProbeMetrics[56] ||
                         trace_late_right != gMotorProbeMetrics[57],
      .saturated = trace_saturated_left != gMotorProbeMetrics[60] ||
                   trace_saturated_right != gMotorProbeMetrics[61]};
  trace_late_left = gMotorProbeMetrics[56];
  trace_late_right = gMotorProbeMetrics[57];
  trace_saturated_left = gMotorProbeMetrics[60];
  trace_saturated_right = gMotorProbeMetrics[61];
  TRACE_BOARD_FAST(HAL_GetTick(), &input);
}
#define TRACE_TIMING_FAST(failed) TraceTimingFast(failed)
#else
#define TRACE_TIMING_FAST(...) ((void)0)
#endif
#endif
#ifndef HUIYA_TIMING_CONTROL
#define HUIYA_TIMING_CONTROL 1
#endif
// Independent SWD metrics: calls, failed chains, output checksum, saturation.
volatile uint32_t gTimingControlMetrics[4];
volatile uint32_t gTimingBackgroundMetrics[3];
void TimingProfileBackgroundDone(uint32_t response_ticks) {
  if (gTimingProfileStatus.state != 1U) {
    return;
  }
  ++gTimingBackgroundMetrics[0];
  if (response_ticks >= 10U) {
    ++gTimingBackgroundMetrics[1];
  }
  if (response_ticks > gTimingBackgroundMetrics[2]) {
    gTimingBackgroundMetrics[2] = response_ticks;
  }
}
#if HUIYA_TIMING_CONTROL
static SpeedProfile control_speed;
static LineTrack control_track;
static LineFollower control_line;
static YawReference control_yaw;
static Velocity control_velocity;
static Odometry control_odometry;
static uint32_t control_generation;
static float control_distance;
static volatile bool control_ready;
#endif
void TimingProfileControlInit(void) {
  memset((void*)gTimingControlMetrics, 0, sizeof(gTimingControlMetrics));
#if HUIYA_TIMING_CONTROL
  control_ready = false;
  control_generation = 0;
  control_distance = 0;
  // Existing simulator geometry/gains, profiling only; never board settings.
  const VelocityConfig velocity = {.track_m = .11f,
                                   .left_radius_m = .014f,
                                   .right_radius_m = .014f,
                                   .left_kt_nm_a = .00746378438f,
                                   .right_kt_nm_a = .00746378438f,
                                   .speed_kp = 2,
                                   .speed_ki = 8,
                                   .yaw_kp = .05f,
                                   .yaw_ki = .06f,
                                   .antiwindup_per_s = 30,
                                   .current_limit_a = 1.1f,
                                   .period_us = 1000,
                                   .max_step_us = 2000,
                                   .max_sample_age_us = 2000,
                                   .allocation = kVelocityPreserveYaw,
                                   .stop_settle_m_s = .08f,
                                   .stop_hold_m_s = .003f,
                                   .stop_hold_rad_s = .01f};
  const SpeedProfileConfig speed = {2, 3, .002f};
  const LineFollowConfig line = {.02f, 30, 20, 0, 0, 0};
  const LineResponseConfig response = {.03f, .008f, 20, 2000};
  const YawReferenceConfig yaw = {1, 2, 100, 20, .002f};
  const OdometryConfig odometry = {0, 2000, 2000, false};
  LineTrackConfig track = {.process = {.threshold = .2f,
                                       .min_peak = .3f,
                                       .min_weight = .1f,
                                       .max_width_m = .03f,
                                       .saturation_count = 4095,
                                       .max_age_us = 2000},
                           .search_half_width_m = .012f,
                           .max_shift_m_s = 1.5f,
                           .tie_margin_m = .002f,
                           .edge_margin_m = .006f,
                           .recovery_us = 500000,
                           .reacquire_frames = 2};
  for (uint32_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    track.process.channel[i] = (LineChannel){.x_m = .04f,
                                             .y_m = ((float)i - 7.5f) * .004f,
                                             .black_delta = 0,
                                             .white_delta = 1000};
  }
  const bool ok = SpeedProfileInit(&control_speed, &speed, 0) &&
                  LineTrackInit(&control_track, &track) &&
                  LineFollowInit(&control_line, &line, &response) &&
                  YawReferenceInit(&control_yaw, &yaw) &&
                  VelocityInit(&control_velocity, &velocity) &&
                  OdometryInit(&control_odometry, &odometry);
  if (!ok) {
    ++gTimingControlMetrics[1];
    return;
  }
  __DMB();
  control_ready = true;
#endif
}
void TimingProfileControlStep(void) {
#if HUIYA_TIMING_CONTROL
  if (!control_ready || gTimingProfileStatus.state != 1U) {
    return;
  }
  __DMB();
  const uint32_t n = ++control_generation;
  const uint64_t now = (uint64_t)n * 1000U;
  const float target = (n / 1000U) % 2U ? .5f : 1.0f;
  SpeedProfileOutput speed;
  bool ok = SpeedProfileStep(&control_speed, target, .001f, &speed);
  LineFrame frame = {.off_mask = UINT16_MAX,
                     .on_mask = UINT16_MAX,
                     .off_id = n,
                     .on_id = n,
                     .captured_us = now,
                     .off_before_on = true,
                     .all_channels_complete = true};
  const uint32_t phase = (n / 100U) % 4U;
  const uint32_t center = phase == 0U ? 7U : phase == 2U ? 9U : 8U;
  for (uint32_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    frame.off[i] = 100;
    frame.on[i] = (i >= center - 1U && i <= center + 1U) ? 1100 : 100;
  }
  // Quantized synthetic encoder speeds and gyro; no plant/hardware reads.
  const uint32_t ticks = 22U + (n / 200U) % 5U;
  const float distance_step = (float)ticks * .00002f;
  const float wheel_speed = distance_step / .001f / .014f;
  const float gyro = ((float)((n / 250U) % 5U) - 2.0f) * .15f;
  control_distance += distance_step;
  LineTrackOutput tracked;
  ok = LineTrackStep(&control_track, &frame, now, distance_step, kTrackCrossNone,
                     &tracked) &&
       ok;
  LineFollowOutput line;
  const float curvature = ((float)((n / 500U) % 5U) - 2.0f) * .5f;
  ok = LineFollowStep(&control_line, tracked.x_m, tracked.y_m, tracked.valid,
                      tracked.observation.valid, speed.speed_m_s, curvature,
                      now, true, &line) &&
       ok;
  const bool secondary = ((n / 2000U) & 1U) != 0U;
  const YawReferenceInput yaw_input = {
      .speed_ref_m_s = speed.speed_m_s,
      .curvature_per_m = curvature,
      .line_rad_s = secondary ? line.correction_rad_s : line.primary_rad_s,
      .mode = secondary ? kYawSecondary : kYawPrimary,
      .line_valid = line.valid,
      .enable = true};
  YawReferenceOutput yaw;
  ok = YawReferenceStep(&control_yaw, &yaw_input, .001f, &yaw) && ok;
  const VelocityInput input = {.speed_ref_m_s = speed.speed_m_s,
                               .acceleration_ref_m_s2 = speed.acceleration_m_s2,
                               .yaw_ref_rad_s = yaw.yaw_rad_s,
                               .left_rad_s = wheel_speed - .1f,
                               .right_rad_s = wheel_speed + .1f,
                               .gyro_rad_s = gyro,
                               .command_us = now,
                               .encoder_us = now,
                               .gyro_us = now,
                               .command_valid = true,
                               .encoder_valid = true,
                               .gyro_valid = true,
                               .drive_permitted = true,
                               .enable = true};
  VelocityOutput velocity;
  ok = VelocityStep(&control_velocity, &input, now, &velocity) && ok;
  const OdometryInput pose_input = {.encoder_distance_m = control_distance,
                                    .gyro_rad_s = gyro,
                                    .captured_us = now,
                                    .encoder_us = now,
                                    .gyro_us = now,
                                    .generation = n,
                                    .encoder_valid = true,
                                    .gyro_valid = true};
  OdometryOutput pose;
  ok = OdometryStep(&control_odometry, &pose_input, now, &pose) && ok;
#if HUIYA_TRACE_ENABLED
  TraceSnapshotInput trace_input = {.state_flags = kTraceBoardSynthetic};
  if (ok && velocity.enabled && pose.valid) {
    trace_input.progress_m = control_distance;
    trace_input.speed_ref_m_s = speed.speed_m_s;
    trace_input.encoder_m_s = velocity.speed_m_s;
    trace_input.yaw_ref_rad_s = yaw.yaw_rad_s;
    trace_input.gyro_rad_s = gyro;
    trace_input.line_observed_m = tracked.y_m;
    trace_input.left_iq_A = velocity.left_iq_a;
    trace_input.right_iq_A = velocity.right_iq_a;
    trace_input.valid_fields = (1U << 0) | (1U << 1) | (1U << 2) | (1U << 4) |
                               (1U << 5) | (1U << 8) | (1U << 9);
    if (tracked.observation.valid) {
      trace_input.valid_fields |= 1U << 7;
    }
  }
  TRACE_BOARD_CONTROL(HAL_GetTick(), &trace_input, !ok,
                      ok && velocity.saturated);
#endif
  ++gTimingControlMetrics[0];
  if (!ok || !velocity.enabled || !pose.valid) {
    ++gTimingControlMetrics[1];
  }
  if (velocity.saturated) {
    ++gTimingControlMetrics[3];
  }
  uint32_t bits;
  memcpy(&bits, &velocity.left_iq_a, sizeof(bits));
  gTimingControlMetrics[2] ^= bits + n;
  memcpy(&bits, &pose.x_m, sizeof(bits));
  gTimingControlMetrics[2] += bits;
#endif
}
_Static_assert(sizeof(TimingProfileStatus) == 336U,
               "SWD timing ABI must remain 84 words");
volatile TimingProfileStatus gTimingProfileStatus;
#ifndef HUIYA_TIMING_FOC
#define HUIYA_TIMING_FOC 1
#endif
#if HUIYA_TIMING_FOC
static Foc motors[2];
#endif
static uint32_t previous, generation, control_previous;
static uint64_t elapsed;
static volatile uint32_t warmed;
static uint32_t sensor_sample_counter;
#if HUIYA_TIMING_FOC
static const FocConfig kConfig = {.period_us = 50,
                                  .max_step_us = 100,
                                  .max_sample_age_us = 30,
                                  .kp_v_per_a = 1.0f,
                                  .ki_v_per_as = 100.0f,
                                  .current_limit_a = 1.0f,
                                  .trip_current_a = 2.0f,
                                  .min_bus_v = 5.0f,
                                  .max_bus_v = 17.0f,
                                  .min_duty = 0.05f,
                                  .max_duty = 0.70f};
#endif
static void Record(volatile TimingStats* s, uint32_t value) {
  ++s->sequence;
  __DMB();
  if (!s->count || value < s->min) {
    s->min = value;
  }
  if (value > s->max) {
    s->max = value;
  }
  uint32_t old = s->sum_low;
  s->sum_low = old + value;
  s->sum_high += (s->sum_low < old) ? 1U : 0U;
  s->last = value;
  ++s->count;
  __DMB();
  ++s->sequence;
}
void TimingProfileStart(void) {
#if HUIYA_TIMING_DCACHE
  SCB_EnableDCache();
#endif
  // main copied ITCM before RuntimeBoardInit, which already runs code from it.
  TimingProfileControlInit();
#if HUIYA_TIMING_MOTOR
  TimingWorkInit();
  TimingStackPrepare();
  motor_paired = 0;
#endif
  memset((void*)&gTimingProfileStatus, 0, sizeof(gTimingProfileStatus));
#if HUIYA_TIMING_FOC
  if (!FocInit(&motors[0], &kConfig) || !FocInit(&motors[1], &kConfig)) {
    Error_Handler();
  }
#endif
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  gTimingProfileStatus.magic = 0x48545031U;
  gTimingProfileStatus.version = 1;
  gTimingProfileStatus.core_hz = SystemCoreClock;
  gTimingProfileStatus.period_cycles = SystemCoreClock / 20000U;
  RCC->APB2ENR |= RCC_APB2ENR_TIM16EN;
  (void)RCC->APB2ENR;
  TIM16->CR1 = 0;
  TIM16->DIER = 0;
  // Current clock tree: APB2=HCLK/2, timer clock=HCLK=core clock.
  TIM16->PSC = SystemCoreClock / 1000000U - 1U;
  TIM16->ARR = 49U;
  TIM16->CNT = 0;
  TIM16->EGR = TIM_EGR_UG;
  TIM16->SR = 0;
  DBGMCU->APB2FZ1 |= DBGMCU_APB2FZ1_DBG_TIM16;
  NVIC_SetPriority(TIM16_IRQn, 4U);
  NVIC_ClearPendingIRQ(TIM16_IRQn);
  NVIC_EnableIRQ(TIM16_IRQn);
  previous = DWT->CYCCNT;
  elapsed = 0;
  generation = 0;
  warmed = 0;
  sensor_sample_counter = 0;
  gTimingProfileStatus.state = 1;
  TIM16->DIER = TIM_DIER_UIE;
  TIM16->CR1 = TIM_CR1_CEN;
}
void TIM16_IRQHandler(void) {
  const uint32_t begin = DWT->CYCCNT;
  const uint32_t late = TIM16->CNT * (SystemCoreClock / 1000000U);
  TIM16->SR = 0;
  const uint32_t interval = begin - previous;
  previous = begin;
  elapsed += interval;
  const uint64_t warmup = (uint64_t)SystemCoreClock * 2U;
  const bool measure = elapsed >= warmup;
  if (measure) {
    warmed = 1;
  }
  if (elapsed >= warmup + (uint64_t)SystemCoreClock * 30U) {
    TIM16->DIER = 0;
    TIM16->CR1 = 0;
    TimingProfileAdcStop();
    gTimingProfileStatus.elapsed_low = (uint32_t)(elapsed - warmup);
    gTimingProfileStatus.elapsed_high = (uint32_t)((elapsed - warmup) >> 32);
    __DMB();
    gTimingProfileStatus.state = 3;
    return;
  }
  ++generation;
  // Synthetic time isolates actual arithmetic from missing physical samples.
  // No output is connected to a board adapter, PWM, GPIO or motor enable.
#if HUIYA_TIMING_FOC
  const uint64_t now = (uint64_t)generation * 50U;
  for (uint32_t i = 0; i < 2U; ++i) {
    FocInput in = {.phase_a = {0.2f, -0.15f, -0.05f},
                   .electrical_angle_rad =
                       (float)((generation + i * 317U) % 6283U) * 0.001f,
                   .bus_v = 7.4f,
                   .id_ref_a = 0.1f,
                   .iq_ref_a = 0.35f,
                   .sampled_us = now,
                   .generation = generation,
                   .sample_valid = true,
                   .calibrated = true,
                   .enable = true};
    FocOutput discarded;
    const bool ok = FocStep(&motors[i], &in, now, &discarded);
    if (measure) {
      if (ok && discarded.enabled && discarded.fault == kFocNoFault) {
        ++gTimingProfileStatus.foc_active_steps;
      } else {
        ++gTimingProfileStatus.foc_failures;
      }
    }
  }
#endif
  if (measure) {
    Record(&gTimingProfileStatus.foc, DWT->CYCCNT - begin);
    Record(&gTimingProfileStatus.irq_interval, interval);
    Record(&gTimingProfileStatus.irq_entry_lateness, late);
    const uint32_t period = gTimingProfileStatus.period_cycles;
    if (interval >= 2U * period) {
      gTimingProfileStatus.irq_missed_periods += interval / period - 1U;
      ++gTimingProfileStatus.irq_late_over_period;
    }
    gTimingProfileStatus.elapsed_low = (uint32_t)(elapsed - warmup);
    gTimingProfileStatus.elapsed_high = (uint32_t)((elapsed - warmup) >> 32);
  }
}
bool TimingProfileSensorSample(void) {
  if (gTimingProfileStatus.state != 1U || !warmed) {
    return false;
  }
  ++sensor_sample_counter;
  return (sensor_sample_counter & 63U) == 0U;
}
uint32_t TimingProfileBegin(uint32_t stream) {
  const uint32_t now = DWT->CYCCNT;
  if (stream == 0U) {
    if (gTimingProfileStatus.state == 1U && warmed && control_previous) {
      Record(&gTimingProfileStatus.control_interval, now - control_previous);
    }
    control_previous = now;
  }
  return now;
}
void TimingProfileEnd(uint32_t stream, uint32_t begin) {
  if (gTimingProfileStatus.state != 1U || !warmed) {
    return;
  }
  volatile TimingStats* stats =
      stream == 0U   ? &gTimingProfileStatus.control_work
      : stream == 1U ? &gTimingProfileStatus.sensor_work
      : stream == 2U ? &gTimingProfileStatus.background_work
      : stream == 3U ? &gTimingProfileStatus.device_work
      : stream == 4U ? &gTimingProfileStatus.optical_work
                     : &gTimingProfileStatus.publish_work;
  Record(stats, DWT->CYCCNT - begin);
}
void TimingProfileStacks(uint32_t control, uint32_t sensor,
                         uint32_t background) {
  // Only backgroundTask finalizes: all higher-priority task writers have
  // finished after TIM16 stopped, including a preempted stats update.
  if (gTimingProfileStatus.state == 3U) {
#if HUIYA_TIMING_MOTOR
    TimingStackSample();
#endif
    __DMB();
    gTimingProfileStatus.state = 2;
    return;
  }
  if (gTimingProfileStatus.state != 1U) {
    return;
  }
  gTimingProfileStatus.control_stack_words = control;
  gTimingProfileStatus.sensor_stack_words = sensor;
  gTimingProfileStatus.background_stack_words = background;
}

#ifndef HUIYA_TIMING_INJECTED
#define HUIYA_TIMING_INJECTED 0
#endif
volatile uint32_t gTimingAdcMetrics[32];
#if HUIYA_TIMING_INJECTED
static bool TimingAdcOutputsDisabled(void) {
  return (DRV_DRVOFF_GPIO_Port->ODR & DRV_DRVOFF_Pin) != 0U &&
         (DRV_INL_EN_GPIO_Port->ODR & DRV_INL_EN_Pin) == 0U &&
         TIM1->CCER == 0U && TIM8->CCER == 0U &&
         !(TIM1->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE)) &&
         !(TIM8->BDTR & (TIM_BDTR_MOE | TIM_BDTR_AOE));
}
static void TimingAdcFail(void) {
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  LL_ADC_DisableIT_JEOS(ADC1);
  LL_ADC_DisableIT_JEOS(ADC2);
  ++gTimingAdcMetrics[8];
  gTimingAdcMetrics[0] = 3;
  Error_Handler();
}
#endif
void TimingProfileAdcStart(void) {
#if HUIYA_TIMING_INJECTED
  if (gTimingAdcMetrics[0] != 0U || gTimingProfileStatus.state != 1U) {
    return;
  }
  if (!TimingAdcOutputsDisabled() || SystemCoreClock != 280000000U ||
      !LL_ADC_IsActiveFlag_ADRDY(ADC1) || !LL_ADC_IsActiveFlag_ADRDY(ADC2) ||
      !LL_ADC_IsEnabled(ADC1) || !LL_ADC_IsEnabled(ADC2) ||
      LL_ADC_REG_IsConversionOngoing(ADC1) ||
      LL_ADC_REG_IsConversionOngoing(ADC2) ||
      LL_ADC_INJ_IsConversionOngoing(ADC1) ||
      LL_ADC_INJ_IsConversionOngoing(ADC2) || TIM1->PSC != 0U ||
      TIM8->PSC != 0U || TIM1->ARR != 7000U || TIM8->ARR != 7000U ||
      TIM1->RCR != 1U || TIM8->RCR != 1U ||
      (TIM1->CR1 & TIM_CR1_CMS) != LL_TIM_COUNTERMODE_CENTER_DOWN ||
      (TIM8->CR1 & TIM_CR1_CMS) != LL_TIM_COUNTERMODE_CENTER_DOWN ||
      TIM1->CCR4 != 5600U || TIM8->CCR4 != 5600U ||
      TIM1->CCR5 != kPwmTriggerCompare || TIM8->CCR5 != kPwmTriggerCompare ||
      LL_TIM_OC_GetMode(TIM1, LL_TIM_CHANNEL_CH5) != LL_TIM_OCMODE_PWM2 ||
      LL_TIM_OC_GetMode(TIM8, LL_TIM_CHANNEL_CH5) != LL_TIM_OCMODE_PWM2 ||
      (TIM1->CR2 & TIM_CR2_MMS2) != LL_TIM_TRGO2_OC5 ||
      (TIM8->CR2 & TIM_CR2_MMS2) != LL_TIM_TRGO2_OC5) {
    TimingAdcFail();
    return;
  }
  memset((void*)gTimingAdcMetrics, 0, sizeof(gTimingAdcMetrics));
#if HUIYA_TIMING_MOTOR
  if (!MotorProbeInit()) {
    TimingAdcFail();
    return;
  }
#endif
  gTimingAdcMetrics[20] = 20000;
  gTimingAdcMetrics[21] = HAL_RCCEx_GetPeriphCLKFreq(RCC_PERIPHCLK_ADC);
  gTimingAdcMetrics[22] = ADC12_COMMON->CCR;
  gTimingAdcMetrics[23] = SystemCoreClock;
  // Prepare the existing internal OC4REF routes, with every external output
  // still disabled. No CCER, MOE, AOE or actuator GPIO is written here.
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  TIM1->DIER = 0;
  TIM8->DIER = 0;
  TIM1->CNT = 0;
  TIM8->CNT = 0;
  TIM1->EGR = TIM_EGR_UG;
  TIM8->EGR = TIM_EGR_UG;
  TIM1->SR = 0;
  TIM8->SR = 0;
  // Counter initialization must precede ADC arming: UG must not inject an
  // uncounted first conversion. Debug halts freeze these stress producers.
  DBGMCU->APB2FZ1 |= DBGMCU_APB2FZ1_DBG_TIM1 | DBGMCU_APB2FZ1_DBG_TIM8;
  LL_ADC_ClearFlag_JEOC(ADC1);
  LL_ADC_ClearFlag_JEOS(ADC1);
  LL_ADC_ClearFlag_JQOVF(ADC1);
  LL_ADC_ClearFlag_JEOC(ADC2);
  LL_ADC_ClearFlag_JEOS(ADC2);
  LL_ADC_ClearFlag_JQOVF(ADC2);
  NVIC_ClearPendingIRQ(ADC_IRQn);
#if HUIYA_TRACE_ENABLED
  TRACE_BOARD_FAST_START();
  NVIC_EnableIRQ(ADC_IRQn);
#endif
  LL_ADC_EnableIT_JEOS(ADC1);
  LL_ADC_EnableIT_JEOS(ADC2);
  LL_ADC_INJ_StartConversion(ADC1);
  LL_ADC_INJ_StartConversion(ADC2);
  gTimingAdcMetrics[24] = DWT->CYCCNT;
  gTimingAdcMetrics[28] = (uint32_t)elapsed;
  gTimingAdcMetrics[29] = (uint32_t)(elapsed >> 32);
  gTimingAdcMetrics[0] = 1;
  __DSB();
  TIM1->CR1 |= TIM_CR1_CEN;
  TIM8->CR1 |= TIM_CR1_CEN;
#endif
}
void TimingProfileAdcStop(void) {
#if HUIYA_TIMING_INJECTED
  if (gTimingAdcMetrics[0] != 1U) {
    return;
  }
  TIM1->CR1 &= ~TIM_CR1_CEN;
  TIM8->CR1 &= ~TIM_CR1_CEN;
  LL_ADC_DisableIT_JEOS(ADC1);
  LL_ADC_DisableIT_JEOS(ADC2);
  if (LL_ADC_INJ_IsConversionOngoing(ADC1)) {
    LL_ADC_INJ_StopConversion(ADC1);
  }
  if (LL_ADC_INJ_IsConversionOngoing(ADC2)) {
    LL_ADC_INJ_StopConversion(ADC2);
  }
#if HUIYA_TRACE_ENABLED
  NVIC_DisableIRQ(ADC_IRQn);
  __DSB();
  TRACE_BOARD_FAST_STOP();
#endif
  gTimingAdcMetrics[25] = DWT->CYCCNT;
  gTimingAdcMetrics[30] = (uint32_t)elapsed;
  gTimingAdcMetrics[31] = (uint32_t)(elapsed >> 32);
  __DSB();
  gTimingAdcMetrics[0] = 2;
#if HUIYA_TIMING_MOTOR
  MotorProbeStop();
#endif
#endif
}
void TimingProfileAdcIrq(void) {
#if HUIYA_TIMING_INJECTED
  TRACE_BOARD_FAST_POLL(HAL_GetTick());
  const uint32_t begin = DWT->CYCCNT;
  if (!TimingAdcOutputsDisabled()) {
    TimingAdcFail();
    return;
  }
  ++gTimingAdcMetrics[3];
#if HUIYA_TIMING_MOTOR
  // Perform the deadline-bound update before diagnostic bookkeeping. The
  // register snapshots below still complete before this IRQ returns.
  const uint32_t ready_left =
      gTimingAdcMetrics[1] + (LL_ADC_IsActiveFlag_JEOS(ADC1) ? 1U : 0U);
  const uint32_t ready_right =
      gTimingAdcMetrics[2] + (LL_ADC_IsActiveFlag_JEOS(ADC2) ? 1U : 0U);
  if (ready_left == ready_right && ready_left != motor_paired) {
    motor_paired = ready_left;
    if (!MotorProbeStep((uint64_t)motor_paired * 50U)) {
      TRACE_TIMING_FAST(true);
      TimingAdcFail();
      return;
    }
  }
#endif
  ADC_TypeDef* const converters[2] = {ADC1, ADC2};
  for (unsigned i = 0; i < 2; ++i) {
    ADC_TypeDef* const converter = converters[i];
    // Preserve Regular OVR for its sensor owner; clearing it here could
    // incorrectly publish an optical scan after lost Regular conversions.
    if (LL_ADC_IsActiveFlag_OVR(converter)) {
      ++gTimingAdcMetrics[4 + i];
    }
    if (LL_ADC_IsActiveFlag_JQOVF(converter)) {
      ++gTimingAdcMetrics[6 + i];
      LL_ADC_ClearFlag_JQOVF(converter);
    }
    if (!LL_ADC_IsActiveFlag_JEOS(converter)) {
      continue;
    }
    const uint32_t now = DWT->CYCCNT;
    const uint32_t previous_jeos = gTimingAdcMetrics[26 + i];
    if (previous_jeos) {
      const uint32_t interval = now - previous_jeos;
      const unsigned at = 16 + 2 * i;
      if (!gTimingAdcMetrics[at] || interval < gTimingAdcMetrics[at]) {
        gTimingAdcMetrics[at] = interval;
      }
      if (interval > gTimingAdcMetrics[at + 1]) {
        gTimingAdcMetrics[at + 1] = interval;
      }
    }
    gTimingAdcMetrics[26 + i] = now;
    gTimingAdcMetrics[10 + 3 * i] = converter->JDR1;
    gTimingAdcMetrics[11 + 3 * i] = converter->JDR2;
    gTimingAdcMetrics[12 + 3 * i] = converter->JDR3;
    LL_ADC_ClearFlag_JEOC(converter);
    LL_ADC_ClearFlag_JEOS(converter);
    ++gTimingAdcMetrics[1 + i];
  }
#if HUIYA_TIMING_MOTOR
  if (gTimingAdcMetrics[1] == gTimingAdcMetrics[2] &&
      gTimingAdcMetrics[1] != motor_paired) {
    motor_paired = gTimingAdcMetrics[1];
    if (!MotorProbeStep((uint64_t)motor_paired * 50U)) {
      TRACE_TIMING_FAST(true);
      TimingAdcFail();
      return;
    }
  }
#endif
  const uint32_t work = DWT->CYCCNT - begin;
  if (work > gTimingAdcMetrics[9]) {
    gTimingAdcMetrics[9] = work;
  }
#if HUIYA_TIMING_MOTOR
  TRACE_TIMING_FAST(false);
#endif
#endif
}
