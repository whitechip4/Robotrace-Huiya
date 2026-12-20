#ifndef HUIYA_PWM_WINDOW_H_
#define HUIYA_PWM_WINDOW_H_

// PWM and current-sampling timing of both motor bridges, shared by motor_board, diag_board,
// the timing profile and the FOC timeline. Timer ticks are 280 MHz. One
// center-aligned PWM cycle (ARR 7000, RCR 1) is 14000 ticks; its phase counts
// the up-count from 0 to 7000 and the down-count from 7000 to 14000. A phase
// with compare C (PWM1) has its low-side FET on during [C, 14000 - C], and the
// three currents are sampled inside that window of every phase.

#include <stdbool.h>
#include <stdint.h>

// Trigger-phase sweep: a measurement-only tuning
// image built with TRIGGER_SHIFT / RUN_MAX_COMPARE (toolchain/tuning.mk)
// moves the trigger later by the shift and may lower the run's highest
// compare so that the back guard still holds. Every other image keeps the
// production values below; the window asserts check either set.
#ifndef HUIYA_TRIGGER_SHIFT_TICKS
#define HUIYA_TRIGGER_SHIFT_TICKS 0
#endif
#ifndef HUIYA_RUN_MAX_COMPARE
#define HUIYA_RUN_MAX_COMPARE 5320
#endif
#define HUIYA_TRIGGER_SWEEP \
  (HUIYA_TRIGGER_SHIFT_TICKS != 0 || HUIYA_RUN_MAX_COMPARE != 5320)
#if HUIYA_TRIGGER_SWEEP
#if !defined(HUIYA_TUNING_ENABLED) || !HUIYA_TUNING_ENABLED
#error "The trigger sweep is a tuning-image measurement only"
#endif
// Alone: no trace, diagnostics or timing profile in the same image.
#if (defined(HUIYA_TRACE_ENABLED) && HUIYA_TRACE_ENABLED) || \
    defined(HUIYA_DIAGNOSTICS) || defined(HUIYA_TIMING_PROFILE)
#error "The trigger sweep excludes trace, diagnostics and the timing profile"
#endif
// Later only, and at most 2.5 us so the preload deadline keeps 20 us; the
// run never goes above the production 0.76.
#if HUIYA_TRIGGER_SHIFT_TICKS < 0 || HUIYA_TRIGGER_SHIFT_TICKS > 700 || \
    HUIYA_RUN_MAX_COMPARE > 5320
#error "Trigger shift 0..700 ticks, run maximum compare at most 5320"
#endif
#define HUIYA_PWM_STRING2(x) #x
#define HUIYA_PWM_STRING(x) HUIYA_PWM_STRING2(x)
// Identifies the image in UART INFO (capability token) and on the OLED.
#define PWM_SWEEP_CAPABILITY                          \
  "trig" HUIYA_PWM_STRING(HUIYA_TRIGGER_SHIFT_TICKS) "_max" \
      HUIYA_PWM_STRING(HUIYA_RUN_MAX_COMPARE)
#define PWM_SWEEP_LABEL "S+" HUIYA_PWM_STRING(HUIYA_TRIGGER_SHIFT_TICKS)
#endif

enum {
  kPwmTicksPerUs = 280U,
  kPwmCycleTicks = 14000U,
  kPwmPeriodTicks = 7000U,  // ARR: compare = duty * 7000
  // Later trigger of a sweep image (0 in production).
  kPwmTriggerShiftTicks = HUIYA_TRIGGER_SHIFT_TICKS,
  // TIM1/TIM8 CCR5 in PWM2: OC5REF rises at 6580 on the up-count and falls at
  // 6580 on the down-count. The injected trigger is the falling edge, so the
  // reference starts low after UG and the rising edge converts nothing. A
  // lower CCR5 falls later on the down-count.
  kPwmTriggerCompare = 6580U - HUIYA_TRIGGER_SHIFT_TICKS,
  kPwmTriggerPhase = kPwmCycleTicks - kPwmTriggerCompare,  // 7420, 26.50 us
  // Worst injected trigger latency: 3.5 ADC cycles at 25 MHz, 0.14 us.
  kPwmTriggerLatencyTicks = 40U,
  // Three ranks of 16.5 sampling + 6.5 conversion cycles at 25 MHz: 2.76 us.
  kPwmConversionTicks = 773U,
  // From the last low-side turn-on to the first sample: DRV8316C propagation
  // delay (at most 4.55 us at SLEW 25 V/us) plus CSA settling (typ. 1 us).
  kPwmFrontGuardTicks = 7U * kPwmTicksPerUs,
  // From the end of the conversion to the first low-side turn-off.
  kPwmBackGuardTicks = kPwmTicksPerUs,
  // Highest phase compare of the run path (FocRun): duty 0.76 in production.
  kPwmRunMaxCompare = HUIYA_RUN_MAX_COMPARE,
  // The bench path (MotorBench: offsets, calibration, open-loop inspection)
  // keeps duty 0.50. The diagnostic image has its own limits (diag_board.c).
  kPwmBenchMaxCompare = 3500U,
  // A JEOS sooner than one conversion after the trigger is not this trigger's.
  kPwmAgeFloorTicks = kPwmConversionTicks - 50U,
  // The next compares must be loaded 1 us before the update at 14000 ticks;
  // counted from the trigger like the interrupt's age.
  kPwmPreloadDeadlineTicks =
      kPwmCycleTicks - kPwmTriggerPhase - kPwmTicksPerUs,  // 6300, 22.50 us
};
// The trigger is on the down-count, after the window center.
_Static_assert(kPwmTriggerCompare < kPwmPeriodTicks, "CCR5 below ARR");
// Front: the first sample comes after the latest low-side turn-on and guard.
_Static_assert(kPwmRunMaxCompare + kPwmFrontGuardTicks <= kPwmTriggerPhase,
               "front guard");
// Back: the last sample ends before the earliest low-side turn-off. This one
// bounds a sweep: run maximum compare at most 5487 - shift.
_Static_assert(kPwmTriggerPhase + kPwmTriggerLatencyTicks + kPwmConversionTicks +
                       kPwmBackGuardTicks <=
                   kPwmCycleTicks - kPwmRunMaxCompare,
               "back guard");
_Static_assert(kPwmBenchMaxCompare <= kPwmRunMaxCompare, "bench inside run");
// The interrupt (worst age + exit 11.4 us measured) keeps 20 us.
_Static_assert(kPwmPreloadDeadlineTicks >= 20U * kPwmTicksPerUs,
               "preload deadline");
// Run duty limit passed to FocRun; FocRun truncates duty * 7000 to a compare.
#define PWM_RUN_MAX_DUTY ((float)kPwmRunMaxCompare / (float)kPwmPeriodTicks)
#define PWM_BENCH_MAX_DUTY ((float)kPwmBenchMaxCompare / (float)kPwmPeriodTicks)

// Two-phase mode: a run started with the RAM-only
// setting pwm.two_phase = 1 may raise its highest phase to
// kPwmRunTwoPhaseMaxCompare (duty 0.834). The phase above the window is not
// used; FocRun computes it as minus the sum of the two measured ones. The
// default (0) keeps kPwmRunMaxCompare and three measured phases as before.
// A sweep image keeps its own ceiling in both modes.
#if HUIYA_TRIGGER_SWEEP
#define HUIYA_RUN_TWO_PHASE_COMPARE HUIYA_RUN_MAX_COMPARE
#else
#define HUIYA_RUN_TWO_PHASE_COMPARE 5840
#endif
enum {
  // The highest compare whose phase is sampled inside its low-side window:
  // front guard T - F = 5460 and back guard 14000 - T - L - W - B = 5487.
  kPwmWindowFrontLimit = kPwmTriggerPhase - kPwmFrontGuardTicks,
  kPwmWindowBackLimit = kPwmCycleTicks - kPwmTriggerPhase -
                        kPwmTriggerLatencyTicks - kPwmConversionTicks -
                        kPwmBackGuardTicks,
  kPwmWindowMaxCompare = kPwmWindowFrontLimit < kPwmWindowBackLimit
                             ? kPwmWindowFrontLimit
                             : kPwmWindowBackLimit,
  // The run's lowest non-zero compare (duty 0.02; zero only in the offsets).
  kPwmRunMinCompare = 140U,
  kPwmRunTwoPhaseMaxCompare = HUIYA_RUN_TWO_PHASE_COMPARE,
  // PwmRunMeasured: every phase measured, or none usable.
  kPwmAllMeasured = 0U,
  kPwmNotMeasured = 0xFFU,
};
_Static_assert((uint32_t)kPwmRunMaxCompare <= (uint32_t)kPwmWindowMaxCompare,
               "run inside window");
_Static_assert((uint32_t)kPwmRunTwoPhaseMaxCompare >=
                       (uint32_t)kPwmRunMaxCompare &&
                   (uint32_t)kPwmRunTwoPhaseMaxCompare <
                       (uint32_t)kPwmPeriodTicks,
               "two-phase ceiling");
// FocCore's voltage circle of radius (D - d) / sqrt(3), centered between the
// highest and lowest phase and clamped to [d, D], puts the middle phase at
// most d + (1/2 + sqrt(3)/4)(D - d), k = 0.9330127 (rounded up here). At the
// two-phase ceiling it stays inside the window, so two phases are always
// measured: 140 + 0.933013 x 5700 = 5458.2 <= 5460.
_Static_assert((unsigned long long)kPwmRunMinCompare * 1000000ULL +
                       933013ULL *
                           (unsigned long long)(kPwmRunTwoPhaseMaxCompare -
                                                kPwmRunMinCompare) <=
                   (unsigned long long)kPwmWindowMaxCompare * 1000000ULL,
               "two-phase middle phase inside the window");
#define PWM_RUN_TWO_PHASE_MAX_DUTY \
  ((float)kPwmRunTwoPhaseMaxCompare / (float)kPwmPeriodTicks)

// The phases of one conversion that are inside their window, from the
// compares active while it converted: kPwmAllMeasured, 1 + the index of the
// one phase above the window (two-phase mode only, with that phase at most
// kPwmRunTwoPhaseMaxCompare), or kPwmNotMeasured. With two_phase false it
// is kPwmNotMeasured exactly when the front or back guard fails.
static inline uint8_t PwmRunMeasured(const uint32_t compare[3],
                                     bool two_phase) {
  unsigned high = 0U;
  for (unsigned p = 1U; p < 3U; ++p) {
    if (compare[p] > compare[high]) {
      high = p;
    }
  }
  if (compare[high] <= (uint32_t)kPwmWindowMaxCompare) {
    return kPwmAllMeasured;
  }
  if (!two_phase || compare[high] > (uint32_t)kPwmRunTwoPhaseMaxCompare) {
    return kPwmNotMeasured;
  }
  for (unsigned p = 0U; p < 3U; ++p) {
    if (p != high && compare[p] > (uint32_t)kPwmWindowMaxCompare) {
      return kPwmNotMeasured;
    }
  }
  return (uint8_t)(1U + high);
}

#endif  // HUIYA_PWM_WINDOW_H_
