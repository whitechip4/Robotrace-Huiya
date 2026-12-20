#ifndef HUIYA_CORE_INC_MOTOR_PROBE_H_
#define HUIYA_CORE_INC_MOTOR_PROBE_H_
#include <stdbool.h>
#include <stdint.h>

// Profile-only, single ADC IRQ owner. Init/Stop with the ADC producer stopped.
// Call Step exactly once per coherent ADC1+ADC2 injected sequence, supplying
// monotonically increasing fixture microseconds (pair_count*50). Actual wall
// timing is recorded separately using DWT. No calibration success implied.
bool MotorProbeInit(void);
bool MotorProbeStep(uint64_t now_us);
void MotorProbeStop(void);

// Fixed SWD words: 0 state(0 idle,1 running,2 stopped,3 failed), 1 synthetic
// tag=0x53594E54, 2 completed pairs, 3 failures, 4 safety failures, 5 max total
// cycles, 6 last total cycles, 7 deadline overruns, 8 period cycles, 9 core Hz,
// 10..15 raw ADC1/2 JDR1..3, 16/17 raw TIM3/4 CNT, 18 raw GPIOD IDR,
// 19/20 Hall L/R, 21 REAL calibration-valid mask (always zero),
// 22/23 synthetic MotorSample validity masks(current/angle/delta/Hall
// bits0..3), 24..29 written CCR1..3 TIM1/8, 30/31 FOC fault codes, 32/33 last
// TIM1/8 CNT before write, 34/35 CR1 before write, 36/37 synthetic encoder
// counts, 38 last generation, 39 max DWT pair gap us, 40 DWT gap violations
// (>period cycles), 41/42 last fixture now_us low/high, 43/44 conversion+FOC
// cycles each side, 45 max both calculations cycles, 46 failed chain side mask,
// 47 last DWT pair gap cycles (DWT wrap handled for gaps below one full wrap).
// 48/49 last entry phase TIM1/8 (DIR?2*ARR-CNT:CNT), 50/51 finish phase
// after BOTH bridges' CCR writes and DSB, 52/53 min entry margin ticks,
// 54/55 min finish margin ticks (zero if late), 56/57 next-CNT0 late counts,
// 58/59 max entry phase, 60/61 saturation counts, 62 unexpected up-half entry
// count, 63 unstable/stopped phase snapshot count. Minima start UINT32_MAX.
// Deadline assumes timer clocks=core=280MHz, PSC0 ARR7000 RCR1; parent must
// EGR UG then start at CNT0 so repetition update occurs next CNT0, not ARR.
// 64/65 first late generation, 66/67 min margin after first pair,
// 68/69 late count after first pair, 70 max cycles after first pair,
// 71 first-pair cycles. The first pair is reported, never hidden from totals.
// 72/73 max MotorSampleStep cycles L/R, 74/75 max FocStep cycles L/R,
// 76/77 last MotorSampleStep cycles L/R, 78/79 last FocStep cycles L/R.
// Stage spans bracket only the calls, excluding input construction. Their
// metric stores occur after CCR writes and deadline snapshots. DWT reads still
// add profiling overhead to the measured pipeline; spans include preemption.
extern volatile uint32_t gMotorProbeMetrics[80];
#endif
