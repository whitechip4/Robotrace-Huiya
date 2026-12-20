#ifndef HUIYA_TIMING_PROFILE_H_
#define HUIYA_TIMING_PROFILE_H_
#include <stdbool.h>
#include <stdint.h>
// All words are uint32, no padding. Read after state=2 and halt, or each
// stream with equal even sequence before/after. Cycles use SystemCoreClock.
typedef struct {
  uint32_t sequence, count, min, max, sum_low, sum_high, last;
} TimingStats;
typedef struct {
  uint32_t magic, version, state, core_hz, period_cycles, elapsed_low,
      elapsed_high, foc_active_steps, foc_failures, irq_missed_periods,
      irq_late_over_period, control_stack_words, sensor_stack_words,
      background_stack_words;
  TimingStats foc, irq_interval, irq_entry_lateness, control_interval,
      control_work, sensor_work, background_work, device_work, optical_work,
      publish_work;
} TimingProfileStatus;
extern volatile TimingProfileStatus gTimingProfileStatus;
extern volatile uint32_t gTimingAcquisition[16];
// Profile-only 1 ms portable control workload; all actuator outputs discarded.
// Metrics: steps, failures, consumed-output checksum, saturated velocity steps.
extern volatile uint32_t gTimingControlMetrics[4];
// Background releases completed, >=10 ms deadlines missed, max response ticks.
extern volatile uint32_t gTimingBackgroundMetrics[3];
void TimingProfileBackgroundDone(uint32_t response_ticks);
// Profile-only injected ADC contention metrics (32 uint32 words):
// 0 state (0 disabled/not started,1 running,2 trigger stopped,3 safety
// failure), 1/2 JEOS ADC1/2,3 IRQ entries,4/5 observed Regular OVR,6/7 JQOVF,
// 8 safety failures,9 max IRQ cycles,10..15 last JDR1..3 ADC1 then ADC2,
// 16/17 ADC1 min/max JEOS spacing cycles,18/19 ADC2 min/max,
// 20 expected per-ADC Hz,21 ADC kernel Hz before CCR prescale,
// 22 raw ADC common CCR,23 core Hz,24 start CYCCNT,25 stop CYCCNT,
// 26/27 last ADC1/2 JEOS CYCCNT,28/29 profile elapsed cycles at start low/high,
// 30/31 elapsed cycles at stop low/high (50 us resolution).
extern volatile uint32_t gTimingAdcMetrics[32];
// Call Start only after SensorBoardPollInit completes, before first scan.
// Idempotent. All code is inert unless HUIYA_TIMING_INJECTED=1.
void TimingProfileAdcStart(void);
void TimingProfileAdcStop(void);
void TimingProfileAdcIrq(void);
void TimingProfileControlInit(void);
void TimingProfileControlStep(void);
void TimingProfileStart(void);
// Lean sensor work is measured on one of every 64 service invocations.
// Unsampled calls must bypass Begin/End entirely.
bool TimingProfileSensorSample(void);
uint32_t TimingProfileBegin(uint32_t stream);
void TimingProfileEnd(uint32_t stream, uint32_t begin);
void TimingProfileStacks(uint32_t control, uint32_t sensor,
                         uint32_t background);
#endif
