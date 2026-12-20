#ifndef HUIYA_CORE_INC_TIMING_PROBE_H_
#define HUIYA_CORE_INC_TIMING_PROBE_H_

#include <stdbool.h>
#include <stdint.h>

/* Record-only timing counts for the acquisition-to-control audit.
   Nothing reads them to decide anything: no stop, refusal, threshold branch
   or latch. Writers only count, compare and assign;
   UART STATUS TIMING prints them.

   Every count has two copies: since power-on (boot) and the run's window,
   from an arm (TimingWindowBegin) to that run's Off (TimingWindowEnd). Each
   block has exactly one writer, which clears its own window block the first
   time it writes in a new window. A reader may see one block a step older
   than another, or a block mid-update: the values are records, not checks. */

enum {
  kTimingWriterImu = 0,  // SPI3 and TIM12 interrupts (priority 7).
  kTimingWriterSensor,   // sensorTask.
  kTimingWriterControl,  // controlTask.
  kTimingWriterDoctor,   // doctorTask.
  kTimingWriters
};

// Upper edges of the bins; the last bin takes everything above.
enum {
  // Gaps between new IMU samples by read period (500 us): 1, 2, 3, more.
  kTimingImuGapEdge0Us = 750,
  kTimingImuGapEdge1Us = 1250,
  kTimingImuGapEdge2Us = 1750,
  // The IMU sample's age at use (from its receipt).
  kTimingImuAgeEdge0Us = 600,
  kTimingImuAgeEdge1Us = 1100,
  kTimingImuAgeEdge2Us = 2000,
  // Sensor wakes counted as late: record only.
  kTimingWakeLateUs = 100
};

typedef struct {
  uint32_t not_ready_twice;   // Not-ready runs that reached 2 frames in a row.
  uint32_t not_ready_thrice;  // Not-ready runs that reached 3 frames.
  uint32_t gap[4];            // Gaps between new samples, by the edges above.
  uint32_t gap_max_us;
} TimingImuCounts;

typedef struct {
  uint32_t wakes;             // Passes a wake interrupt started.
  uint32_t wake_max_us;       // The pass's first wake interrupt -> its start.
  uint32_t wake_late;         // Of them, over kTimingWakeLateUs.
  uint32_t spi3_locks;        // Driver IC sequences that took SPI3.
  uint32_t spi3_hold_max_us;  // Take -> return done (IMU's next new sample).
} TimingSensorCounts;

typedef struct {
  uint32_t periods;     // Run periods with a ready IMU sample.
  uint32_t imu_age[4];  // Its age at use, by the edges above.
  uint32_t imu_age_max_us;
  uint32_t wheel_age_max_us;  // The wheels' sample at use (every period).
} TimingControlCounts;

typedef struct {
  uint32_t battery_judged;  // Supervisor steps of a run with a bus voltage.
  uint32_t battery_age_max_us;
} TimingDoctorCounts;

typedef struct {
  TimingImuCounts imu;
  TimingSensorCounts sensor;
  TimingControlCounts control;
  TimingDoctorCounts doctor;
} TimingCounts;

typedef struct {
  TimingCounts boot, window;
  uint32_t generation;  // Bumped by each TimingWindowBegin.
  uint32_t open;        // 1 from TimingWindowBegin to TimingWindowEnd.
  uint32_t seen[kTimingWriters];  // The window each writer's block holds.
} TimingProbe;

extern volatile TimingProbe gTimingProbe;

// controlTask: a run's arm opens a new window; its Off closes it.
void TimingWindowBegin(void);
void TimingWindowEnd(void);
// Any task: a copy of the boot counts or of the current window's (a block
// whose writer has not written in this window reads as zero), and the
// window's generation (0: no run armed since power-on).
void TimingRead(bool window, TimingCounts* output, uint32_t* generation);
// TimingRead keeps a window block only if the block was the current window's
// both before and after the copy (a first write in between could leave the
// last window's values under the new generation).
bool TimingBlockKept(uint32_t seen_before, uint32_t seen_after,
                     uint32_t current);

// IMU interrupts: the length of the not-ready run so far (1, 2, 3, ...), and
// each gap between new samples.
void TimingImuNotReady(uint32_t run);
void TimingImuGap(uint32_t gap_us);
// sensorTask: a pass's wake delay, and one SPI3 hold by the driver IC.
// The delay includes the rest of the previous pass when the wake came during
// it (a long pass shows as a late wake).
void TimingSensorWake(uint32_t delay_us);
// The wake delay in us from the pass start and the wake's stamp. A stamp
// taken after the start (an interrupt between the two reads) is 0, not a
// wrapped ~15 s.
uint32_t TimingWakeDelayUs(uint32_t started_cycles, uint32_t stamp_cycles,
                           uint32_t cycles_per_us);
void TimingSpi3Hold(uint32_t hold_us);
// controlTask, every run period: the IMU sample's age (only when it is
// ready) and the wheels' age.
void TimingControlAges(bool imu_ready, uint32_t imu_age_us,
                       uint32_t wheel_age_us);
// doctorTask: the run's bus voltage age at the supervisor.
void TimingDoctorBattery(uint32_t age_us);

#endif  // HUIYA_CORE_INC_TIMING_PROBE_H_
