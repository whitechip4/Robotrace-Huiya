/* The sensor task's hand-over of its inputs to a run's 1 ms control step,
   in
   both images: the tuning run ("T:Line") and the runs of the normal image
   read the same mailboxes. Portable: no hardware, RTOS or clock; times are
   raw DWT cycle stamps the caller supplies.

   Single core. The sensor task is the only writer of each mailbox; the
   control task has the higher priority, never waits, and reads each mailbox
   once per step: a read that finds a write in progress (an odd sequence)
   returns false and the caller keeps its previous copy, whose stamp then
   ages out by itself. */
#ifndef HUIYA_CORE_INC_RUN_INPUT_BOARD_H_
#define HUIYA_CORE_INC_RUN_INPUT_BOARD_H_
#include <stdbool.h>
#include <stdint.h>

#include "device.h"
#include "line_cal.h"

/* The optics demand of a run, whatever its kind: while a session is open the pairs come every 1 ms. The
   run's owner opens a session when it arms a run that reads the pairs and
   ends it when the run ends; the sensor task reads it every pass. */
// Background task, at the arm: a new session, never 0.
uint32_t RunInputOpticsBegin(void);
// The run's owner, when the run ends: closes the session if still open.
void RunInputOpticsEnd(uint32_t session);
// Sensor task: the open session, 0 for none.
uint32_t RunInputOpticsSession(void);
// Sensor task, every pass: a run wants the 1 ms pairs.
bool RunInputFastOptics(void);

/* The latest IMU sample, published at each new gyro generation or change of
   readiness. gyro_rad_s is bias corrected; ready means the gyro is bias
   calibrated and the driver is healthy; freshness is the reader's decision.
   generation is the gyro's. accel_m_s2 is the
   accelerometer's latest raw specific force, which updates on its own:
   accel_generation and accel_cycles are its own, so a
   reader tells a held value from a new one and its skew from the gyro.
   gyro_cycles and accel_cycles are the raw DWT counts of each sample's
   receipt (RunInputCaptureCycles); the tuning run and the first and
   second runs age the yaw rate from gyro_cycles.
   stamp_cycles is the count of the publish. accel_valid is false for an
   accelerometer sample not valid or with no usable receipt time. */
typedef struct {
  uint32_t generation, stamp_cycles, gyro_cycles;
  uint32_t accel_generation, accel_cycles;
  float gyro_rad_s[3];
  float accel_m_s2[3];
  float stationary_gravity_m_s2[3];  // Sensor frame; valid when ready.
  bool ready, accel_valid;
  // Not ready only because the IMU stopped sending samples (every read worked,
  // STATUS said "not ready"), or a healthy driver whose last receipt is over
  // 1 s old (back to Ready after a restart, no new sample yet), with the gyro
  // calibrated and seen before. A run may keep its bounded wheel-speed brake
  // on this; a communication or setting fault leaves it false.
  bool no_sample;
} RunInputImu;
// Sensor task: prepare the bias-corrected latest receipt even when the
// device view's stricter freshness flag has expired. Never changes its time.
void RunInputImuPrepare(const DeviceSnapshot* device,
                        const GyroCal* calibration, uint32_t now_cycles,
                        uint64_t now_us, uint32_t cycles_per_us,
                        RunInputImu* sample);
// Sensor task only, as the single writer.
void RunInputImuPublish(const RunInputImu* sample);

// 's 5 ms: a gyro receipt this old is ImuStale to the motor
// side, and the run's yaw starts moving to wheel speed.
enum { kRunInputImuStaleUs = 5000 };

/* 's hand-over of the IMU yaw to control, one copy for the robot
   (run_board.c) and the Simulator. The weight w of the
   wheel-speed yaw: control gets (1 - w) x the (held) gyro + w x the
   wheel-speed yaw. w rises 0 to 1 over kRunInputImuWeightRampUs of the time
   the sample is kRunInputImuStaleUs or older, and falls at the same rate over
   the time the sample is younger. The interval since the last
   step is cut at the new sample's receipt and at the time each sample turns
   kRunInputImuStaleUs old, and the pieces apply in time order. One exception makes w depend on the step interval: a
   sample replaced before any step saw it kRunInputImuStaleUs old does not
   raise w, so steps several ms apart can miss a stale time that 1 ms steps
   would count. The shown sample time never
   goes back; a new sample whose shown time is not after the last one's moves
   1 us past it, and that period gives no acceleration. Reset with = {0} at each run's start. */
enum { kRunInputImuWeightRampUs = 100000 };
typedef struct {
  float weight;           // w, 0 to 1.
  uint64_t weight_us;     // now_us of the last weight step; 0: none yet.
  uint64_t received_us;   // Receipt time of the last step's sample.
  bool have_sample;       // The last step had a usable sample.
  uint64_t last_gyro_us;  // The last shown time; 0: none yet.
  uint32_t last_generation;
} RunInputImuHandover;
// One period's w. age_us: the sample's receipt age at now_us; UINT64_MAX
// when there is no usable sample. Returns w.
float RunInputImuWeightStep(RunInputImuHandover* state, uint64_t now_us,
                            uint64_t age_us);
// The yaw given to control: the gyro value itself while w = 0, and while
// the wheel-speed yaw is not finite.
float RunInputImuYaw(float weight, float gyro_rad_s, float wheel_yaw_rad_s);
// The shown time of the sample, from the caller's proposed shown_us (never
// after now_us). same_time_moves: a new generation at the same time moves too
// (false while braking on wheel speed, whose time is now). *moved: the time
// was moved, so the period gives no acceleration.
uint64_t RunInputImuShownTime(RunInputImuHandover* state, uint64_t now_us,
                              uint64_t shown_us, uint32_t generation,
                              bool same_time_moves, bool* moved);

/* What the motor side is told about its sensors (values match MotorSensors in
   motor_board.h). optics_ok is the optical sensor's health. Ready: the IMU is
   healthy and its gyro receipt is below 5 ms old. ImuStale:
   only the receipt is too old, or the IMU is faulted or restarting only
   because samples stopped, or, with imu_stall_ok, faulted or restarting after a stall-check
   outage even with failed or hung reads. Lost: anything else, including
   every setting fault and every other communication fault. */
typedef enum {
  kRunInputMotorLost = 0,
  kRunInputMotorReady = 1,
  kRunInputMotorImuStale = 2,
} RunInputMotorSensors;
RunInputMotorSensors RunInputMotorSensorsClassify(bool optics_ok,
                                                  bool imu_stall_ok,
                                                  const DeviceSnapshot* device,
                                                  uint64_t now_us);
static inline RunInputMotorSensors RunInputMotorSensorsStep(
    DeviceRuntime* devices, uint64_t now_us, bool disabled, float wheel_motion,
    bool optics_ok, bool imu_stall_ok) {
  DeviceRuntimeSensorStep(devices, now_us, disabled, wheel_motion,
                          wheel_motion);
  return RunInputMotorSensorsClassify(optics_ok, imu_stall_ok,
                                      &devices->snapshot, now_us);
}
bool RunInputImuRead(RunInputImu* sample);

/* IMU health over a window a run opens: the longest gap between gyro
   receipts the sensor task saw, counting the still-open gap at each of its
   services, so a gap that stops the run is in it too; and the IMU's absolute
   counters with the baseline the run subtracts. Nothing that ended before the
   window's start counts: a gap closed by a receipt before the start, the open
   age at a service that began before it, and the counters up to the last
   service before it. If that service's counters cannot be split at the start
   (a service straddling the start changed them), the baseline is unknown. */
typedef struct {
  uint32_t floating_reads, dropped_reads, imu_restarts, wake_wait_timeouts;
} RunInputImuCounters;
typedef struct {
  uint32_t window;           // RunInputImuStatsBegin's number; 0 none yet.
  uint32_t max_interval_us;  // Since the window's start.
  RunInputImuCounters counters;
  RunInputImuCounters baseline;  // The counters at the window's start.
  bool baseline_valid;
} RunInputImuStats;
// Control: opens a new window starting at the raw DWT count start_cycles and
// returns its number, never 0.
uint32_t RunInputImuStatsBegin(uint32_t start_cycles);
// Sensor task only, at every service: the gyro generation and receipt time it
// holds (generation 0 = none yet), its clock now with the raw DWT count it
// stands for, and the counters.
void RunInputImuStatsUpdate(uint32_t generation, uint64_t received_us,
                            uint64_t now_us, uint32_t now_cycles,
                            uint32_t cycles_per_us,
                            const RunInputImuCounters* counters);
bool RunInputImuStatsRead(RunInputImuStats* stats);
/* The raw DWT count of a receipt time at_us on the sensor task's 64-bit
   microsecond clock, given the count now_cycles that its time now_us stands
   for. False, leaving cycles, for a time in the future or more than
   kRunInputCaptureMaxAgeUs old (a 32-bit count wraps after 15.3 s at
   280 MHz; such a sample is unusable anyway). */
enum { kRunInputCaptureMaxAgeUs = 1000000 };
bool RunInputCaptureCycles(uint32_t now_cycles, uint64_t now_us, uint64_t at_us,
                           uint32_t cycles_per_us, uint32_t* cycles);

/* The latest completed optical pair, all 20 channels: line[0..15], CI, CO,
   GI, GO. stamp_cycles is the raw DWT count of the pair's completion.
   Generation 0 means none: since boot, or since a reset. count advances with
   every publish and reset, so a reader tells a pair published after a given
   moment. */
enum { kRunInputLineChannels = kSensorChannels, kRunInputMarkerFirst = 16 };
typedef struct {
  uint32_t count, generation, stamp_cycles;
  uint16_t off[kRunInputLineChannels], on[kRunInputLineChannels];
} RunInputLinePair;
// Sensor task only, as the single writer.
void RunInputLinePublish(uint32_t generation, const uint16_t* off,
                         const uint16_t* on, uint32_t stamp_cycles);
// Sensor task, at every edge of the optics demand: the pair held so far
// belongs to an earlier demand and is withdrawn.
void RunInputLineReset(void);
// Any task: the count of the latest publish or reset.
uint32_t RunInputLineCount(void);
bool RunInputLineRead(RunInputLinePair* pair);

/* The control task's run clock (us since its start) from DWT cycles: each
   step floors the whole cycle count, its remainder carried, so the clock
   never drifts from the cycles. A moment age_cycles before the latest step
   maps to the floor of that same cycle count: one moment keeps one us in
   every later step, whatever the period's sub-microsecond part. */
typedef struct {
  uint32_t cycles, remainder;
  uint64_t us;
} RunInputClock;
// The clock at cycles (at most one DWT wrap after the previous step).
uint64_t RunInputClockNow(RunInputClock* c, uint32_t cycles,
                          uint32_t cycles_per_us);
// The clock's time age_cycles before its latest step.
uint64_t RunInputClockAgo(const RunInputClock* c, uint64_t age_cycles,
                          uint32_t cycles_per_us);

/* The four dedicated marker channels' last values taken in a run.
   Zero (no reaction) before the first. */
typedef struct {
  float value[4];
} RunInputMarkerHold;

/* The control task's view of the line pairs of one run. Only a
   pair published after the run was armed is taken; a newly published pair
   is aged from its DWT stamp once, at the first step that sees it (then at
   most a step old, so the 32-bit difference cannot have wrapped), and from
   then on by the steps' own periods in whole cycles (64 bits, no wrap): a
   pair kept across DWT wraps (15.3 s at 280 MHz) never looks fresh again.
   age_us is that age in us, saturating. A pair stamped in the future keeps
   age -1. A reset withdraws the pair. */
typedef struct {
  RunInputLinePair pair;
  uint32_t floor;        // Counts at or before this are older than the run.
  uint32_t seen;         // Count of the latest publish or reset taken.
  uint32_t last_cycles;  // The previous step.
  uint64_t age_cycles;   // Of the pair held, exact; 0 if stamped in future.
  int32_t age_us;        // Of the pair held; -1 stamped in the future.
  bool held;
  // The run's dedicated marker values (RunInputMarkerReflection); a start
  // clears them.
  RunInputMarkerHold marker;
} RunInputLineHandover;
// Before the run is armed (the control task then does not read it);
// now_cycles is the DWT count.
void RunInputLineHandoverStart(RunInputLineHandover* h, uint32_t now_cycles);
// Control task, every step of the run from the arm on.
void RunInputLineHandoverStep(RunInputLineHandover* h, uint32_t now_cycles,
                              uint32_t cycles_per_us);
// The capture time of the pair held on the run clock c, stepped at the same
// now_cycles as the hand-over: the same pair gives the same us at every step
// (else RunStep sees one on_id at two times, Disordered). Only
// for a pair held with age_us >= 0.
uint64_t RunInputLineHandoverCapturedUs(const RunInputLineHandover* h,
                                        const RunInputClock* c,
                                        uint32_t cycles_per_us);

/* The four dedicated marker channels of a pair as line strength for
   RunStepInput.marker_reflection (CI, CO, GI, GO): the operator's line
   calibration of those channels (LineCalMarkerStrength, so a black line maps
   them to 1 - reflection as the line channels). cal is the run's own copy,
   taken at the arm.: a line channel at the rail does not
   touch them. on_threshold: the marker's (kRunMarkerConfig.on_threshold);
   a point whose ON alone is at the rail on the white is white with it.
   Any other dedicated point at the rail (not
   one the calibration leaves out) gives the four no value: false, and the four
   are hold's, the last values taken. False with hold's values also for no calibration. hold NULL: zeros
   instead. */
bool RunInputMarkerReflection(const LineCal* cal, bool black_line,
                              float on_threshold, const RunInputLinePair* pair,
                              RunInputMarkerHold* hold, float reflection[4]);

/* The control step's short history of its own wheel distance and yaw rate,
   read at a pair's capture time, as the
   Simulator's adapter keeps it (velocity_sim.c PairMotion): linear between
   steps, clamped to the oldest, and exactly the newest step's values for a
   pair not older than it. */
enum { kRunInputMotionSteps = 16 };
typedef struct {
  struct {
    uint64_t us;
    double distance_m;
    float gyro_rad_s;
  } step[kRunInputMotionSteps];
  unsigned count, next;
} RunInputMotion;
void RunInputMotionReset(RunInputMotion* m);
// Every step, before RunInputMotionAt; a second push at the same time
// replaces the newest step.
void RunInputMotionPush(RunInputMotion* m, uint64_t now_us, double distance_m,
                        float gyro_rad_s);
// False, leaving the outputs, before the first push.
bool RunInputMotionAt(const RunInputMotion* m, uint64_t captured_us,
                      double* distance_m, float* gyro_rad_s);
#endif  // HUIYA_CORE_INC_RUN_INPUT_BOARD_H_
