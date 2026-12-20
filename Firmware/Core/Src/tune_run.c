#include "tune_run.h"

#include <math.h>
#include <stddef.h>

#include "crc32.h"
#include "foc_timeline.h"
#include "load_board.h"
#include "main.h"
#include "motor_board.h"
#include "run_input_board.h"
#include "tune_board.h"

// Fresh while less than 5 ms after its receipt, the same rule as
// normal_motor_sensors_ready: a gyro gap of 2-3 ms
// holds the last value instead of ending the run.
static const uint32_t kFreshCycles = 5U * 280000U;
static const uint32_t kLateCycles = 420000U;    // 1.5 ms control period.
static const uint32_t kExpireAfterSteps = 200;  // Dry-run expiry path.
static const uint32_t kCyclesPerUs = 280U;
volatile TuneRunMeasure gTuneRunMeasure;
// plan, run_mode, param_block and param_crc are written before the state
// leaves Idle/Done and read by the control step only after it does.
static TunePlan plan;
static TuneRunMode run_mode;
static uint8_t param_block[TUNE_LOG_PARAM_BYTES];  // The operator's values.
static uint32_t param_crc;
static volatile TuneRunnerState runner_state;
static volatile bool stop_request;
// Presses since the arm, saturating: the first starts the
// brake, a later one while braking turns the bridges Off.
static volatile uint8_t stop_presses;
static bool line_run;       // Written before runner_state leaves Idle.
static TunePlan next_plan;  // Background task only; too large for a local.
// The line pairs of this run only; set before the arm.
static RunInputLineHandover line_handover;
// The run optics session of the line run Armed or Active; 0 none. Opened
// just before the state leaves Idle/Done, ended with the state Done.
// volatile: the store must not move past the volatile
// runner_state, or an End() between them closes nothing and the 1 ms demand
// stays open after the run.
static volatile uint32_t line_session;
static TuneMove move;
static TuneRunStatus result;  // Final once runner_state is Done.
static RunInputImu gyro;
static uint32_t generation, last_cycles;
static bool first_step;
// CPU load windows: arm to the first control step, then the
// run; both reports go into the log's trailer at the end of the run.
static LoadMark load_mark;
static LoadReport load_prepare, load_run;
static uint8_t load_trailer[TUNE_LOG_TRAILER_BYTES]
    __attribute__((section(".axisram"), aligned(32)));
_Static_assert(LOAD_TRAILER_BYTES + TUNE_LOG_IMU_BYTES ==
                   TUNE_LOG_TRAILER_BYTES,
               "the tuning log reserves room for the load and IMU blocks");
// IMU health over the run: the window opened at Active, its last read
// (which carries the counters at the window's start), and the longest age of
// the yaw rate a control step saw, from its receipt as the freshness rule.
static uint32_t stats_window;
static bool stats_have;
static RunInputImuStats stats_last;
static uint32_t gyro_age_cycles_max;

static uint32_t Delta(uint32_t last, uint32_t first) {
  return stats_have && stats_last.baseline_valid ? last - first
                                                 : TUNE_LOG_IMU_UNKNOWN;
}
static void EncodeImu(uint8_t* out) {
  // Include the final open gap even if control preempted the sensor owner
  // before it could publish its last stats update.
  uint32_t interval = stats_last.max_interval_us;
  if (gyro_age_cycles_max / kCyclesPerUs > interval) {
    interval = gyro_age_cycles_max / kCyclesPerUs;
  }
  const RunInputImuCounters* last = &stats_last.counters;
  const RunInputImuCounters* first = &stats_last.baseline;
  const TuneLogImuStats s = {
      .max_interval_us = stats_have ? interval : TUNE_LOG_IMU_UNKNOWN,
      .max_gyro_age_us = gyro_age_cycles_max / kCyclesPerUs,
      .floating_reads = Delta(last->floating_reads, first->floating_reads),
      .dropped_reads = Delta(last->dropped_reads, first->dropped_reads),
      .imu_restarts = Delta(last->imu_restarts, first->imu_restarts),
      .wake_wait_timeouts =
          Delta(last->wake_wait_timeouts, first->wake_wait_timeouts)};
  (void)TuneLogImuEncode(&s, out, TUNE_LOG_IMU_BYTES);
}

TuneReject TuneRunArm(const TuneParams* params, TuneRunKind kind, float scale,
                      TuneRunMode mode, const TuneLineCalibration* line) {
  if (params == NULL) {
    return kTuneRejectParams;
  }
  if (runner_state == kTuneRunnerArmed || runner_state == kTuneRunnerActive) {
    return kTuneRejectBusy;
  }
  TuneParams effective = *params;
  if (mode != kTuneModeRun) {
    // The wheels do not move, so the run lasts until its time limit. The
    // unsaturated paths use a small speed step and no integral or FF.
    effective.time_limit = 2;
    effective.distance = .05f;
    effective.accel = effective.decel = 1;
    kind = kTuneRunForward;
    scale = 1;
    if (mode != kTuneModeDrySaturate) {
      effective.speed = .05f;
      effective.speed_kp = 2;
      effective.speed_ki = 0;
      effective.ff_gain = 0;
    }
  }
  TunePlan* next = &next_plan;
  TuneReject reject;
  if (kind == kTuneRunLine) {
    reject = line != NULL ? TuneMovePlanLine(&effective, line, next)
                          : kTuneRejectLineCal;
  } else {
    reject = TuneMovePlan(&effective, kind, scale, next);
  }
  if (reject != kTuneRejectNone) {
    return reject;
  }
  if (!TuneBoardLogDiscard()) {
    return kTuneRejectBusy;  // A READ holds the log, or it is still sealing.
  }
  plan = *next;
  run_mode = mode;
  (void)TuneParamsPack(params, param_block);  // params is not NULL.
  param_crc = Crc32(param_block, sizeof(param_block));
  stop_request = false;
  stop_presses = 0;
  generation = 0;
  const float mm_s = ceilf(next->peak_wheel_m_s * 1000.0f);
  const uint32_t peak_mm_s = mm_s < 50.0f ? 50U : (uint32_t)mm_s;
  line_run = kind == kTuneRunLine;
  RunInputLineHandoverStart(&line_handover, DWT->CYCCNT);
  if (!MotorBoardRequestTune(peak_mm_s, next->deadline_ms,
                             mode != kTuneModeRun)) {
    line_run = false;
    return kTuneRejectBusy;
  }
  result = (TuneRunStatus){.kind = kind};
  gTuneRunMeasure = (TuneRunMeasure){0};
  FocTimelineReset();
  LoadBoardMark(&load_mark);
  // The 1 ms pairs from the arm on: the sensor task sees the
  // session and switches between pairs.
  line_session = line_run ? RunInputOpticsBegin() : 0U;
  runner_state = kTuneRunnerArmed;
  return kTuneRejectNone;
}

void TuneRunRequestStop(void) {
  stop_request = true;
  const uint8_t presses = stop_presses;
  if (presses != UINT8_MAX) {
    stop_presses = (uint8_t)(presses + 1U);
  }
}

void TuneRunRead(TuneRunStatus* status) {
  if (status == NULL) {
    return;
  }
  const TuneRunnerState state = runner_state;
  if (state == kTuneRunnerDone) {
    *status = result;
  } else {
    *status = (TuneRunStatus){.kind = result.kind};
  }
  status->state = state;
}

void TuneRunRecordStack(uint32_t free_words) {
  if (runner_state == kTuneRunnerActive) {
    gTuneRunMeasure.stack_free_words = free_words;
  }
}

static void End(TuneEndReason reason, bool abnormal) {
  result.reason = reason;
  result.abnormal = abnormal;
  result.run_ms = (uint32_t)(move.elapsed_us / 1000U);
  result.final_speed_m_s = move.final_speed_m_s;
  result.max_speed_error_m_s = move.max_speed_error_m_s;
  RunInputOpticsEnd(line_session);  // Back to the 200 ms pairs.
  line_session = 0U;
  runner_state = kTuneRunnerDone;
}

void TuneRunControlStep(void) {
  const TuneRunnerState state = runner_state;
  if (state != kTuneRunnerArmed && state != kTuneRunnerActive) {
    return;
  }
  const uint32_t begin = DWT->CYCCNT;
  if (plan.kind == kTuneRunLine) {
    // Every step from the arm on, so a pair is aged from its stamp only at
    // the step after its publish.
    RunInputLineHandoverStep(&line_handover, begin, kCyclesPerUs);
  }
  MotorBoardTuneSample sample;
  MotorBoardTuneRead(&sample);
  TuneLog* log = TuneBoardLog();
  if (state == kTuneRunnerArmed) {
    if (!sample.run) {
      if (!sample.active && !sample.pending) {
        // Never reached Run: refused, stopped during setup, or a driver fault.
        move.elapsed_us = 0;
        move.final_speed_m_s = move.max_speed_error_m_s = 0;
        End(stop_request ? kTuneEndButton : sample.end, true);
      }
      return;
    }
    if (!TuneMoveStart(&move, &plan) ||
        !TuneLogStart(log, plan.kind, param_crc, param_block)) {
      MotorBoardStop();
      move.elapsed_us = 0;
      End(kTuneEndBodyFault, true);
      return;
    }
    gyro = (RunInputImu){0};
    last_cycles = begin;
    first_step = true;
    // The window starts at this step: the sensor task leaves out what ended
    // before it and keeps the counters at the start as the baseline.
    stats_window = RunInputImuStatsBegin(begin);
    stats_have = false;
    stats_last = (RunInputImuStats){0};
    gyro_age_cycles_max = 0U;
    LoadBoardReport(&load_mark, &load_prepare);
    LoadBoardMark(&load_mark);
    runner_state = kTuneRunnerActive;
  }
  const uint32_t gap = begin - last_cycles;
  last_cycles = begin;
  // The first step has no previous one; it stands for the nominal period.
  const uint32_t period_us =
      first_step ? 1000U : (gap + kCyclesPerUs / 2U) / kCyclesPerUs;
  first_step = false;
  if (gap > gTuneRunMeasure.gap_cycles_max) {
    gTuneRunMeasure.gap_cycles_max = gap;
  }
  if (gap > kLateCycles) {
    ++gTuneRunMeasure.gaps_late;
  }
  // An odd sequence means this step preempted the sensor task mid-write. Keep
  // the previous sample: its age decides whether it may still be used.
  (void)RunInputImuRead(&gyro);
  if (gyro.generation != 0U &&
      begin - gyro.gyro_cycles > gyro_age_cycles_max) {
    gyro_age_cycles_max = begin - gyro.gyro_cycles;
  }
  RunInputImuStats stats;
  if (RunInputImuStatsRead(&stats) && stats.window == stats_window) {
    stats_have = true;
    stats_last = stats;
  }
  const bool stopping = stop_request;
  const uint8_t presses = stop_presses;
  TuneMoveInput input = {
      .left_rad_s = sample.speed_rad_s[0],
      .right_rad_s = sample.speed_rad_s[1],
      .gyro_rad_s = gyro.gyro_rad_s[2],
      .period_us = period_us,
      .left_iq_meas_a = sample.iq_a[0],
      .right_iq_meas_a = sample.iq_a[1],
      .bus_v = sample.bus_v,
      .encoder_count = {sample.encoder_count[0], sample.encoder_count[1]},
      .body_sign = {sample.body_sign[0], sample.body_sign[1]},
      .wheels_fresh = sample.wheel_age_cycles < kFreshCycles,
      .gyro_fresh =
          gyro.generation != 0U && begin - gyro.gyro_cycles < kFreshCycles,
      .actuator_limited = sample.limited,
      // An IMU that only stopped sending samples keeps the permit: the gyro
      // is not fresh, so tune_move brakes on wheel yaw within the motor
      // side's bounded grace. Any other IMU fault cuts.
      .permit = gyro.ready || gyro.no_sample,
      .stop_request = stopping,
      .stop_presses = presses,
      .output_active = sample.active,
      // The bridge's own reason: a press now brakes instead of cutting, so an
      // Off is never the press.
      .output_end = sample.end};
  if (plan.kind == kTuneRunLine) {
    // Only pairs of this run (RunInputLineHandover); tune_move decides what
    // a pair is worth from its number and its age.
    const RunInputLineHandover* h = &line_handover;
    input.line.present = h->held;
    input.line.generation = h->held ? h->pair.generation : 0U;
    input.line.age_us = h->age_us;
    input.line.complete = true;  // Only whole pairs are taken and published.
    for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
      input.line.off[i] = h->held ? h->pair.off[i] : 0U;
      input.line.on[i] = h->held ? h->pair.on[i] : 0U;
    }
  }
  TuneMoveOutput output;
  TuneMoveStep(&move, &input, &output);
  TuneLogAppend(log, &output.record);
  if (output.inhibit) {
    MotorBoardStop();
  } else if (output.drive && (run_mode != kTuneModeDryExpire ||
                              move.steps <= kExpireAfterSteps)) {
    ++generation;
    MotorBoardTunePublish(generation, output.left_iq_a, output.right_iq_a);
  }
  if (output.done) {
    LoadBoardReport(&load_mark, &load_run);
    FocTimelineSeal();
    if (LoadTrailerEncode(&load_prepare, &load_run, load_trailer,
                          LOAD_TRAILER_BYTES)) {
      EncodeImu(load_trailer + LOAD_TRAILER_BYTES);
      (void)TuneLogAttach(log, load_trailer, sizeof(load_trailer));
    }
    TuneLogFinish(log, output.reason);
    End(output.reason, output.abnormal);
  }
  gTuneRunMeasure.steps = move.steps + move.post_steps;
  gTuneRunMeasure.mask_cycles_max = sample.mask_cycles_max;
  gTuneRunMeasure.accept_cycles_max = sample.accept_cycles_max;
  const uint32_t cycles = DWT->CYCCNT - begin;
  if (cycles > gTuneRunMeasure.step_cycles_max) {
    gTuneRunMeasure.step_cycles_max = cycles;
  }
}
