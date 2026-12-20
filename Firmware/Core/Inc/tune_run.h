// Board adapter of the tuning run. The background task arms a validated plan and may ask to stop; the 1 ms
// control task runs tune_move, publishes the Iq pair to motor_board and records
// the log. No sensor or device I/O; freshness comes from raw DWT cycle stamps.
#ifndef HUIYA_CORE_INC_TUNE_RUN_H_
#define HUIYA_CORE_INC_TUNE_RUN_H_
#include <stdbool.h>
#include <stdint.h>

#include "tune_move.h"

typedef enum {
  kTuneModeRun = 0,  // Normal run on the floor or lifted.
  // Measurement runs through the real path with physical output inhibited
  // (design 5.9): unsaturated, saturated, and commands stopping mid-run.
  kTuneModeDryNormal,
  kTuneModeDrySaturate,
  kTuneModeDryExpire,
} TuneRunMode;

typedef enum {
  kTuneRunnerIdle = 0,
  kTuneRunnerArmed,   // Request made; waiting for both bridges to reach Run.
  kTuneRunnerActive,  // Control step owns the run and the log.
  kTuneRunnerDone,    // Status below is final until the next arm.
} TuneRunnerState;

typedef struct {
  TuneRunnerState state;
  TuneRunKind kind;
  TuneEndReason reason;
  bool abnormal;
  uint32_t run_ms;
  float final_speed_m_s, max_speed_error_m_s;
} TuneRunStatus;

// SWD-readable measurements of the last run (design 5.9). Maximum values.
typedef struct {
  uint32_t steps;
  uint32_t step_cycles_max;    // Control step processing time.
  uint32_t gap_cycles_max;     // Control period, and periods above 1.5 ms.
  uint32_t gaps_late;
  uint32_t mask_cycles_max;    // Longest IRQ mask of the tuning exchanges.
  uint32_t accept_cycles_max;  // Publish to acceptance in the ADC interrupt.
  uint32_t stack_free_words;   // controlTask high-water while running.
} TuneRunMeasure;
extern volatile TuneRunMeasure gTuneRunMeasure;

// Background task. Validates, drops the previous log and makes the motor
// request; kTuneRejectBusy while a READ holds the log or a run is in progress.
// line is the operator's line calibration, copied here once; run kind 4 only
// (NULL for the others, and kind 4 refuses NULL or an incomplete one).
TuneReject TuneRunArm(const TuneParams* params, TuneRunKind kind, float scale,
                      TuneRunMode mode, const TuneLineCalibration* line);
// A "T:Line" run opens a run optics session (run_input_board.h) at its arm
// and ends it when it is Done, so the pairs come every 1 ms while it
// is Armed or Active.
void TuneRunRequestStop(void);
// Background task: state always; the other fields once state is Done.
void TuneRunRead(TuneRunStatus* status);
void TuneRunRecordStack(uint32_t free_words);
// controlTask, every 1 ms. Fixed work; never blocks.
void TuneRunControlStep(void);
#endif  // HUIYA_CORE_INC_TUNE_RUN_H_
