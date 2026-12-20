#ifndef HUIYA_UART_RUNTIME_H_
#define HUIYA_UART_RUNTIME_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "motor_bench.h"
#include "tuning.h"
void UartRuntimeStorageChanged(void);
void UartRuntimeStep(uint32_t now_ms);
bool UartRuntimeUiBlocked(void);
// Atomic stopped publication feeds only future normal FOC initialization.
void UartRuntimeMotorConfig(MotorBenchConfig* config);
// Background owner, between UART steps: the stopped value of one f32
// parameter (the primary run's gains, run_board). false: not ready or unknown.
bool UartRuntimeParamF32(const char* name, float* out);
bool UartRuntimeGoalBrakeNow(void);
bool UartRuntimeSecondSlot(unsigned slot, TuningSecondSlot* out);
// Background only: second.path_slots and
// second.advanced_slots (bit n-1 = Second n), for the menu's method letter.
// Both 0 when not ready.
void UartRuntimeSecondMethods(uint8_t* path_slots, uint8_t* advanced_slots);
// Background only. A posted first-run request owns the one-shot value.
uint8_t UartRuntimeGoalSkip(bool consume);
// Background owner: RAM-only speed source, captured for the next run.
uint8_t UartRuntimeSpeedSource(void);
// background owner: marker.mirror (RAM only, 0
// after a reboot), captured at each course run's start; false when not ready.
bool UartRuntimeMarkerMirror(void);
bool UartRuntimeCrossFitRelaxed(void);
// Background owner: stopped RAM setting captured when arming a course run.
bool UartRuntimeBodySatHold(void);
// The Settings menu's "Mirror" writes the same value as UART SET, through the
// same stopped-only transaction. false: not written (not stopped, a UART
// transaction pending, or not ready).
bool UartRuntimeSetMarkerMirror(bool mirror, uint32_t now_ms);
#if HUIYA_TUNING_ENABLED
#include "tune_move.h"
// Background owner, between UART steps: stopped values for the next tuning run.
bool UartRuntimeTuneParams(TuneParams* params);
uint32_t UartRuntimeTuneDistanceMm(void);
uint32_t UartRuntimeTuneLineDistanceMm(void);  // tune.line_distance, "T:Line".
// index walks the body.* and tune.* names; false past the last one.
bool UartRuntimeTuneParamText(unsigned index, char* name, size_t name_size,
                              char* value, size_t value_size);
#endif
#endif
