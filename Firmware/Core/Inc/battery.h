#ifndef HUIYA_CORE_INC_BATTERY_H_
#define HUIYA_CORE_INC_BATTERY_H_

#include <stdbool.h>
#include <stdint.h>

// Pack voltage, not per-cell voltage. All values require battery/ADC validation
// by the caller; no assumed safe voltage or timing defaults are provided.
typedef struct {
  float low_v;  // Warning evidence at or below this pack voltage.
  float hysteresis_v;
  float smoothing_alpha;  // EMA weight per distinct accepted sample, (0, 1].
  uint32_t low_duration_ms;
  uint32_t settle_ms;
  uint32_t max_sample_age_ms;  // Maximum age relative to now_ms.
  uint32_t max_sample_gap_ms;  // Larger acquisition gaps reset low evidence.
} BatteryConfig;

typedef struct {
  float voltage_v;
  uint32_t timestamp_ms;
  bool valid;
} BatterySample;

typedef struct {
  BatteryConfig config;
  float current_v;
  float filtered_v;
  float run_min_v;
  uint32_t last_sample_ms;
  uint32_t stopped_ms;
  uint32_t low_since_ms;
  bool configured;
  bool sample_valid;
  bool run_min_valid;
  bool warning;
  bool drive_active;
  bool loaded;
  bool have_sample;
  bool filtered_valid;
  bool low_pending;
  bool started;
} Battery;

// Shared 2S warning tuning; not an absolute physical safety boundary.
extern const BatteryConfig kBatteryWarningConfig;
typedef struct {
  Battery evidence;
  bool loaded;
} BatteryActiveAlarm;
bool BatteryActiveAlarmInit(BatteryActiveAlarm* state);
// Same persistence/freshness/hysteresis as the idle warning, without the
// post-unload settling delay. Informational only; never requests a stop.
void BatteryActiveAlarmStep(BatteryActiveAlarm* state, bool loaded,
                            uint32_t now_ms, const BatterySample* sample);
bool BatteryInit(Battery* state, const BatteryConfig* config);
// Call with a wrapping monotonic millisecond clock (intervals < 2^31 ms).
// drive_active/suction_active describe actual outputs, including calibration.
// A repeated sample may be passed each tick; NULL means missing acquisition.
// A timestamp identifies one immutable acquisition. Nonpositive/nonfinite,
// future, stale, or out-of-order samples break persistence and filtering.
// Warning is informational only: this module never requests an output stop.
// Missing data does not clear a latched warning; sample_valid flags freshness.
// run_min_v resets on each drive rising edge; validity flags govern readings.
void BatteryStep(Battery* state, bool drive_active, bool suction_active,
                 uint32_t now_ms, const BatterySample* sample);

#endif  // HUIYA_CORE_INC_BATTERY_H_
