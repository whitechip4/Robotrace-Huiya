#ifndef HUIYA_CORE_INC_TUNING_H_
#define HUIYA_CORE_INC_TUNING_H_
#include "line_follow.h"
#include "motor_bench.h"
#include "param_registry.h"
#include "route_match.h"
#include "speed_profile.h"
#include "velocity.h"
#ifndef HUIYA_TUNING_ENABLED
#define HUIYA_TUNING_ENABLED 0
#endif
#if HUIYA_TUNING_ENABLED
#include "tune_move.h"
#endif
// Owner must sample these under the same exclusion as motor command acceptance.
typedef struct {
  bool outputs_disabled;
  bool calibration, preparation, running, maintenance, pending_command;
} TuningBoundary;
bool TuningStopped(const TuningBoundary* boundary);
// Production registry: motor.* plus the body.*/tune.* values of the tuning run.
ParamError TuningInit(ParamRegistry* registry);
// Saved layout version at index63. Records name values by fixed ID, so adding a
// parameter needs no conversion; raise this only when the record's meaning
// does. 3: the record also marks which values differed from the saving
// image's defaults; unmarked values load as this image's defaults. 4:
// appends the second1.* rows at IDs 38 to 41 (after the marks). A layout 3
// record loads them as defaults; a layout 3 image skips them. 5: appends
// the settings for Second 2..5 and the shared controls.
enum { kTuningLayoutVersion = 6 };
// Index63 of layout V1 records: a metadata CRC, from before version numbers.
uint32_t TuningLegacySchema(void);
// ParamEnvelopeLayout callbacks; context is the production registry.
// A known identity may be replaced by SAVE; a malformed V1 record may not.
bool TuningLayoutAccepts(void* context, uint32_t identity,
                         const ParamSnapshot* stored);
// Rewrites low entries into a complete snapshot for the registry's load, which
// publishes atomically. Missing IDs take defaults, unknown IDs are skipped, an
// unusable value takes its default and counts in param.repaired. A layout 3
// value saved at its default takes this image's default. Sets param.differ and
// param.old_table.
ParamError TuningLayoutDecode(void* context, uint32_t identity,
                              ParamSnapshot* snapshot);
// Registry values to record entries in fixed-ID order, then the layout 3 marks.
ParamError TuningLayoutEncode(const ParamRegistry* registry,
                              ParamSnapshot* snapshot);
// Explicit offline/future preview: 26 entries. Body/line/first use simulator
// demonstrations; second uses route-plan defaults. Never call for production.
ParamError TuningInitPreview(ParamRegistry* registry);
// Metadata is available at registry->definitions[0..TuningCount(registry)).
size_t TuningCount(const ParamRegistry* registry);
// Patch caller-owned configurations only at the confirmed stopped boundary.
// Missing preview groups return kParamNotFound and preserve every output.
// No live controller is mutated. Caller reinitializes its controller
// afterwards.
ParamError TuningApplyMotor(const ParamRegistry*, const TuningBoundary*,
                            MotorBenchConfig*);
ParamError TuningApplyVelocity(const ParamRegistry*, const TuningBoundary*,
                               VelocityConfig*);
ParamError TuningApplyLine(const ParamRegistry*, const TuningBoundary*,
                           LineFollowConfig*, LineResponseConfig*);
ParamError TuningApplyFirst(const ParamRegistry*, const TuningBoundary*,
                            SpeedProfileConfig*, float* speed_m_s);
ParamError TuningApplySecond(const ParamRegistry*, const TuningBoundary*,
                             RoutePlanConfig*);
enum { kTuningSecondSlots = 5 };
typedef struct {
  float speed_m_s, accel_m_s2, decel_m_s2, lateral_g;
  float distance_trim_permille;
  float path_curvature_limit_per_m, yaw_limit_rad_s;
  float current_override_a;  // Zero selects the ordinary motor.* limits.
  float cross_total_m;       // Crossing correction sum limit; zero is none.
  bool path;
  bool advanced;
  bool cross_correction;
  bool curve_derate;
  float path_line_gain; // the coordinate run's line-steer gain.
  uint8_t line_fallback; // RunLineFallback of the coordinate run.
  uint8_t cross_pose;        // second.cross_pose, 0 to 2.
  bool marker_anchor; // second.marker_anchor.
  bool line_anchor; // second.line_anchor (N and C).
  RouteCornerConfig corner_config;
  float follow_window_m; // second.follow_window, metres.
  float speed_margin_per_m; // second.speed_margin, metres per metre.
  uint8_t speed_window_reduction_pct;
  float curve_scale;
  uint32_t curve_spread_mm;
} TuningSecondSlot;
// Snapshot of the committed settings for one menu slot, numbered 1 through 5.
ParamError TuningCaptureSecond(const ParamRegistry*, unsigned slot,
                               TuningSecondSlot*);
#if HUIYA_TUNING_ENABLED
// Current body.*, tune.* and motor.iq_limit values for one tuning run.
ParamError TuningCaptureRun(const ParamRegistry* registry, TuneParams* params);
#endif
#endif  // HUIYA_CORE_INC_TUNING_H_
