#ifndef HUIYA_CORE_INC_SECOND_RUN_H_
#define HUIYA_CORE_INC_SECOND_RUN_H_
#include "route_match.h"
#include "route_plan.h"
#include "speed_profile.h"

typedef struct {
  float encoder_m, gyro_rad_s;
  float approach_curvature_per_m;  // Current optical bend before Start.
  float tracking_curvature_per_m;  // Includes the X follower's pose correction.
  float launch_encoder_m;  // Optional uncorrected distance for the Start cap.
  // (second.follow_window) or B: plan metres added to the match's
  // progress for a second reading of the speed table and its preview once
  // anchored; the slower of the two is taken. Zero (the default) reads only the
  // match's progress, as before.
  float progress_offset_m;
  RouteEventInput marker;
  // Optional certified shape/common-object metadata for this same event.
  // Detection heading is always reconstructed by SecondRun; caller heading
  // is ignored. Missing metadata retains the dedicated-sensor legacy path.
  RouteMatchObservation qualified_observation;
  float tracking_speed_m_s;  // Measured forward speed for the X limit.
  // RunStep keeps this input for the trace. Keep the tail in eight bytes.
  bool approach_valid : 1;
  bool have_launch_encoder_m : 1;
  bool tracking_force_valid : 1;
  bool have_qualified_observation : 1;
  bool have_marker : 1;
  bool stop_requested : 1;
  bool recovering : 1;
  bool valid : 1;
  // the target at most the first run's speed at this place (the set
  // first-run speed, and the record's speed here once anchored), read again
  // every period. Unlike `recovering` it holds nothing: it limits while set.
  bool first_run_speed : 1;
} SecondRunInput;
typedef struct {
  float speed_m_s, acceleration_m_s2, target_m_s, curvature_per_m;
  float
      source_progress_m;  // Reference-line grid; differs after path shortening.
  bool valid;
} SecondRunOutput;
enum {
  kSecondRunHeadingCapacity = 64,
  kSecondRunHeadingPeriodUs = 4000,
  kSecondRunMarkerMaxAgeUs = 5000
};
typedef struct {
  uint32_t time_us;   // Low bits; stored at nominal 4 ms spacing.
  float heading_rad;  // Continuous, never wrapped before interpolation.
} SecondRunHeading;
typedef enum {
  kSecondRunMarkerNone,
  kSecondRunMarkerProcessed,
  kSecondRunMarkerDuplicate,
  kSecondRunMarkerBadTime,
  kSecondRunMarkerTooOld,
  kSecondRunMarkerNoHeading,
  kSecondRunMarkerBadObservation,
  kSecondRunMarkerQueueFull
} SecondRunMarkerStatus;
typedef struct {
  uint64_t detected_us, confirmed_us;
  // Event identity and distance are shared with the qualified observation.
  RouteMatchObservation observation;
  bool qualified, bad_observation, waiting_for_pose, held_for_pose;
} SecondRunPendingMarker;
enum { kSecondRunCrossLogCapacity = 64 };
// Periods in a row with the wheel distance going back that end the route
// match.
enum { kSecondRunBackStop = 3 };
typedef struct {
  uint32_t record_id, count, dropped;
  RouteCrossMatch entries[kSecondRunCrossLogCapacity];
} SecondRunCrossLog;
typedef enum {
  kSlowWindow,
  kSlowFollow,
  kSlowPreview,
  kSlowStartWindow,
  kSlowStartSpeed,
  kSlowMissedStart,
  kSlowApproachNoLine,
  kSlowApproachCurve,
  kSlowRecapture,
  kSlowPathInvalid,
  kSlowGuardMissing,
  kSlowGuardDeviation,
  kSlowGuardUncertain,
  kSlowGuardInput,
  kSlowStop,
  kSlowGoal,
  kSlowProfile,
  kSlowHeld,
  kSlowCount,
} SecondRunSlowReason;

typedef struct {
  const RoutePlan* plan;
  SecondRunCrossLog* cross_log;  // Optional, written by the control owner.
  // Travel from the Start plane to confirmation.
  float start_confirmation_m;
  float speed_margin_per_m;  // See margin_ref_raw_m.
  RouteMatch match;
  SpeedProfile profile;
  float heading_rad, goal_speed_m_s;
  uint64_t now_us;
  SecondRunHeading heading_history[kSecondRunHeadingCapacity];
  uint32_t last_marker_id, marker_time_rejected;
  uint32_t heading_history_span_us;  // Actual oldest sample -> current Step.
  uint8_t heading_next, heading_count;
  // first_run_limited: SecondRunInput first_run_speed lowered this target
  // (-3; counted apart from the recapture). One byte for the
  // three, so RunStep stays inside its 7200 B budget (run_step.h).
  bool recovery_limited : 1, first_run_limited : 1, target_updated : 1;
  SecondRunMarkerStatus marker_status;
  SecondRunOutput held;  // The last output, repeated on an invalid input.
  /* periods in a row whose wheel distance was more than
     1 mm behind the route match's, and the run's total of those skipped with
     the held output (record only). */
  uint32_t back_run, backs_held;
  /* the previous period's wheel distance, held or not, that
     the next one is compared with; and a marker that came in a held period
     or one still behind the match, given once to the first period whose
     distance is back at the match's. The same queue keeps a
     retried pose observation before a new arrival. */
  float last_encoder_m;
  SecondRunPendingMarker pending;
  SecondRunPendingMarker* pending_next;  // Optional pose owner's storage.
  uint8_t pending_count;
  bool have_marker_id;
  bool ready, have_step, fault, goal_confirmed;
  bool advanced_goal_start_fallback;
  /* speed_margin_per_m is the metres
     per metre travelled since the last sure reference added to the
     half-width the speed table is read over (up to
     kRoutePlanQueryMaxUncertaintyM); margin_ref_raw_m is that reference's raw
     distance (the Start's), speed_window_m the half-width of the last period
     (the start envelope's before the Start). While a correction settles it
     includes half the way from the progress to the corrected one, and the
     range's centre is the middle of the two. margin_base_max_m is the
     largest match uncertainty since the reference, the lower bound of the
     base width so an accepted correction does not narrow the total. */
  float margin_ref_raw_m, speed_window_m, margin_base_max_m;
  /* a recovering period (input.recovering: the line
     recovering, C's path output not valid, X's guard slowing) holds the
     target at or below slow_speed_m_s (the first run's speed; 0.5 m/s until
     set). SecondRunSlowRelease ends it; slow_clear counts its clear run.
     slow_held_m_s is the lowest slow target since the drop: it never rises
     until the hold returns, even when the record window moves to a faster
     stretch. */
  float slow_speed_m_s, slow_held_m_s;
  bool slow_hold;
  uint8_t slow_clear;  // Kept at the return: the full run, or a marker's.
  bool have_margin_ref;
  // Percent removed from the base speed-table half-width after the Start.
  // Reduces the base width only; the largest accepted correction remains
  // a floor, and the distance margin is added after scaling.
  uint8_t speed_window_reduction_pct;
  // Diagnostic only. Never read back into the speed or steering calculation.
  uint32_t slow_periods[kSlowCount];
} SecondRun;
// the same 50 periods in a row as second.line_fallback 2
// (RUN_LINE_FALLBACK_RESUME_PERIODS) before the table's speed returns.
enum { kSecondRunSlowClearPeriods = 50 };
// Initialize after planning while stopped. New run always restarts profile,
// gyro-integrated heading and marker correspondence, preserving the primary.
// start_confirmation_m is travel from the Start plane to confirmation
// (basic and coordinate). Zero selects the recorded-speed approach preview.
// The estimate is clamped to the query range without refusing the plan.
bool SecondRunInit(SecondRun* run, const RoutePlan* plan,
                   const RouteRecord* primary, const RouteMatchConfig* matching,
                   float start_confirmation_m);
// Before the first control Step only. Independent of line pose correction;
// START and FINISH supervision remain operational when marker correction is
// off.
bool SecondRunSetMarkerCorrectionEnabled(SecondRun* run, bool enabled);
// before the first Step only: once
// anchored, the speed table (and its preview and follow readings) is read
// over min(1 m, the match's half-width + per_m x the raw travel since the
// Start), centred where it is read now (the match's published progress, and
// the followed one). Zero, negative or not finite: main's width.
bool SecondRunSetSpeedMargin(SecondRun* run, float per_m);
// before the first Step only: the speed a recovering
// period, or one without the line before the Start, holds the target at (the
// first run's, tune.speed). Zero, negative
// or not finite keeps 0.5 m/s. The table's speed is kept where it is lower.
bool SecondRunSetSlowSpeed(SecondRun* run, float speed_m_s);
// once a period after the path and its watch: the
// slow speed returns, from the next period, after kSecondRunSlowClearPeriods
// periods in a row without a cause, or at once when a Corner or crossing
// correction was accepted in a period without one. `cause` is this period's:
// the line recovering, the path output not valid, the guard slowing or without
// its input, or no new target (the period's input missing). Alternating
// periods never reach the run, so the target does not chatter.
void SecondRunSlowRelease(SecondRun* run, bool cause, bool corrected);
// Progress and Goal use the first run's Start-relative distance.
// Missing values retain the two-point rule.
bool SecondRunGoalInRange(float progress_m, float goal_m, bool both_points);
// Evaluate a qualified right candidate before SecondRunStep on its
// confirmation cycle (the Finish event cannot change matching progress).
bool SecondRunAcceptGoal(const SecondRun* run, float encoder_m, uint64_t now_us,
                         bool both_points);
// the one-point range for the only right point there
// is (the other was left out at the calibration), at position_m: where the
// candidate was, on encoder_m's scale. Without a progress its length decides,
// as on the first run.
bool SecondRunAcceptLoneGoal(const SecondRun* run, float encoder_m,
                             float position_m, uint64_t now_us,
                             bool goal_length);
// the right part of a candidate
// whose sides were apart, which a slanted crossing can also give. The
// one-point range at position_m (as SecondRunAcceptLoneGoal); false when no
// progress can judge it, and false when the record has a crossing within
// 2 e_pos of its Goal (the candidate within e_pos, a crossing within e_pos
// of it). X only: false on N and C, where the candidate stays
// main's Cross.
bool SecondRunAcceptSplitGoal(const SecondRun* run, float encoder_m,
                              float position_m, uint64_t now_us);
// 1 ms control work. Steering stays in line_follow for basic second run.
// A late Step advances with its actual time (the profile with at most its
// step limit); an input marked invalid repeats the last output and changes
// nothing (as the primary run keeps going). The
// clock going back, a non-finite gyro and a refused match or plan latch a
// failure; the caller brakes on !valid.
// Optical events use heading interpolated at detected_us, never confirmation
// heading. Malformed/late events skip correction without a drive fault;
// strictly increasing event IDs are consumed even when skipped. START also
// needs detection history (an event at the first Step is valid); a Corner or
// a crossing older than it is matched with an unknown heading.
// FINISH only needs fresh valid timestamps because it does not match heading.
// Heading integrates every Step; the 512 B ring stores at >=4 ms spacing
// (gaps <6 ms at 1 ms Steps; a late Step leaves a longer gap). A full ring
// covers >=252 ms; the current heading is a virtual newest sample. Available
// coverage before the ring fills is reported by heading_history_span_us, never
// assumed complete.
bool SecondRunStep(SecondRun* run, const SecondRunInput* input, uint64_t now_us,
                   SecondRunOutput* output);
#endif  // HUIYA_CORE_INC_SECOND_RUN_H_
