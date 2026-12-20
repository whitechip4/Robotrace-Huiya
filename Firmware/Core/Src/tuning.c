#include "tuning.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

// Offline/future preview registry (TuningInitPreview; host test only, never a
// production image). Its yaw and line rows carry the same tuned defaults as
// kDefinitions; the speed demo values stay preview-only.
static const ParamDefinition kPreviewDefinitions[] = {
    {"body.ff_gain", kParamF32, "ratio", "0", "2", "1", kParamStopped, true},
    {"body.speed_ki", kParamF32, "n_per_m", "0", "80", "8", kParamStopped,
     true},
    {"body.speed_kp", kParamF32, "n_s_per_m", "0", "20", "2", kParamStopped,
     true},
    {"body.yaw_ki", kParamF32, "nm_per_rad", "0", "1", "0.3", kParamStopped,
     true},
    {"body.yaw_kp", kParamF32, "nm_s_per_rad", "0", "1", "0.03", kParamStopped,
     true},
    {"first.accel", kParamF32, "m_per_s2", "0.01", "20", "2", kParamStopped,
     true},
    {"first.decel", kParamF32, "m_per_s2", "0.01", "20", "2", kParamStopped,
     true},
    {"first.speed", kParamF32, "m_per_s", "0.01", "5", "1", kParamStopped,
     true},
    {"line.filter_time", kParamF32, "s", "0.0001", "1", "0.02", kParamStopped,
     true},
    {"line.lead_limit", kParamF32, "per_m", "0", "100", "20", kParamStopped,
     true},
    {"line.lead_time", kParamF32, "s", "0", "1", "0.01", kParamStopped, true},
    {"line.lookahead_min", kParamF32, "m", "0.001", "0.2", "0.02",
     kParamStopped, true},
    {"line.max_curvature", kParamF32, "per_m", "0.1", "100", "30",
     kParamStopped, true},
    {"line.max_yaw", kParamF32, "rad_per_s", "0.1", "100", "10", kParamStopped,
     true},
    {"motor.current_ki", kParamF32, "v_per_a_s", "0", "3000", "300",
     kParamStopped, true},
    {"motor.current_kp", kParamF32, "v_per_a", "0.0001", "3", "0.3",
     kParamStopped, true},
    {"motor.current_limit", kParamF32, "a", "0.001", "0.2", "0.2",
     kParamStopped, true},
    {"motor.iq_limit", kParamF32, "a", "0.001", "0.15", "0.15", kParamStopped,
     true},
    {"motor.speed_ki", kParamF32, "a_per_rad", "0", "1", "0.013333333",
     kParamStopped, true},
    {"motor.speed_kp", kParamF32, "a_s_per_rad", "0.000001", "1", "0.01",
     kParamStopped, true},
    {"second.accel", kParamF32, "m_per_s2", "0.01", "20", "2", kParamStopped,
     true},
    {"second.decel", kParamF32, "m_per_s2", "0.01", "20", "2", kParamStopped,
     true},
    {"second.finish_speed", kParamF32, "m_per_s", "0.01", "5", "1",
     kParamStopped, true},
    {"second.lateral_accel", kParamF32, "m_per_s2", "0.01", "39.2266",
     "7.84532", kParamStopped, true},
    {"second.max_speed", kParamF32, "m_per_s", "0.01", "5", "2", kParamStopped,
     true},
    {"second.start_speed", kParamF32, "m_per_s", "0.01", "5", "0.5",
     kParamStopped, true},
};
// Same definitions in every image: the tuning and normal builds share one
// registry identity, so values saved by either load in the other.
static const ParamDefinition kDefinitions[] = {
    // FF model and body gains, tuned on the floor to: the
    // yaw inertia from the yaw step currents (0.00036 to 0.00039) and the yaw
    // gains from the F0b line runs (U8).
    {"body.ff_drag", kParamF32, "n_s_per_m", "0", "2", "0.03", kParamStopped,
     true},
    {"body.ff_friction", kParamF32, "n", "0", "2", "0.105", kParamStopped,
     true},
    {"body.ff_gain", kParamF32, "ratio", "0", "2", "1", kParamStopped, true},
    {"body.ff_mass", kParamF32, "kg", "0", "2", "0.195", kParamStopped, true},
    {"body.ff_yaw_inertia", kParamF32, "kg_m2", "0", "0.01", "0.00038",
     kParamStopped, true},
    {"body.speed_ki", kParamF32, "n_per_m", "0", "80", "30", kParamStopped,
     true},
    {"body.speed_kp", kParamF32, "n_s_per_m", "0", "20", "6", kParamStopped,
     true},
    {"body.yaw_ki", kParamF32, "nm_per_rad", "0", "1", "0.3", kParamStopped,
     true},
    {"body.yaw_kp", kParamF32, "nm_s_per_rad", "0", "1", "0.03", kParamStopped,
     true},
    {"goal.brake_now", kParamU32, "-", "0", "1", "0", kParamStopped, false},
    {"goal.decel_max", kParamF32, "m_per_s2", "0.1", "6.86", "6", kParamStopped,
     true},
    // Primary line following, used by the tuning run "T:Line".
    // The F0b floor result set the
    // yaw gains, lead_time and max_yaw. Core line_config.c and the Simulator
    // use the same values; tuning_test.c holds them together.
    {"line.filter_time", kParamF32, "s", "0.0001", "1", "0.02", kParamStopped,
     true},
    {"line.lead_limit", kParamF32, "per_m", "0", "100", "20", kParamStopped,
     true},
    {"line.lead_time", kParamF32, "s", "0", "1", "0.01", kParamStopped, true},
    {"line.lookahead_min", kParamF32, "m", "0.001", "0.2", "0.02",
     kParamStopped, true},
    {"line.max_curvature", kParamF32, "per_m", "0.1", "100", "30",
     kParamStopped, true},
    {"line.max_yaw", kParamF32, "rad_per_s", "0.1", "100", "10", kParamStopped,
     true},
    {"marker.cross_fit", kParamU32, "-", "0", "1", "1", kParamStopped, false},
    // 1 runs the course the other way (the marker
    // sensors' left and right swapped). A test setting, 0 in competition: RAM
    // only, 0 after a reboot; also the Settings menu's "Mirror". Taken at the
    // start of each course run.
    {"marker.mirror", kParamU32, "-", "0", "1", "0", kParamStopped, false},
    {"motor.current_ki", kParamF32, "v_per_a_s", "0", "3000", "300",
     kParamStopped, true},
    {"motor.current_kp", kParamF32, "v_per_a", "0.0001", "3", "0.3",
     kParamStopped, true},
    // defaults 0.8 A and 0.8 A; both
    // ranges reach the floor cap 1.8 A, tried on the floor in steps 1.0, 1.2,
    // 1.5, 1.8 A. A floor run (first, second) has no amplitude trip. T:Line,
    // T:Fwd and T:Yaw keep the 1.5 A tuning trip (T:Line also its 0.8 A Iq
    // cap) and take the former range only: their start refuses a
    // current_limit above 1.4 A or an iq_limit above 1.2 A, with the reason
    // kept for the read port. The motor speed kinds (actions 4 to
    // 6) take at most 0.5 A and Iq 0.45 A. A value saved at the old defaults
    // (0.5 A, 0.45 A) takes these through the layout 3 marks.
    {"motor.current_limit", kParamF32, "a", "0.001", "1.8", "0.8",
     kParamStopped, true},
    // Current PI voltage FF in tuning, primary and secondary runs. Reference
    // motor data until the resistance and back-EMF are measured.
    {"motor.ff_bemf", kParamF32, "v_s_per_rad", "0", "0.02", "0.004976",
     kParamStopped, true},
    {"motor.ff_resistance", kParamF32, "ohm", "0", "5", "1.605", kParamStopped,
     true},
    {"motor.iq_limit", kParamF32, "a", "0.001", "1.8", "0.8", kParamStopped,
     true},
    {"motor.speed_ki", kParamF32, "a_per_rad", "0", "1", "0.013333333",
     kParamStopped, true},
    {"motor.speed_kp", kParamF32, "a_s_per_rad", "0.000001", "1", "0.01",
     kParamStopped, true},
    // set by the last load of a saved
    // record. differ: persisted values that differ from this image's default.
    // old_table: 1 when the record was saved by an image with other
    // definitions (names, ranges or defaults), or by one before layout 3.
    // Reported only: nothing refuses or stops on them.
    {"param.differ", kParamU32, "-", "0", "63", "0", kParamRo, false},
    {"param.old_table", kParamU32, "-", "0", "1", "0", kParamRo, false},
    // Saved values of the last load that were unusable and took their default.
    {"param.repaired", kParamU32, "-", "0", "63", "0", kParamRo, false},
    // 1 raises a run's duty ceiling from 0.76 to
    // 0.834 with the phase above the current window computed from the other
    // two (pwm_window.h). Taken at the start; RAM only, 0 after a reboot.
    {"pwm.two_phase", kParamU32, "-", "0", "1", "0", kParamStopped, false},
    {"run.goal_skip", kParamU32, "-", "0", "15", "0", kParamStopped, false},
    {"run.sat_hold", kParamU32, "-", "0", "1", "1", kParamStopped, false},
    // bit 0 is Second 1. Other course runs keep motor.* limits.
    {"second.advanced_slots", kParamU32, "-", "0", "31", "16", kParamStopped,
     true},
    // the Corners that correct. before: no marker and
    // no bend in it ahead of the Corner. gap: 0, or 420 to compare with the
    // spacing rule before. RAM, while stopped only.
    {"second.corner_before_mm", kParamU32, "mm", "0", "300", "200",
     kParamStopped, false},
    {"second.corner_gap_mm", kParamU32, "mm", "0", "420", "0", kParamStopped,
     false},
    {"second.corner_kmax", kParamF32, "per_m", "0", "60", "4", kParamStopped,
     false},
    {"second.corner_x_after_mm", kParamU32, "mm", "1", "300", "300",
     kParamStopped, false},
    {"second.corner_x_delta", kParamF32, "per_m", "0", "60", "4", kParamStopped,
     false},
    {"second.cross_correction", kParamU32, "-", "0", "1", "1", kParamStopped,
     false},
    // 0 off, 1 crossings, 2 crossings and Corner move the
    // coordinate run's pose along the path (advanced: recorded only).
    {"second.cross_pose", kParamU32, "-", "0", "2", "2", kParamStopped, false},
    // the sum of crossing corrections since Start; 0 = no limit.
    {"second.cross_total_mm", kParamU32, "mm", "0", "1000", "0", kParamStopped,
     false},
    {"second.current_a", kParamF32, "a", "0.001", "1.8", "1.8", kParamStopped,
     true},
    {"second.current_slots", kParamU32, "-", "0", "31", "12", kParamStopped,
     true},
    {"second.curve_derate", kParamU32, "-", "0", "1", "0", kParamStopped,
     false},
    {"second.curve_scale", kParamF32, "-", "1", "1.5", "1", kParamStopped,
     false},
    {"second.curve_spread", kParamU32, "mm", "0", "100", "0", kParamStopped,
     false},
    // how far (mm) the advanced run's
    // route search window may follow the projection away from the match; the
    // speed table is also read there and the slowest taken. 300 at most:
    // with the 120 mm half window the search reaches 420 mm, on the
    // 100 mm minimum radius a 173 mm chord and 119 deg of heading away, so the
    // other branch needs over 90 mm and 59 deg of pose error (valid: 80 mm,
    // 60 deg). A RAM test value, not saved; 0 is main's.
    {"second.follow_window", kParamU32, "mm", "0", "300", "0", kParamStopped,
     false},
    // a coordinate run switches to the line when it
    // nears the sensor edge or the path is lost. 0 off (main's run), 1 stay
    // on the line, 2 back to the path. A RAM test value, not saved.
    // 1 re-anchors the line runs' progress (N and
    // C) at the chosen Corners and crossings, as second.marker_anchor 1 does
    // for C. 0 is main's (C still follows second.marker_anchor). On by
    // default. A RAM test value, not saved.
    {"second.line_anchor", kParamU32, "-", "0", "1", "1", kParamStopped, false},
    {"second.line_fallback", kParamU32, "-", "0", "2", "0", kParamStopped,
     false},
    // 1 re-anchors the coordinate and the advanced
    // second run's progress at Corner and crossing markers. On by default. A RAM test value, not
    // saved.
    {"second.marker_anchor", kParamU32, "-", "0", "1", "1", kParamStopped,
     false},
    {"second.path_curvature", kParamF32, "per_m", "10", "60", "30",
     kParamStopped, false},
    // the coordinate second run's line-steer gain, a RAM
    // test value (0.5 is 's start value). Not saved: no layout ID.
    {"second.path_gain", kParamF32, "-", "0.1", "1", "0.5", kParamStopped,
     false},
    {"second.path_slots", kParamU32, "-", "0", "31", "2", kParamStopped, true},
    // mm per metre travelled since the last sure
    // reference (the Start) added to the half-width the second run reads the
    // speed table over, up to 1 m. 0 is main's. A RAM test value, not saved;
    // the value is chosen from the measured drift.
    {"second.speed_margin", kParamU32, "mm_per_m", "0", "30", "0",
     kParamStopped, false},
    {"second.speed_window_scale", kParamU32, "percent", "0", "100", "0",
     kParamStopped, false},
    {"second.yaw_limit", kParamF32, "rad_per_s", "10", "50", "40",
     kParamStopped, false},
    // The menu's "Second 1": the basic
    // second run's own top speed, accel, decel and lateral G, apart from the
    // first run's tune.*. Defaults are the values of the first floor second
    // run, so nothing changes until they are set. Speed keeps
    // the range of tune.speed. Accel and decel take up to 30 m/s^2, about
    // 3 G; the plan caps them by the current limit
    // and RunStop counts the stop deadline at that capped decel
    // (run_board.c DoArm), so a wide decel does not end the stop's brake
    // before a current-limited robot is still.
    {"second1.accel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second1.decel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second1.distance_trim", kParamF32, "permille", "-30", "30", "0",
     kParamStopped, false},
    {"second1.lateral_g", kParamF32, "g", "0.1", "4", "0.8", kParamStopped,
     true},
    {"second1.speed", kParamF32, "m_per_s", "0.05", "3", "0.8", kParamStopped,
     true},
    {"second2.accel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second2.decel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second2.distance_trim", kParamF32, "permille", "-30", "30", "0",
     kParamStopped, false},
    {"second2.lateral_g", kParamF32, "g", "0.1", "4", "0.8", kParamStopped,
     true},
    {"second2.speed", kParamF32, "m_per_s", "0.05", "3", "0.8", kParamStopped,
     true},
    {"second3.accel", kParamF32, "m_per_s2", "0.1", "30", "2", kParamStopped,
     true},
    {"second3.decel", kParamF32, "m_per_s2", "0.1", "30", "2", kParamStopped,
     true},
    {"second3.distance_trim", kParamF32, "permille", "-30", "30", "0",
     kParamStopped, false},
    {"second3.lateral_g", kParamF32, "g", "0.1", "4", "1", kParamStopped, true},
    {"second3.speed", kParamF32, "m_per_s", "0.05", "3", "1.5", kParamStopped,
     true},
    {"second4.accel", kParamF32, "m_per_s2", "0.1", "30", "4", kParamStopped,
     true},
    {"second4.decel", kParamF32, "m_per_s2", "0.1", "30", "4", kParamStopped,
     true},
    {"second4.distance_trim", kParamF32, "permille", "-30", "30", "0",
     kParamStopped, false},
    {"second4.lateral_g", kParamF32, "g", "0.1", "4", "1", kParamStopped, true},
    {"second4.speed", kParamF32, "m_per_s", "0.05", "3", "3", kParamStopped,
     true},
    {"second5.accel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second5.decel", kParamF32, "m_per_s2", "0.1", "30", "1.5", kParamStopped,
     true},
    {"second5.distance_trim", kParamF32, "permille", "-30", "30", "0",
     kParamStopped, false},
    {"second5.lateral_g", kParamF32, "g", "0.1", "4", "0.8", kParamStopped,
     true},
    {"second5.speed", kParamF32, "m_per_s", "0.05", "3", "0.8", kParamStopped,
     true},
    {"speed.jerk_max", kParamF32, "m_per_s3", "1", "1000000", "1000",
     kParamStopped, false},
    // Diagnostics still run; floor control stays on wheels.
    {"speed.source", kParamU32, "-", "0", "0", "0", kParamStopped, false},
    // First run and T: runs. 1.5 m/s2 is what every 0.8 m/s floor run used
    // (replacing the 0.6 of).
    {"tune.accel", kParamF32, "m_per_s2", "0.1", "5", "1.5", kParamStopped,
     true},
    {"tune.decel", kParamF32, "m_per_s2", "0.1", "5", "1.5", kParamStopped,
     true},
    // T: runs only: the robot's saved tuning values.
    {"tune.distance", kParamF32, "m", "0.05", "1", "0.6", kParamStopped, true},
    {"tune.distance_limit", kParamF32, "m", "0.1", "1.5", "1.5", kParamStopped,
     true},
    // "T:Line": the distance followed before braking to a stop.
    {"tune.line_distance", kParamF32, "m", "0.2", "6", "2", kParamStopped,
     true},
    // 3 m/s caps the straight-line tests; the bus voltage limits the
    // acceleration that is reachable near that speed. The default is the first
    // run speed: a fresh Flash starts the first run.
    {"tune.speed", kParamF32, "m_per_s", "0.05", "3", "0.8", kParamStopped,
     true},
    {"tune.time_limit", kParamF32, "s", "1", "8", "5", kParamStopped, true},
    {"tune.track", kParamF32, "m", "0.05", "0.3", "0.11", kParamStopped, true},
    {"tune.yaw_accel", kParamF32, "rad_per_s2", "1", "50", "30", kParamStopped,
     true},
    // 10 rad/s is 1 m/s on the R100 minimum radius of the rules.
    {"tune.yaw_rate", kParamF32, "rad_per_s", "0.1", "10", "3", kParamStopped,
     true},
    {"tune.yaw_time", kParamF32, "s", "0.1", "2", "0.5", kParamStopped, true},
    // Wheel radius of both wheels for the first run and the T: runs:
    // 27.6 mm diameter measured. Wear, squash
    // and a tyre change move it, so it is a setting, not a constant. Not
    // tune.*: that prefix is the tune-log block and its param_crc.
    {"wheel.radius", kParamF32, "m", "0.012", "0.016", "0.0138", kParamStopped,
     true}};
enum {
  kCount = sizeof(kDefinitions) / sizeof(kDefinitions[0]),
  kPreviewCount = sizeof(kPreviewDefinitions) / sizeof(kPreviewDefinitions[0]),
  kCurrentLimitIndex = 21,
  kIqLimitIndex = 24,
  kDifferIndex = 27,
  kOldTableIndex = 28,
  kRepairedIndex = 29
};
_Static_assert((int)kCount <= (int)kParamMaxCount, "Production registry limit");
_Static_assert(kPreviewCount <= 63, "Reserve legacy index63 for schema");
// Where each persisted value lives in a record, independent of name order. Rules
// (Software/tools/param_layout.json holds the same table for PC tools, and
// Tests/test_param_layout.py fails if a released row changes):
// - Append only, in ID order. An ID is never reused or given another meaning; a
//   value whose meaning changes gets a new ID and name.
// - IDs stay below index 63, which holds the layout version.
// - added names the layout version that introduced the row.
typedef struct {
  uint16_t id;
  const char* name;
  uint8_t added;
} ParamLayoutRow;
static const ParamLayoutRow kLayout[] = {
    {0, "motor.current_ki", 1},
    {1, "motor.current_kp", 1},
    {2, "motor.current_limit", 1},
    {3, "motor.iq_limit", 1},
    {4, "motor.speed_ki", 1},
    {5, "motor.speed_kp", 1},
    {6, "body.ff_gain", 2},
    {7, "body.speed_ki", 2},
    {8, "body.speed_kp", 2},
    {9, "body.yaw_ki", 2},
    {10, "body.yaw_kp", 2},
    {11, "tune.accel", 2},
    {12, "tune.decel", 2},
    {13, "tune.distance", 2},
    {14, "tune.distance_limit", 2},
    {15, "tune.speed", 2},
    {16, "tune.time_limit", 2},
    {17, "tune.track", 2},
    {18, "tune.yaw_accel", 2},
    {19, "tune.yaw_rate", 2},
    {20, "tune.yaw_time", 2},
    {21, "body.ff_drag", 2},
    {22, "body.ff_friction", 2},
    {23, "body.ff_mass", 2},
    {24, "body.ff_yaw_inertia", 2},
    {25, "motor.ff_bemf", 2},
    {26, "motor.ff_resistance", 2},
    {27, "tune.line_distance", 2},
    {28, "line.filter_time", 2},
    {29, "line.lead_limit", 2},
    {30, "line.lead_time", 2},
    {31, "line.lookahead_min", 2},
    {32, "line.max_curvature", 2},
    {33, "line.max_yaw", 2},
    // Appended in layout 2 like the line.* rows: a record saved before it
    // lacks the ID and loads with the 0.0138 default; every other value stays.
    {34, "wheel.radius", 2},
    // IDs 35 to 37 are the layout 3 marks (below). Layout 4: the
    // basic second run's values. An older image skips these unknown IDs; a
    // layout 3 record lacks them and loads their defaults.
    {38, "second1.speed", 4},
    {39, "second1.accel", 4},
    {40, "second1.decel", 4},
    {41, "second1.lateral_g", 4},
    {42, "second2.speed", 5},
    {43, "second2.accel", 5},
    {44, "second2.decel", 5},
    {45, "second2.lateral_g", 5},
    {46, "second3.speed", 5},
    {47, "second3.accel", 5},
    {48, "second3.decel", 5},
    {49, "second3.lateral_g", 5},
    {50, "second4.speed", 5},
    {51, "second4.accel", 5},
    {52, "second4.decel", 5},
    {53, "second4.lateral_g", 5},
    {54, "second5.speed", 5},
    {55, "second5.accel", 5},
    {56, "second5.decel", 5},
    {57, "second5.lateral_g", 5},
    {58, "second.current_a", 5},
    {59, "second.current_slots", 5},
    {60, "second.path_slots", 5},
    {61, "second.advanced_slots", 5},
    {62, "goal.decel_max", 6},
};
enum {
  kLayoutCount = sizeof(kLayout) / sizeof(kLayout[0]),
  kLegacyCount = 6,  // Layout V1: the rows with added == 1.
  kLayoutBeforeMarks = 35  // Rows of IDs 0..34, stored before the marks.
};
_Static_assert(kLayoutCount + 3 <= 63, "Index63 holds the layout version");
// Layout 3: SAVE also writes, at these u32
// IDs after the parameter rows, which values differed from the saving image's
// default (bit n of the low word is ID n, of the high word ID 32 + n) and that
// image's registry schema (its names, ranges and defaults). On load a value
// saved at its default takes this image's default, so a changed default is not
// hidden by an old record; a changed value keeps its saved value. A record
// without the marks (layouts 1 and 2) keeps every saved value, as before.
// Software/tools/param_layout.json lists the same IDs.
enum { kChangedLowId = 35, kChangedHighId = 36, kSavedTableId = 37 };
_Static_assert((int)kChangedLowId == (int)kLayoutBeforeMarks &&
                   kSavedTableId < 63,
               "Marks follow the layout 2 rows, below index63");
typedef struct {
  bool marks, table;
  uint32_t changed[2];
  uint32_t schema;
} LayoutMarks;
// Only a record of layout 3 or later has marks: an older one holding the same
// IDs keeps them as unknown IDs, as the image that wrote it did.
static LayoutMarks Marks(const ParamSnapshot* s, uint32_t identity) {
  LayoutMarks m = {0};
  bool low = false, high = false;
  const bool layout3 = identity >= 3U && identity <= 0xFFFFU;
  for (size_t i = 0; layout3 && i < s->count; ++i) {
    const ParamEntry* e = &s->entries[i];
    if (e->type != kParamU32) {
      continue;
    }
    if (e->index == kChangedLowId) {
      m.changed[0] = e->value.u32;
      low = true;
    } else if (e->index == kChangedHighId) {
      m.changed[1] = e->value.u32;
      high = true;
    } else if (e->index == kSavedTableId) {
      m.schema = e->value.u32;
      m.table = true;
    }
  }
  m.marks = low && high;
  return m;
}
static bool SavedChanged(const LayoutMarks* m, uint16_t id) {
  return m == NULL || ((m->changed[id / 32U] >> (id % 32U)) & 1U) != 0;
}
// Layout V1 stored a CRC-32 of the six-entry metadata at index63 instead of a
// version. Tests/param_migration_test.c recomputes it from those definitions.
static const uint32_t kLegacySchema = UINT32_C(0x707C7C98);
static bool Validate(void* context, const ParamValue* v, size_t count) {
  const bool preview = context != NULL;
  if (v == NULL || count != (preview ? kPreviewCount : kCount)) {
    return false;
  }
  const ParamDefinition* definitions =
      preview ? kPreviewDefinitions : kDefinitions;
  for (size_t i = 0; i < count; ++i) {
    if (definitions[i].type == kParamF32 && !isfinite(v[i].f32)) {
      return false;
    }
  }
  return preview ? v[17].f32 <= v[16].f32 && v[22].f32 <= v[24].f32 &&
                       v[25].f32 <= v[24].f32
                 : v[kIqLimitIndex].f32 <= v[kCurrentLimitIndex].f32;
}
bool TuningStopped(const TuningBoundary* b) {
  return b != NULL && b->outputs_disabled && !b->calibration &&
         !b->preparation && !b->running && !b->maintenance &&
         !b->pending_command;
}
ParamError TuningInit(ParamRegistry* r) {
  return ParamRegistryInit(r, kDefinitions, kCount, Validate, NULL);
}
ParamError TuningInitPreview(ParamRegistry* r) {
  return ParamRegistryInit(r, kPreviewDefinitions, kPreviewCount, Validate,
                           (void*)kPreviewDefinitions);
}
size_t TuningCount(const ParamRegistry* r) {
  return r != NULL && r->initialized ? r->count : 0;
}
uint32_t TuningLegacySchema(void) { return kLegacySchema; }
static const ParamDefinition* LayoutDefinition(const ParamLayoutRow* row,
                                               size_t* position) {
  for (size_t i = 0; i < kCount; ++i) {
    if (strcmp(kDefinitions[i].name, row->name) == 0) {
      *position = i;
      return &kDefinitions[i];
    }
  }
  return NULL;
}
static const ParamLayoutRow* LayoutRow(uint16_t id) {
  for (size_t i = 0; i < kLayoutCount; ++i) {
    if (kLayout[i].id == id) {
      return &kLayout[i];
    }
  }
  return NULL;
}
// exactly the six f32 values, at the indices that became their fixed IDs.
static bool LegacyLayout(const ParamSnapshot* s, size_t* low_count) {
  size_t low = 0;
  bool exact = true;
  for (size_t i = 0; i < s->count; ++i) {
    const ParamEntry* e = &s->entries[i];
    if (e->index < 63U) {
      exact = exact && e->index == low && e->type == kParamF32;
      ++low;
    }
  }
  *low_count = low;
  return exact && low == kLegacyCount;
}
// Layout 2 and later (a later one only appends IDs this image skips).
static bool KnownIdentity(uint32_t identity) {
  return identity == kLegacySchema || (identity >= 2U && identity <= 0xFFFFU);
}
static bool InRange(const ParamDefinition* d, ParamValue value) {
  ParamValue minimum, maximum;
  if (ParamParseValue(d->type, d->minimum, &minimum) != kParamOk ||
      ParamParseValue(d->type, d->maximum, &maximum) != kParamOk) {
    return false;
  }
  if (d->type == kParamU32) {
    return value.u32 >= minimum.u32 && value.u32 <= maximum.u32;
  }
  return d->type == kParamF32 && value.f32 >= minimum.f32 &&
         value.f32 <= maximum.f32;
}
// Fixed IDs: a name this record lacks keeps its default, an ID this firmware
// does not know is skipped, and one bad value costs only that value. Entries at
// index63 and above have no row. With marks, a value saved at its default keeps
// this image's default; marks NULL takes every saved value. False only for a
// corrupt defaults table.
static bool LayoutValues(const ParamSnapshot* s, uint32_t identity,
                         const LayoutMarks* marks, ParamValue values[kCount],
                         uint32_t* repaired) {
  for (size_t i = 0; i < kCount; ++i) {
    if (ParamParseValue(kDefinitions[i].type, kDefinitions[i].default_value,
                        &values[i]) != kParamOk) {
      return false;
    }
  }
  *repaired = 0;
  // The earlier layout 5 used Second 5 as a fast basic slot. A record
  // without ID 61 must take the new defaults for that slot before it may
  // select advanced, even if its old values were explicitly changed.
  bool has_advanced_slots = false;
  for (size_t i = 0; i < s->count; ++i) {
    if (s->entries[i].index == 61U) {
      has_advanced_slots = true;
      break;
    }
  }
  for (size_t i = 0; i < s->count; ++i) {
    const ParamEntry* e = &s->entries[i];
    const ParamLayoutRow* row = LayoutRow(e->index);
    size_t position = 0;
    const ParamDefinition* d =
        row != NULL ? LayoutDefinition(row, &position) : NULL;
    if (d == NULL || (identity != kLegacySchema && row->added > identity)) {
      continue;
    }
    if (e->type != d->type || !InRange(d, e->value)) {
      ++*repaired;
      continue;
    }
    if (SavedChanged(marks, e->index)) {
      if (!has_advanced_slots && e->index >= 54U && e->index <= 57U) {
        continue;
      }
      values[position] = e->value;
      if (!has_advanced_slots && e->index == 59U) {
        values[position].u32 &= ~(UINT32_C(1) << (kTuningSecondSlots - 1U));
      }
      // Layout 4 shared Second 1's settings with Second 2. Copy the four
      // retained values using the corresponding fixed IDs (38..41 -> 42..45).
      if (identity == 4U && e->index >= 38U && e->index <= 41U) {
        const ParamLayoutRow* second = LayoutRow(e->index + 4U);
        size_t second_position;
        if (second != NULL && LayoutDefinition(second, &second_position)) {
          values[second_position] = e->value;
        }
      }
    }
  }
  return true;
}
// The values a record loads as. Every saved value decides whether the record
// is read at all, exactly as before the marks (so SAVE replaces only what it
// replaced before). Then the marks pick this image's default for a value saved
// at its default; if that makes a pair conflict (a new default against a
// changed saved value), every saved value stays. False refuses the record.
static bool ResolveValues(const ParamSnapshot* s, uint32_t identity,
                          ParamValue values[kCount], uint32_t* repaired,
                          LayoutMarks* marks) {
  *marks = Marks(s, identity);
  if (!LayoutValues(s, identity, NULL, values, repaired) ||
      !Validate(NULL, values, kCount)) {
    return false;
  }
  if (!marks->marks) {
    return true;
  }
  ParamValue mixed[kCount];
  uint32_t mixed_repaired;
  if (LayoutValues(s, identity, marks, mixed, &mixed_repaired) &&
      Validate(NULL, mixed, kCount)) {
    memcpy(values, mixed, sizeof(mixed));
    *repaired = mixed_repaired;
  }
  return true;
}
static uint32_t SavedTableSchema(const ParamRegistry* r) {
  // Layout 4 previously stamped every UART row, including the three
  // read-only counters. Map its persisted-only CRC (F459B60A) to the
  // released stamp (9976D4E7) while excluding all RAM-only definitions.
  return r->persist_schema ^ UINT32_C(0x6D2F62ED);
}
static bool AtDefault(size_t position, ParamValue value) {
  ParamValue initial;
  return ParamParseValue(kDefinitions[position].type,
                         kDefinitions[position].default_value,
                         &initial) == kParamOk &&
         initial.u32 == value.u32;
}
// SAVE may replace only what LOAD can read. A record LOAD refuses keeps the
// values that were saved, so SAVE must not overwrite them with RAM defaults; the
// way out is deliberate (design 3.2): archive the image, then erase or rewrite.
bool TuningLayoutAccepts(void* context, uint32_t identity,
                         const ParamSnapshot* stored) {
  (void)context;
  size_t low;
  if (stored == NULL || !KnownIdentity(identity) ||
      (identity == kLegacySchema && !LegacyLayout(stored, &low))) {
    return false;
  }
  ParamValue values[kCount];
  uint32_t repaired;
  LayoutMarks marks;
  return ResolveValues(stored, identity, values, &repaired, &marks);
}
ParamError TuningLayoutDecode(void* context, uint32_t identity,
                              ParamSnapshot* snapshot) {
  const ParamRegistry* r = context;
  if (r == NULL || !r->initialized || snapshot == NULL ||
      r->definitions != kDefinitions) {
    return kParamValidation;
  }
  size_t low;
  if (!KnownIdentity(identity) ||
      (identity == kLegacySchema && !LegacyLayout(snapshot, &low))) {
    return kParamSchema;
  }
  ParamValue values[kCount];
  uint32_t repaired;
  LayoutMarks marks;
  // A pair of individually legal values can still conflict: refuse the record
  // rather than guess which one is wrong.
  if (!ResolveValues(snapshot, identity, values, &repaired, &marks)) {
    return kParamValidation;
  }
  size_t count = 0;
  uint32_t differ = 0;
  for (size_t i = 0; i < kCount; ++i) {
    if (kDefinitions[i].persist) {
      differ += AtDefault(i, values[i]) ? 0U : 1U;
      snapshot->entries[count++] =
          (ParamEntry){.index = (uint16_t)i,
                       .type = kDefinitions[i].type,
                       .value = values[i]};
    }
  }
  snapshot->count = count;
  snapshot->schema = r->schema;
  const uint32_t old_table =
      marks.table && marks.schema == SavedTableSchema(r) ? 0U : 1U;
  snapshot->diagnostic_count = 3;
  snapshot->diagnostics[0] = (ParamEntry){
      .index = kDifferIndex, .type = kParamU32, .value.u32 = differ};
  snapshot->diagnostics[1] = (ParamEntry){
      .index = kOldTableIndex, .type = kParamU32, .value.u32 = old_table};
  snapshot->diagnostics[2] = (ParamEntry){
      .index = kRepairedIndex, .type = kParamU32, .value.u32 = repaired};
  return kParamOk;
}
ParamError TuningLayoutEncode(const ParamRegistry* r, ParamSnapshot* snapshot) {
  if (r == NULL || !r->initialized || snapshot == NULL ||
      r->definitions != kDefinitions) {
    return kParamValidation;
  }
  // Entries go in ID order (the journal refuses any other): rows 0..34, the
  // marks 35..37, then the layout 4 rows from 38.
  ParamEntry rows[kLayoutCount];
  uint32_t changed[2] = {0, 0};
  for (size_t i = 0; i < kLayoutCount; ++i) {
    size_t position = 0;
    const ParamDefinition* d = LayoutDefinition(&kLayout[i], &position);
    if (d == NULL || !d->persist) {
      return kParamValidation;
    }
    const uint16_t id = kLayout[i].id;
    rows[i] = (ParamEntry){
        .index = id, .type = d->type, .value = r->values[position]};
    if (!AtDefault(position, r->values[position])) {
      changed[id / 32U] |= UINT32_C(1) << (id % 32U);
    }
  }
  const ParamEntry marks[3] = {
      {.index = kChangedLowId, .type = kParamU32, .value.u32 = changed[0]},
      {.index = kChangedHighId, .type = kParamU32, .value.u32 = changed[1]},
      {.index = kSavedTableId,
       .type = kParamU32,
       .value.u32 = SavedTableSchema(r)}};
  size_t count = 0;
  for (size_t i = 0; i < kLayoutBeforeMarks; ++i) {
    snapshot->entries[count++] = rows[i];
  }
  for (size_t i = 0; i < 3U; ++i) {
    snapshot->entries[count++] = marks[i];
  }
  for (size_t i = kLayoutBeforeMarks; i < kLayoutCount; ++i) {
    snapshot->entries[count++] = rows[i];
  }
  snapshot->count = count;
  snapshot->diagnostic_count = 0;
  return kParamOk;
}
static ParamError Ready(const ParamRegistry* r, const TuningBoundary* b) {
  if (!TuningStopped(b)) {
    return kParamState;
  }
  if (r == NULL || !r->initialized ||
      (r->definitions != kDefinitions &&
       r->definitions != kPreviewDefinitions) ||
      !Validate(r->context, r->values, r->count)) {
    return kParamValidation;
  }
  return kParamOk;
}
static ParamError Capture(const ParamRegistry* r, const char* const* names,
                          size_t count, float* values) {
  for (size_t i = 0; i < count; ++i) {
    ParamValue value;
    uint32_t generation;
    ParamError e = ParamRegistryGet(r, names[i], &value, &generation);
    if (e != kParamOk) {
      return e;
    }
    if (!isfinite(value.f32)) {
      return kParamValidation;
    }
    values[i] = value.f32;
  }
  return kParamOk;
}
ParamError TuningCaptureSecond(const ParamRegistry* r, unsigned slot,
                               TuningSecondSlot* out) {
  if (r == NULL || !r->initialized || r->definitions != kDefinitions ||
      out == NULL || slot == 0U || slot > kTuningSecondSlots) {
    return kParamValidation;
  }
  static const char* const names[kTuningSecondSlots][5] = {
      {"second1.speed", "second1.accel", "second1.decel", "second1.lateral_g",
       "second1.distance_trim"},
      {"second2.speed", "second2.accel", "second2.decel", "second2.lateral_g",
       "second2.distance_trim"},
      {"second3.speed", "second3.accel", "second3.decel", "second3.lateral_g",
       "second3.distance_trim"},
      {"second4.speed", "second4.accel", "second4.decel", "second4.lateral_g",
       "second4.distance_trim"},
      {"second5.speed", "second5.accel", "second5.decel", "second5.lateral_g",
       "second5.distance_trim"},
  };
  const uint32_t bit = UINT32_C(1) << (slot - 1U);
  float values[5];
  ParamError e = Capture(r, names[slot - 1U], 5, values);
  if (e != kParamOk) {
    return e;
  }
  ParamValue path, advanced, current_slots, current, cross_correction;
  ParamValue curve_derate, cross_total, path_gain, line_fallback, cross_pose;
  ParamValue marker_anchor, follow_window, speed_margin, line_anchor;
  ParamValue speed_window_scale, curve_spread, curve_scale;
  ParamValue path_curvature, yaw_limit;
  ParamValue corner_gap, corner_kmax, corner_x_after, corner_x_delta;
  ParamValue corner_before;
  uint32_t generation;
  if (ParamRegistryGet(r, "second.path_slots", &path, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.advanced_slots", &advanced, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.current_slots", &current_slots,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.current_a", &current, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.cross_correction", &cross_correction,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.curve_derate", &curve_derate, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.cross_total_mm", &cross_total, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.path_gain", &path_gain, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.path_curvature", &path_curvature,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.yaw_limit", &yaw_limit, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.line_fallback", &line_fallback,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.cross_pose", &cross_pose, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.marker_anchor", &marker_anchor,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.follow_window", &follow_window,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.speed_margin", &speed_margin, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.speed_window_scale", &speed_window_scale,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.curve_spread", &curve_spread, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.curve_scale", &curve_scale, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.line_anchor", &line_anchor, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.corner_gap_mm", &corner_gap, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.corner_before_mm", &corner_before,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.corner_kmax", &corner_kmax, &generation) !=
          kParamOk ||
      ParamRegistryGet(r, "second.corner_x_after_mm", &corner_x_after,
                       &generation) != kParamOk ||
      ParamRegistryGet(r, "second.corner_x_delta", &corner_x_delta,
                       &generation) != kParamOk) {
    return kParamNotFound;
  }
  *out = (TuningSecondSlot){
      .speed_m_s = values[0],
      .accel_m_s2 = values[1],
      .decel_m_s2 = values[2],
      .lateral_g = values[3],
      .distance_trim_permille = values[4],
      .current_override_a = (current_slots.u32 & bit) ? current.f32 : 0,
      .path = (path.u32 & bit) != 0U,
      .advanced = (advanced.u32 & bit) != 0U,
      .cross_correction = cross_correction.u32 != 0U,
      .cross_total_m = (float)cross_total.u32 * .001f,
      .curve_derate = curve_derate.u32 != 0U,
      .path_line_gain = path_gain.f32,
      .path_curvature_limit_per_m = path_curvature.f32,
      .yaw_limit_rad_s = yaw_limit.f32,
      .line_fallback = (uint8_t)line_fallback.u32,
      .cross_pose = (uint8_t)cross_pose.u32,
      .marker_anchor = marker_anchor.u32 != 0U,
      .line_anchor = line_anchor.u32 != 0U,
      .corner_config = {.isolation_mm = corner_gap.u32,
                        .before_m = (float)corner_before.u32 * .001f,
                        .before_per_m = corner_kmax.f32,
                        .after_m = (float)corner_x_after.u32 * .001f,
                        .after_per_m = corner_x_delta.f32},
      .follow_window_m = (float)follow_window.u32 * .001f,
      .speed_margin_per_m = (float)speed_margin.u32 * .001f,
      .speed_window_reduction_pct = (uint8_t)(100U - speed_window_scale.u32),
      .curve_spread_mm = curve_spread.u32,
      .curve_scale = curve_scale.f32};
  return kParamOk;
}
ParamError TuningApplyMotor(const ParamRegistry* r, const TuningBoundary* b,
                            MotorBenchConfig* c) {
  const ParamError e = Ready(r, b);
  if (e != kParamOk) {
    return e;
  }
  if (c == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {
      "motor.current_ki", "motor.current_kp", "motor.current_limit",
      "motor.iq_limit",   "motor.speed_ki",   "motor.speed_kp"};
  float values[6];
  const ParamError captured = Capture(r, kNames, 6, values);
  if (captured != kParamOk) {
    return captured;
  }
  if (r->definitions == kDefinitions) {
    static const char* const kFeedforward[] = {"motor.ff_bemf",
                                               "motor.ff_resistance"};
    float feedforward[2];
    const ParamError ff = Capture(r, kFeedforward, 2, feedforward);
    if (ff != kParamOk) {
      return ff;
    }
    c->ff_bemf_v_s_per_rad = feedforward[0];
    c->ff_resistance_ohm = feedforward[1];
    ParamValue two_phase;
    uint32_t generation;
    const ParamError mode =
        ParamRegistryGet(r, "pwm.two_phase", &two_phase, &generation);
    if (mode != kParamOk) {
      return mode;
    }
    c->run_two_phase = two_phase.u32 != 0U;
  }
  c->foc.ki_v_per_as = values[0];
  c->foc.kp_v_per_a = values[1];
  c->foc.current_limit_a = values[2];
  c->iq_limit_a = values[3];
  c->speed_ki = values[4];
  c->speed_kp = values[5];
  return kParamOk;
}
ParamError TuningApplyVelocity(const ParamRegistry* r, const TuningBoundary* b,
                               VelocityConfig* c) {
  const ParamError e = Ready(r, b);
  if (e != kParamOk) {
    return e;
  }
  if (c == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {"body.ff_gain", "body.speed_ki",
                                       "body.speed_kp", "body.yaw_ki",
                                       "body.yaw_kp"};
  float values[5];
  const ParamError captured = Capture(r, kNames, 5, values);
  if (captured != kParamOk) {
    return captured;
  }
  c->feedforward_gain = values[0];
  c->speed_ki = values[1];
  c->speed_kp = values[2];
  c->yaw_ki = values[3];
  c->yaw_kp = values[4];
  return kParamOk;
}
#if HUIYA_TUNING_ENABLED
ParamError TuningCaptureRun(const ParamRegistry* r, TuneParams* p) {
  if (r == NULL || !r->initialized || r->definitions != kDefinitions ||
      p == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {
      "body.ff_gain",        "body.speed_ki",       "body.speed_kp",
      "body.yaw_ki",         "body.yaw_kp",         "motor.iq_limit",
      "tune.accel",          "tune.decel",          "tune.distance",
      "tune.distance_limit", "tune.speed",          "tune.time_limit",
      "tune.track",          "tune.yaw_accel",      "tune.yaw_rate",
      "tune.yaw_time",       "body.ff_drag",        "body.ff_friction",
      "body.ff_mass",        "body.ff_yaw_inertia", "tune.line_distance",
      "line.filter_time",    "line.lead_limit",     "line.lead_time",
      "line.lookahead_min",  "line.max_curvature",  "line.max_yaw",
      "wheel.radius"};
  float v[sizeof(kNames) / sizeof(kNames[0])];
  const ParamError captured =
      Capture(r, kNames, sizeof(kNames) / sizeof(kNames[0]), v);
  if (captured != kParamOk) {
    return captured;
  }
  *p = (TuneParams){.ff_gain = v[0],
                    .speed_ki = v[1],
                    .speed_kp = v[2],
                    .yaw_ki = v[3],
                    .yaw_kp = v[4],
                    .iq_limit_a = v[5],
                    .accel = v[6],
                    .decel = v[7],
                    .distance = v[8],
                    .distance_limit = v[9],
                    .speed = v[10],
                    .time_limit = v[11],
                    .track = v[12],
                    .yaw_accel = v[13],
                    .yaw_rate = v[14],
                    .yaw_time = v[15],
                    .ff_drag = v[16],
                    .ff_friction = v[17],
                    .ff_mass = v[18],
                    .ff_yaw_inertia = v[19],
                    .line_distance = v[20],
                    .line_filter_time = v[21],
                    .line_lead_limit = v[22],
                    .line_lead_time = v[23],
                    .line_lookahead_min = v[24],
                    .line_max_curvature = v[25],
                    .line_max_yaw = v[26],
                    .wheel_radius = v[27]};
  return kParamOk;
}
#endif
ParamError TuningApplySecond(const ParamRegistry* r, const TuningBoundary* b,
                             RoutePlanConfig* c) {
  const ParamError e = Ready(r, b);
  if (e != kParamOk) {
    return e;
  }
  if (c == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {
      "second.accel",         "second.decel",     "second.finish_speed",
      "second.lateral_accel", "second.max_speed", "second.start_speed"};
  float values[6];
  const ParamError captured = Capture(r, kNames, 6, values);
  if (captured != kParamOk) {
    return captured;
  }
  c->accel_m_s2 = values[0];
  c->decel_m_s2 = values[1];
  c->finish_speed_m_s = values[2];
  c->lateral_accel_m_s2 = values[3];
  c->max_speed_m_s = values[4];
  c->start_speed_m_s = values[5];
  return kParamOk;
}
ParamError TuningApplyLine(const ParamRegistry* r, const TuningBoundary* b,
                           LineFollowConfig* c, LineResponseConfig* response) {
  const ParamError e = Ready(r, b);
  if (e != kParamOk) {
    return e;
  }
  if (c == NULL || response == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {
      "line.filter_time",   "line.lead_limit",    "line.lead_time",
      "line.lookahead_min", "line.max_curvature", "line.max_yaw"};
  float values[6];
  const ParamError captured = Capture(r, kNames, 6, values);
  if (captured != kParamOk) {
    return captured;
  }
  response->filter_time_s = values[0];
  response->max_lead_per_m = values[1];
  response->lead_time_s = values[2];
  c->min_lookahead_m = values[3];
  c->max_curvature_per_m = values[4];
  c->max_yaw_rad_s = values[5];
  return kParamOk;
}
ParamError TuningApplyFirst(const ParamRegistry* r, const TuningBoundary* b,
                            SpeedProfileConfig* c, float* speed) {
  const ParamError e = Ready(r, b);
  if (e != kParamOk) {
    return e;
  }
  if (c == NULL || speed == NULL) {
    return kParamValidation;
  }
  static const char* const kNames[] = {"first.accel", "first.decel",
                                       "first.speed"};
  float values[3];
  const ParamError captured = Capture(r, kNames, 3, values);
  if (captured != kParamOk) {
    return captured;
  }
  c->accel_m_s2 = values[0];
  c->decel_m_s2 = values[1];
  *speed = values[2];
  return kParamOk;
}
