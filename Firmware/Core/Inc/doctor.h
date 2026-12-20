// Supervisor decisions. Portable. Decides the stops
// FOC no longer judges (run time, ground command, battery) and, by the user's
// rule that a passing failure recovers and only seconds of failed recovery
// become fatal, the fatal mask. Also counts how its view of each run compares
// with how the run ended.
#ifndef HUIYA_CORE_INC_DOCTOR_H_
#define HUIYA_CORE_INC_DOCTOR_H_
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kDoctorItemImu = 0,
  kDoctorItemOptical,
  kDoctorItemBattery,
  kDoctorItemOled,
  // The primary run record's return expired (run_record_state.h): fatal at
  // once and never cleared, not even by a pause.
  kDoctorItemRecord,
  kDoctorItemCount
} DoctorItem;

// How the run that just ended was stopped by the existing paths.
typedef enum {
  kDoctorStopNormal = 0,  // No fault: run time, distance or an operator stop.
  kDoctorStopFoc,         // FOC self protection; the doctor does not own it.
  kDoctorStopSupervised,  // Battery or sensors: what the doctor will own.
  kDoctorStopOther,       // Command or configuration, not a health decision.
} DoctorStopClass;

// What the board must do now; repeated while the condition lasts. Only
// BatteryLow may brake: a
// valid, fresh reading under min_bus_v. Every other verdict cuts the output.
typedef enum {
  kDoctorVerdictNone = 0,
  kDoctorVerdictRunTime,
  kDoctorVerdictGround,
  kDoctorVerdictBattery,     // Invalid, stale or over max_bus_v: cut.
  kDoctorVerdictBatteryLow,  // Valid and fresh under min_bus_v: brake.
  kDoctorVerdictCount
} DoctorVerdict;

typedef struct {
  uint32_t fatal_after_ms;       // Failed recovery this long would be fatal.
  uint32_t imu_max_age_ms;       // Newer samples are healthy.
  uint32_t optical_max_age_ms;   // Only while the optics are demanded.
  uint32_t battery_max_age_ms;   // While driving: FOC's 300 ms.
  uint32_t battery_idle_age_ms;  // While not driving.
  float min_bus_v, max_bus_v;    // While driving.
} DoctorConfig;

typedef struct {
  uint32_t now_ms;  // Wraps; only differences are used.
  bool driving;     // Motor active in its run phase.
  DoctorStopClass stop_class;  // Read when driving falls.
  bool imu_ready;
  bool acquisition_paused;  // Sensors stopped on purpose for motor maintenance.
  bool oled_ready;
  uint32_t imu_age_ms;
  bool optical_enabled;
  uint32_t optical_age_ms;
  bool battery_valid;
  uint32_t battery_age_ms;
  float battery_v;
  bool run_active;      // Outputs may be live.
  bool battery_judged;  // Output stage live in a mode with a battery limit.
  // A first or second run with both wheels in the run phase:
  // the 6.5 to 8.6 V range is recorded, not judged. Validity, age and a
  // positive, finite reading are still judged.
  bool floor_run;
  bool ground_stale;
  uint32_t run_elapsed_us, run_limit_us;
  // The battery judged in a run, its age on the clock of the run time.
  bool run_battery_valid;
  float run_battery_v;
  uint32_t run_battery_age_us;
  // the floor run carries over a reading that was read but not
  // a positive finite voltage (MotorBoardSupervisorView.bus_invalid).
  bool run_battery_invalid;
  bool record_fatal;  // RunRecordStateFatal: latched until power-off.
} DoctorInput;

typedef struct {
  uint32_t fail_events;  // Healthy to failing.
  uint32_t recoveries;   // Failing to healthy.
  uint32_t would_fatal;  // Failing reached fatal_after_ms.
  uint32_t fail_ms_max;  // Longest failure so far.
} DoctorItemStatus;

typedef struct {
  DoctorItemStatus item[kDoctorItemCount];
  uint32_t steps;
  uint32_t failing_mask;     // Bit per DoctorItem, now.
  uint32_t fatal_mask;       // Bit per DoctorItem, kept until power-off.
  uint32_t would_abort;      // Runs in which the doctor would have stopped.
  uint32_t runs;             // Driving periods that ended.
  uint32_t foc_stops;        // Stopped by FOC self protection.
  uint32_t agree;            // Both stopped the run for a supervised reason.
  uint32_t existing_only;    // Existing path stopped; the doctor saw nothing.
  uint32_t doctor_only;      // The doctor would have stopped; nothing did.
  uint32_t policy_differs;   // Existing path stopped; the doctor would recover.
  uint32_t unobserved_stops; // A fault appeared with no run phase seen before it.
  uint32_t verdicts[kDoctorVerdictCount];  // Steps that returned each verdict.
} DoctorStatus;

typedef struct {
  DoctorConfig config;
  DoctorStatus status;
  DoctorVerdict verdict;  // From the last step.
  uint32_t since_ms[kDoctorItemCount];
  bool armed[kDoctorItemCount];    // Seen healthy once: start-up is no failure.
  bool failing[kDoctorItemCount];
  bool fatal[kDoctorItemCount];
  bool started;
  uint32_t start_ms;
  bool was_driving;
  bool stop_seen;
  bool abort_this_run;
  bool failing_this_run;
} Doctor;

/* Age of the optical pairs as the supervisor judges it: the
   LED runs only while a consumer demands the optics, so the age counts only
   then, from the later of the demand's start and the last completed pair. A
   new demand (a changed demands count) restarts it even when the off between
   two demands was never seen; 0 while not demanded. */
typedef struct {
  bool enabled;
  uint32_t demands, completed, since_ms;
} DoctorOpticalClock;
uint32_t DoctorOpticalAge(DoctorOpticalClock* clock, bool enabled,
                          uint32_t demands, uint32_t completed,
                          uint32_t now_ms);

void DoctorInit(Doctor* doctor, const DoctorConfig* config);
void DoctorStep(Doctor* doctor, const DoctorInput* input);
#endif  // HUIYA_CORE_INC_DOCTOR_H_
