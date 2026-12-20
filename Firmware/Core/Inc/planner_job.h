#ifndef HUIYA_CORE_INC_PLANNER_JOB_H_
#define HUIYA_CORE_INC_PLANNER_JOB_H_

#include "route_follow.h"
#include "route_guard.h"
#include "route_opt.h"
#include "route_width.h"

enum { kPlannerJobMaxDeadlineUs = 15000000, kPlannerJobMaxWorkBudget = 65536 };
// Geometric phases in order: optical path, follow
// density begin/run, original retime begin/run/metrics, width begin/run,
// candidate retime begin/run/metrics, visibility begin/run. Basic uses phase 0
// only.
enum { kPlannerJobPhases = 13 };
typedef enum {
  kPlannerJobBasic,
  kPlannerJobPath,
  kPlannerJobAdvanced
} PlannerJobMode;
typedef enum {
  kPlannerJobIdle,
  kPlannerJobRunning,
  kPlannerJobDone,
  kPlannerJobFailed,
  kPlannerJobCancelled,
  kPlannerJobStatuses  // Count, not a status (the ack's bit width checks it).
} PlannerJobStatus;
typedef enum {
  kPlannerJobNoReason,
  kPlannerJobConfiguration,
  kPlannerJobUnsupported,
  kPlannerJobNotStopped,
  kPlannerJobClock,
  kPlannerJobDeadline,
  kPlannerJobInput,
  kPlannerJobUserCancel,
  // The record is too dense for the follower's search window
  // (RouteFollowCheckBudget; Simulator record_density_not_eligible).
  kPlannerJobDensity,
  // No visibility plan (RouteGuardPlanBuild) for the final advanced path.
  kPlannerJobVisibility,
  kPlannerJobReasons  // Count, not a reason; add new reasons above it.
} PlannerJobReason;
typedef struct {
  RoutePlanConfig speed;
  size_t work_budget;
  uint32_t deadline_us;
  PlannerJobMode mode;
} PlannerJobConfig;
// Planner version. Raise it whenever the same record and settings can
// publish a different plan, path, shifts or visibility plan.
// 2: straight lines around Start, Goal and crossings.
// 3: the speed table holds the limits without the acceleration.
// 4: the speed table holds the wheel current that turning the body takes.
// 
enum { kPlannerJobVersion = 4, kPlannerJobIdentityBytes = 16 };
// What a published plan was computed from. Work budget and deadline do
// not change the result and are not part of it. A plan may be reused only
// when PlannerJobIdentitySame holds.
typedef struct {
  uint32_t record_id;     // RunRecord.fingerprint (RFP2); 0 = unknown record.
  uint32_t mode;          // PlannerJobMode.
  uint32_t config_crc32;  // CRC-32 of the settings, see PlannerJobIdentityOf.
  uint32_t version;       // kPlannerJobVersion.
  bool valid;
} PlannerJobIdentity;
// Pure. config_crc32 folds explicit little-endian words (float bits), never
// struct bytes: RoutePlanConfig fields in declaration order, omitting the
// optional missed-Start cap when zero. Advanced then adds all
// RouteSmoothConfig fields in declaration order and x_m, y_m of
// the 16 sensor channels (the visibility geometry). Path folds the speed
// fields only. Invalid (all zero) for Basic (no identity, always rebuilt),
// any other mode value, or a needed input NULL.
PlannerJobIdentity PlannerJobIdentityOf(uint32_t record_id, PlannerJobMode mode,
                                        const RoutePlanConfig* speed,
                                        const RouteSmoothConfig* shape,
                                        const LineProcessConfig* sensors);
// True only for two valid identities of a known record (record_id nonzero)
// with equal record, mode, settings CRC and version.
bool PlannerJobIdentitySame(const PlannerJobIdentity* a,
                            const PlannerJobIdentity* b);
// record_id, mode, config_crc32, version as little-endian u32 (16 bytes).
void PlannerJobIdentityEncode(const PlannerJobIdentity* identity,
                              uint8_t out[kPlannerJobIdentityBytes]);
typedef struct {
  RoutePathPoint* path_points;
  RoutePathShift* shifts;
  RoutePlanPoint* plan_points;
  float* event_progress_m;
  uint8_t* visibility;  // Advanced only, point_capacity bytes.
  size_t point_capacity, event_capacity;
} PlannerJobWorkspace;
typedef struct {
  union {
    RoutePlanBuilder builder;
    RoutePathBuilder path_builder;
    RouteFollowBudgetCheck density;
    RouteRetimeBuilder retime_builder;
    RouteWidthBuilder width_builder;
    RouteGuardPlanBuilder guard_builder;
  };
  RoutePlan candidate;
  RoutePath candidate_path;
  RouteOptResult candidate_result;
  RouteGuardPlan candidate_guard;
  RoutePlan* output;
  RoutePath* output_path;
  RouteOptResult* output_result;
  RouteGuardPlan* output_guard;
  PlannerJobConfig config;
  RouteSmoothConfig shape;
  LineProcessConfig sensors;
  PlannerJobWorkspace workspace;
  // Inputs of this job (path and advanced). valid only while status is Done,
  // set in the same Step as the publication; cleared on failure or cancel.
  // Cancel does nothing to a Done job: a caller that discards a published
  // plan must clear this too (as PlanBench's ClearPlan does).
  PlannerJobIdentity identity;
  uint64_t started_us, last_us;
  size_t steps, last_work, total_work, index;
  // Work charged to each internal phase.
  size_t phase_work[kPlannerJobPhases];
  float metric_speed_m_s;  // Reached at the last point of a metrics phase.
  unsigned phase;
  PlannerJobStatus status;
  PlannerJobReason reason;
  bool pending_publish, geometric, path_only;
} PlannerJob;

// Diagnostic/background job only, no UART-v1/Flash/output operations. Caller
// owns exclusive immutable input and independent output buffers. Basic uses
// exactly the production RoutePlan builder. This entry rejects other modes.
// Basic carries no identity (identity.valid stays false; it is cheap to
// rebuild).
// now_us is an externally extended monotonic acquisition clock (DWT wrapping
// must be accounted for by the adapter). deadline is explicit, 1..15,000,000us;
// it is a cancellation bound, not a claim that hardware meets the target.
bool PlannerJobBegin(PlannerJob* job, RoutePlan* output,
                     const RouteRecord* record, const PlannerJobConfig* config,
                     RoutePlanPoint* points, size_t capacity, uint64_t now_us,
                     bool outputs_disabled);
// Advanced width mode: real optical reconstruction, follow-density check,
// original retime/metrics, width optimization, candidate retime/metrics, then
// the visibility plan of the final (shifted) path from shape and sensors.
// Preserves the production constraints and output, with the same aggregate
// work budget for every pass. Config.mode must be Advanced and
// shape.body_width_m must be nonzero; legacy disc mode explicitly rejects.
// Unusable sensor/body geometry fails at Begin with kPlannerJobVisibility.
// sensors is copied. All workspace buffers are caller-owned and independent.
// Path/result/plan/guard are published together only after success; the
// published guard refers to output_path and workspace.visibility.
// record_id is the record's RunRecord.fingerprint; it only labels the plan
// (job->identity) and is not checked against record. Caller contract:
// pass the nonzero fingerprint of a complete record and do not change the
// record until the job ends; a plan is reused only by that label. One
// workspace serves one job: never give the same buffers to two jobs
// (PlannerTask owns the normal image's, PlanBench its own image's).
bool PlannerJobBeginWidth(PlannerJob* job, RoutePlan* output,
                          RoutePath* output_path, RouteOptResult* output_result,
                          RouteGuardPlan* output_guard,
                          const RouteRecord* record, uint32_t record_id,
                          const PlannerJobConfig* config,
                          const RouteSmoothConfig* shape,
                          const LineProcessConfig* sensors,
                          const PlannerJobWorkspace* workspace, uint64_t now_us,
                          bool outputs_disabled);
// Optical path, follow-density check, geometric speed plan without changing
// geometry. shifts and visibility are unused and may be NULL. Publishes
// path/plan together, without an Opt result. record_id as in BeginWidth.
bool PlannerJobBeginPath(PlannerJob* job, RoutePlan* output,
                         RoutePath* output_path, const RouteRecord* record,
                         uint32_t record_id, const PlannerJobConfig* config,
                         const PlannerJobWorkspace* workspace, uint64_t now_us,
                         bool outputs_disabled);
// Checks deadline/stopped state before every bounded slice. Completion is
// published on a subsequent call with a fresh post-work clock reading, so the
// final slice cannot publish after an unobserved deadline overrun.
PlannerJobStatus PlannerJobStep(PlannerJob* job, uint64_t now_us,
                                bool outputs_disabled);
void PlannerJobCancel(PlannerJob* job);

#endif  // HUIYA_CORE_INC_PLANNER_JOB_H_
