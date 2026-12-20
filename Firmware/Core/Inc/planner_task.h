// The planner owner run by plannerTask.
// It holds the one PlannerJob, its one workspace and the published plan, and
// takes commands from the background through a mailbox:
//
//   background (Low 8)                       plannerTask (7)
//   PlannerTaskRequest: claim kIdlePlan,     PlannerTaskSlice: take the newest
//     copy the request, post Plan             command; Plan compares the
//   PlannerTaskDrop: post Drop, or drop       identity BEFORE any Begin and
//     at once while plannerTask is idle       keeps an equal plan; otherwise
//   PlannerTaskPoll: release kIdlePlan        drops, Begins, then one bounded
//     once the last command settled           Step per slice; publishes ack
//   PlannerTaskStartRun: a run start
//     cancels a plan in progress
//
// Plan: path and advanced keep the published plan when its identity
// equals the request's (PlannerJobIdentitySame; record_id, mode, settings
// CRC, version). Begin is never called then, since Begin zeroes the outputs.
// Basic carries no identity and is always rebuilt.
//
// Drop is the only way a plan is discarded or overwritten: it cancels a
// running job and clears the plan, path, result, guard and identity
// together, so "no plan with a valid identity" never exists. A Begin always
// follows a drop.
//
// Threads: every function except PlannerTaskSlice is for the background task
// only (one caller). The request is written only while kIdlePlan is free,
// before the command that carries it (release), and plannerTask reads it
// after taking that command (acquire). The ack word is written by
// plannerTask after its last write of a command, and by a background drop
// only while settled (then plannerTask writes nothing). The background reads
// the job (identity) only while settled. Readers of the plan outside the
// background (control during a run) hold kIdleRun, which excludes a drop.
//
// Caller contract: record_id is the nonzero RFP2 fingerprint of a complete
// record (RunRecord.fingerprint), and the record is not changed from the
// request until the plan settles. Pure C11, no RTOS, no output path: the
// planner never touches the motors, the 1 ms functions or the current limit.
#ifndef HUIYA_CORE_INC_PLANNER_TASK_H_
#define HUIYA_CORE_INC_PLANNER_TASK_H_

#include <stdatomic.h>

#include "idle_work.h"
#include "planner_job.h"

typedef struct {
  const RouteRecord* record;
  uint32_t record_id;
  PlannerJobConfig config;    // config.mode selects Basic, Path or Advanced.
  RouteSmoothConfig shape;    // Advanced only.
  LineProcessConfig sensors;  // Advanced only (the geometry is used).
} PlannerRequest;

// All four are required: one task serves every mode.
typedef struct {
  RoutePlan* plan;
  RoutePath* path;
  RouteOptResult* result;
  RouteGuardPlan* guard;
} PlannerOutputs;

typedef enum {
  kPlannerCommandNone = 0,
  kPlannerCommandPlan,
  kPlannerCommandDrop
} PlannerCommand;

typedef enum {
  kPlannerPosted,   // plannerTask takes it on its next slice.
  kPlannerBusy,     // Another stopped work (or a plan) owns kIdle*.
  kPlannerInvalid,  // NULL, not initialized, or no record.
  kPlannerRefused   // Drop during a run: the run reads the plan.
} PlannerPostResult;

typedef enum {
  kPlannerRunGranted,  // kIdleRun is held: the caller may start the run.
  kPlannerRunWait,     // A plan was in progress: its cancel is posted; ask
                       // again on a later period (nothing started).
  kPlannerRunBusy,     // Flash, injection, UART, tuning or a run owns it.
  kPlannerRunInvalid   // NULL or not initialized (a wiring error, not BUSY).
} PlannerRunStart;

typedef struct {
  uint32_t seq;            // The last command plannerTask took.
  PlannerCommand command;  // Its kind.
  PlannerJobStatus status;
  PlannerJobReason reason;
  unsigned phase;  // Progress for the OLED.
  bool reused;     // That Plan kept the published plan.
  // seq is the last command posted and the job is not running: plannerTask
  // writes nothing until the next command.
  bool settled;
  PlannerJobIdentity identity;  // The job's, read only when settled.
} PlannerTaskView;

typedef struct {
  // Background -> plannerTask.
  PlannerRequest request;
  _Atomic uint32_t command;  // seq << 2 | PlannerCommand.
  _Atomic uint32_t ack;      // seq, kind, status, reason, phase, reused.
  // plannerTask (the background only while settled).
  PlannerJob job;
  PlannerOutputs outputs;
  PlannerJobWorkspace workspace;  // This job's alone; never shared.
  uint32_t taken;
  PlannerCommand taken_command;
  bool running, reused;
  // Background only.
  uint32_t posted;
  PlannerCommand posted_command;
  bool initialized;
} PlannerTask;

// Before plannerTask starts. Every output and workspace buffer is required
// and belongs to this task alone (PlanBench has its own, in its own image).
bool PlannerTaskInit(PlannerTask* task, const PlannerOutputs* outputs,
                     const PlannerJobWorkspace* workspace);

// ---- plannerTask. ----
// One command or one bounded PlannerJobStep (config.work_budget). true while
// work remains; false when idle (the adapter may block until a post).
bool PlannerTaskSlice(PlannerTask* task, uint64_t now_us,
                      bool outputs_disabled);

// ---- Background. ----
// Claims kIdlePlan and posts Plan (a settled plan is released first).
PlannerPostResult PlannerTaskRequest(PlannerTask* task, IdleWork* work,
                                     const PlannerRequest* request);
// The single discard: refused during a run; while plannerTask owns kIdlePlan
// it posts Drop (once); otherwise plannerTask is idle and the plan is
// dropped at once. The UI cancel, a run start, a record change (load, a new
// primary run) and a settings change all use it.
PlannerPostResult PlannerTaskDrop(PlannerTask* task, IdleWork* work);
// Releases kIdlePlan once the last command settled. true when released.
// The background calls it every period: it is the only release of
// kIdlePlan, so from the settle until the next Poll the plan still owns the
// arbiter and a direct IdleWorkClaim (store, UART, tuning) is BUSY. Request,
// Drop and StartRun poll first, so they never see a settled plan as busy.
bool PlannerTaskPoll(PlannerTask* task, IdleWork* work);
// A run start (any kind): grants kIdleRun when free; a plan in progress is
// cancelled (Drop) and the start waits until it settles; any other stopped
// work refuses. A settled plan is kept (the second run reads it).
// kIdleRun is held from the grant until the drive is off, or until the
// start is abandoned before any drive (gyro calibration cancelled, a Prepare
// check failed, RunRecordStatePrepare refused): every exit calls
// IdleWorkRelease(work, kIdleRun). A missed release refuses every later
// stopped work (run, plan, store, injection, UART, tuning) until power-off.
PlannerRunStart PlannerTaskStartRun(PlannerTask* task, IdleWork* work);
PlannerTaskView PlannerTaskRead(const PlannerTask* task);
// Settled, the last posted command was Plan, and it is Done: the plan of the
// last request (new or reused). Prepare posts a request for the current
// record and settings each time and then waits for this.
bool PlannerTaskPlanReady(const PlannerTask* task);

#endif  // HUIYA_CORE_INC_PLANNER_TASK_H_
