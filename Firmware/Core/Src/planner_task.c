#include "planner_task.h"

#include <stddef.h>

// Command word: seq in bits 2..19 (never 0 once posted), kind in bits 0..1.
// Ack word: seq in bits 14..31, kind 12..13, reused 11, phase 7..10,
// reason 3..6, status 0..2.
enum { kSeqBits = 18 };
#define kSeqMask ((UINT32_C(1) << kSeqBits) - 1)
_Static_assert(kPlannerJobStatuses <= 8, "status fits 3 bits");
_Static_assert(kPlannerJobReasons <= 16, "reason fits 4 bits");
_Static_assert(kPlannerJobPhases < 16, "phase fits 4 bits");

static uint32_t CommandWord(uint32_t seq, PlannerCommand kind) {
  return (seq & kSeqMask) << 2 | (uint32_t)kind;
}
static uint32_t CommandSeq(uint32_t word) { return word >> 2 & kSeqMask; }
static PlannerCommand CommandKind(uint32_t word) {
  return (PlannerCommand)(word & 3u);
}
static uint32_t AckWord(uint32_t seq, PlannerCommand kind,
                        PlannerJobStatus status, PlannerJobReason reason,
                        unsigned phase, bool reused) {
  return (seq & kSeqMask) << 14 | (uint32_t)kind << 12 |
         (uint32_t)reused << 11 | (uint32_t)(phase & 15u) << 7 |
         (uint32_t)reason << 3 | (uint32_t)status;
}
static uint32_t LoadAck(const PlannerTask* t) {
  return atomic_load_explicit(&((PlannerTask*)t)->ack, memory_order_acquire);
}
static bool Settled(const PlannerTask* t) {
  const uint32_t ack = LoadAck(t);
  return (ack >> 14 & kSeqMask) == t->posted &&
         (PlannerJobStatus)(ack & 7u) != kPlannerJobRunning;
}

// The one discard: a running job is cancelled (Fail clears what it has
// published so far), then the plan, path, result, guard and identity go
// together. A dropped Done job is Idle, so it is never reused or ready.
static void DropPlan(PlannerTask* t) {
  const bool was_running = t->job.status == kPlannerJobRunning;
  PlannerJobCancel(&t->job);
  if (!was_running) {
    t->job.status = kPlannerJobIdle;
    t->job.reason = kPlannerJobNoReason;
  }
  t->job.identity = (PlannerJobIdentity){0};
  t->job.pending_publish = false;
  *t->outputs.plan = (RoutePlan){0};
  *t->outputs.path = (RoutePath){0};
  *t->outputs.result = (RouteOptResult){0};
  *t->outputs.guard = (RouteGuardPlan){0};
}

bool PlannerTaskInit(PlannerTask* t, const PlannerOutputs* o,
                     const PlannerJobWorkspace* w) {
  if (t == NULL || o == NULL || w == NULL || o->plan == NULL ||
      o->path == NULL || o->result == NULL || o->guard == NULL ||
      w->path_points == NULL || w->shifts == NULL || w->plan_points == NULL ||
      w->event_progress_m == NULL || w->visibility == NULL ||
      w->point_capacity == 0) {
    return false;
  }
  // A width builder left from an earlier owner of this job gives the shared
  // width workspace back before the job is cleared (as PlanBenchInit).
  RouteWidthCancel(&t->job.width_builder);
  *t = (PlannerTask){.outputs = *o, .workspace = *w};
  atomic_init(&t->command, 0u);
  atomic_init(&t->ack, 0u);
  DropPlan(t);
  t->initialized = true;
  return true;
}

// Plan: the identity is compared before any Begin (Begin zeroes the
// outputs at once). Only an equal, published plan is kept.
static void StartPlan(PlannerTask* t, uint64_t now_us, bool outputs_disabled) {
  const PlannerRequest* r = &t->request;
  const PlannerJobIdentity want = PlannerJobIdentityOf(
      r->record_id, r->config.mode, &r->config.speed, &r->shape, &r->sensors);
  if (t->job.status == kPlannerJobDone &&
      PlannerJobIdentitySame(&t->job.identity, &want)) {
    t->reused = true;
    return;
  }
  DropPlan(t);
  const PlannerOutputs* o = &t->outputs;
  switch (r->config.mode) {
    case kPlannerJobPath:
      PlannerJobBeginPath(&t->job, o->plan, o->path, r->record, r->record_id,
                          &r->config, &t->workspace, now_us, outputs_disabled);
      break;
    case kPlannerJobAdvanced:
      PlannerJobBeginWidth(&t->job, o->plan, o->path, o->result, o->guard,
                           r->record, r->record_id, &r->config, &r->shape,
                           &r->sensors, &t->workspace, now_us,
                           outputs_disabled);
      break;
    default:  // Basic; PlannerJobBegin refuses any other mode.
      PlannerJobBegin(&t->job, o->plan, r->record, &r->config,
                      t->workspace.plan_points, t->workspace.point_capacity,
                      now_us, outputs_disabled);
      break;
  }
}

bool PlannerTaskSlice(PlannerTask* t, uint64_t now_us, bool outputs_disabled) {
  if (t == NULL || !t->initialized) {
    return false;
  }
  const uint32_t command =
      atomic_load_explicit(&t->command, memory_order_acquire);
  const uint32_t seq = CommandSeq(command);
  if (seq != t->taken) {
    t->taken = seq;
    t->taken_command = CommandKind(command);
    t->reused = false;
    if (t->taken_command == kPlannerCommandPlan) {
      StartPlan(t, now_us, outputs_disabled);
    } else {
      DropPlan(t);
    }
  } else if (t->running) {
    PlannerJobStep(&t->job, now_us, outputs_disabled);
  } else {
    return false;  // Idle: nothing is written.
  }
  t->running = t->job.status == kPlannerJobRunning;
  // The last write of this slice: the background may read the job and the
  // plan once it sees a settled ack.
  atomic_store_explicit(&t->ack,
                        AckWord(t->taken, t->taken_command, t->job.status,
                                t->job.reason, t->job.phase, t->reused),
                        memory_order_release);
  return t->running;
}

static void Post(PlannerTask* t, PlannerCommand kind) {
  t->posted = (t->posted + 1) & kSeqMask;
  if (t->posted == 0) {
    t->posted = 1;  // 0 is "no command yet".
  }
  t->posted_command = kind;
  atomic_store_explicit(&t->command, CommandWord(t->posted, kind),
                        memory_order_release);
}

bool PlannerTaskPoll(PlannerTask* t, IdleWork* w) {
  return t != NULL && t->initialized && w != NULL &&
         IdleWorkOwner(w) == kIdlePlan && Settled(t) &&
         IdleWorkRelease(w, kIdlePlan);
}

PlannerPostResult PlannerTaskRequest(PlannerTask* t, IdleWork* w,
                                     const PlannerRequest* r) {
  if (t == NULL || !t->initialized || w == NULL || r == NULL ||
      r->record == NULL) {
    return kPlannerInvalid;
  }
  PlannerTaskPoll(t, w);
  if (!IdleWorkClaim(w, kIdlePlan)) {
    return kPlannerBusy;
  }
  // kIdlePlan was free, so plannerTask is settled and not reading this.
  t->request = *r;
  Post(t, kPlannerCommandPlan);
  return kPlannerPosted;
}

PlannerPostResult PlannerTaskDrop(PlannerTask* t, IdleWork* w) {
  if (t == NULL || !t->initialized || w == NULL) {
    return kPlannerInvalid;
  }
  PlannerTaskPoll(t, w);
  const IdleWorkKind owner = IdleWorkOwner(w);
  if (owner == kIdleRun) {
    return kPlannerRefused;
  }
  if (owner == kIdlePlan) {
    // Not settled (the poll above would have released it): plannerTask may
    // be writing. It drops on its next slice.
    if (t->posted_command != kPlannerCommandDrop) {
      Post(t, kPlannerCommandDrop);
    }
    return kPlannerPosted;
  }
  // kIdlePlan is free only once settled: plannerTask writes nothing now.
  DropPlan(t);
  atomic_store_explicit(&t->ack,
                        AckWord(t->posted, t->posted_command, t->job.status,
                                t->job.reason, t->job.phase, false),
                        memory_order_release);
  return kPlannerPosted;
}

PlannerRunStart PlannerTaskStartRun(PlannerTask* t, IdleWork* w) {
  if (t == NULL || !t->initialized || w == NULL) {
    return kPlannerRunInvalid;
  }
  PlannerTaskPoll(t, w);
  if (IdleWorkClaimRun(w)) {
    return kPlannerRunGranted;
  }
  if (IdleWorkOwner(w) == kIdlePlan) {
    PlannerTaskDrop(t, w);
    return kPlannerRunWait;
  }
  return kPlannerRunBusy;
}

PlannerTaskView PlannerTaskRead(const PlannerTask* t) {
  PlannerTaskView v = {0};
  if (t == NULL || !t->initialized) {
    return v;
  }
  const uint32_t ack = LoadAck(t);
  v.seq = ack >> 14 & kSeqMask;
  v.command = (PlannerCommand)(ack >> 12 & 3u);
  v.reused = ack >> 11 & 1u;
  v.phase = ack >> 7 & 15u;
  v.reason = (PlannerJobReason)(ack >> 3 & 15u);
  v.status = (PlannerJobStatus)(ack & 7u);
  v.settled = v.seq == t->posted && v.status != kPlannerJobRunning;
  if (v.settled) {
    v.identity = t->job.identity;
  }
  return v;
}

bool PlannerTaskPlanReady(const PlannerTask* t) {
  const PlannerTaskView v = PlannerTaskRead(t);
  return v.settled && v.command == kPlannerCommandPlan &&
         v.status == kPlannerJobDone;
}
