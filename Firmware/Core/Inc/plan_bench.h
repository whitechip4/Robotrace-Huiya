#ifndef HUIYA_CORE_INC_PLAN_BENCH_H_
#define HUIYA_CORE_INC_PLAN_BENCH_H_

#include "diag_record.h"
#include "planner_job.h"
#include "route_memory.h"

enum {
  kPlanBenchMagic = 0x48504231,
  // v2: ready bits 4-5 (visibility, identity), identity words 78-81,
  // phase 82, phase work 83-95, plan stream 4 (visibility bytes).
  kPlanBenchVersion = 2,
  kPlanBenchWords = 160,
  kPlanBenchArgs = 8,
  kPlanBenchArgumentWords = 32,
  kPlanBenchPayload = 96,
  kPlanBenchConfigBytes = 108,
  kPlanBenchRequest = 3,
  kPlanBenchAck = 4,
  kPlanBenchCommand = 5,
  kPlanBenchLength = 6,
  kPlanBenchReply = 7,
  kPlanBenchIdentity = 78,  // record_id, mode, config_crc32, version.
  kPlanBenchPhase = 82,
  kPlanBenchPhaseWork = 83  // kPlannerJobPhases words, up to the payload.
};
_Static_assert(kPlanBenchPhaseWork + kPlannerJobPhases == kPlanBenchPayload,
               "status words end where the payload begins");
typedef enum {
  kPlanBenchUploadBegin = 1,
  kPlanBenchUploadWrite,
  kPlanBenchUploadCommit,
  kPlanBenchReadRecord,
  kPlanBenchPlanBegin,
  kPlanBenchCancel,
  kPlanBenchStatus,
  kPlanBenchReadPlan
} PlanBenchCommand;
typedef enum {
  kPlanBenchOk,
  kPlanBenchBadHeader,
  kPlanBenchBadCommand,
  kPlanBenchBadLength,
  kPlanBenchBadState,
  kPlanBenchRejected,
  kPlanBenchNotStopped
} PlanBenchReply;
typedef struct {
  uint32_t core_hz, cache_flags, irq_disabled, build_id;
} PlanBenchPlatform;
typedef struct {
  DiagRecord upload;
  PlannerJob job;
  RoutePlan plan;
  RoutePath path;
  RouteOptResult optimized;
  RouteGuardPlan guard;  // Advanced: visibility plan of path.
  PlannerJobWorkspace workspace;
  volatile uint32_t* mailbox;
  PlanBenchPlatform platform;
  uint64_t plan_started_us, elapsed_us, slice_cycles;
  uint32_t max_slice_cycles, slices, config_crc32;
  bool initialized;
} PlanBench;
// Only fixed typed buffers. Mailbox is CPU/SWD coherent (standalone board
// adapter explicitly disables DCache). Host writes request_seq LAST and leaves
// all request fields untouched until matching ack_seq. No transport addresses.
bool PlanBenchInit(PlanBench* bench, volatile uint32_t mailbox[kPlanBenchWords],
                   RouteRecordMemory* record, RoutePlanMemory* plan,
                   const PlanBenchPlatform* platform);
// At most one256B command and one budgeted planner slice. Return true iff a
// planner slice ran; measure its enclosing time externally and call Report.
// Commit's fixed RouteLoad scan is upload validation, excluded from planning.
bool PlanBenchPoll(PlanBench* bench, uint64_t now_us, bool outputs_disabled);
void PlanBenchReportSlice(PlanBench* bench, uint32_t cycles, uint64_t after_us);
// Standalone no-RTOS board adapter. Never returns or actuates outputs.
_Noreturn void PlanBenchRun(void);
extern volatile uint32_t gPlanBenchMailbox[kPlanBenchWords];
extern const uint32_t kPlanBenchBuildId;

#endif  // HUIYA_CORE_INC_PLAN_BENCH_H_
