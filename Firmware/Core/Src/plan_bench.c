#include "plan_bench.h"

#include <stdatomic.h>
#include <string.h>

#include "crc32.h"
#include "line_config.h"

static uint32_t Bits(float value) {
  uint32_t bits;
  memcpy(&bits, &value, 4);
  return bits;
}
static float FloatWord(uint32_t bits) {
  float value;
  memcpy(&value, &bits, 4);
  return value;
}
static float Number(const uint8_t* bytes) {
  return FloatWord((uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
                   (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24);
}
static uint32_t Word(const uint8_t* bytes) {
  return (uint32_t)bytes[0] | (uint32_t)bytes[1] << 8 |
         (uint32_t)bytes[2] << 16 | (uint32_t)bytes[3] << 24;
}
static void Pair(volatile uint32_t* out, uint64_t value) {
  out[0] = (uint32_t)value;
  out[1] = (uint32_t)(value >> 32);
}
static void Snapshot(PlanBench* b) {
  volatile uint32_t* m = b->mailbox;
  ++m[40];
  atomic_thread_fence(memory_order_release);
  m[41] = (uint32_t)b->upload.reason;
  m[42] = (uint32_t)b->job.status;
  m[43] = (uint32_t)b->job.reason;
  m[44] = (uint32_t)b->upload.ready | (uint32_t)b->plan.ready << 1 |
          (uint32_t)b->path.ready << 2 | (uint32_t)b->optimized.ready << 3 |
          (uint32_t)b->guard.ready << 4 | (uint32_t)b->job.identity.valid << 5;
  m[45] = b->upload.header.crc32;
  m[46] = (uint32_t)b->upload.received_bytes;
  m[47] = b->upload.header.point_count;
  m[48] = b->upload.header.event_count;
  m[49] = b->platform.core_hz;
  m[50] = b->platform.cache_flags;
  m[51] = b->platform.irq_disabled;
  m[52] = b->max_slice_cycles;
  m[53] = b->slices;
  Pair(m + 54, b->slice_cycles);
  Pair(m + 56, b->elapsed_us);
  Pair(m + 58, (uint64_t)b->job.total_work);
  m[60] = (uint32_t)sizeof(DiagRecord);
  m[61] = (uint32_t)sizeof(PlannerJob);
  m[62] = (uint32_t)sizeof(RouteRecordMemory);
  m[63] = (uint32_t)sizeof(RoutePlanMemory);
  m[64] = (uint32_t)kRouteWidthWorkspaceBytes;
  m[65] = (uint32_t)sizeof(PlanBench);
  m[66] = kPlanBenchWords * 4;
  m[67] = (uint32_t)b->plan.count;
  m[68] = Bits(b->plan.length_m);
  m[69] = Bits(b->optimized.original_time_s);
  m[70] = Bits(b->optimized.candidate_time_s);
  m[71] = b->platform.build_id;
  m[72] = b->upload.ready ? b->upload.header.crc32 : 0;
  m[73] = (uint32_t)b->job.config.work_budget;
  m[74] = b->config_crc32;
  m[75] = (uint32_t)b->job.config.mode;
  m[76] = b->job.config.deadline_us;
  m[77] = (uint32_t)b->upload.detail;  // RouteAcceptReason of a refused load.
  uint8_t identity[kPlannerJobIdentityBytes];
  PlannerJobIdentityEncode(&b->job.identity, identity);
  for (size_t i = 0; i < 4; ++i) {
    m[kPlanBenchIdentity + i] = Word(identity + 4 * i);
  }
  m[kPlanBenchPhase] = b->job.phase;
  for (size_t i = 0; i < kPlannerJobPhases; ++i) {
    m[kPlanBenchPhaseWork + i] = (uint32_t)b->job.phase_work[i];
  }
  atomic_thread_fence(memory_order_release);
  ++m[40];
}
static void ClearPlan(PlanBench* b) {
  PlannerJobCancel(&b->job);
  // A finished job keeps its identity; it must go with the cleared plan.
  b->job.identity = (PlannerJobIdentity){0};
  b->plan = (RoutePlan){0};
  b->path = (RoutePath){0};
  b->optimized = (RouteOptResult){0};
  b->guard = (RouteGuardPlan){0};
}
bool PlanBenchInit(PlanBench* b, volatile uint32_t mailbox[kPlanBenchWords],
                   RouteRecordMemory* record, RoutePlanMemory* plan,
                   const PlanBenchPlatform* platform) {
  if (b == NULL || mailbox == NULL || record == NULL || plan == NULL ||
      platform == NULL || platform->core_hz == 0) {
    return false;
  }
  RouteWidthCancel(&b->job.width_builder);
  *b = (PlanBench){.mailbox = mailbox, .platform = *platform};
  if (!DiagRecordInit(&b->upload, record->primary, HUIYA_ROUTE_POINTS,
                      record->events, HUIYA_ROUTE_EVENTS)) {
    return false;
  }
  b->workspace =
      (PlannerJobWorkspace){.path_points = plan->path,
                            .shifts = plan->shifts,
                            .plan_points = plan->plan,
                            .event_progress_m = plan->event_progress_m,
                            .visibility = plan->visibility,
                            .point_capacity = HUIYA_ROUTE_POINTS,
                            .event_capacity = HUIYA_ROUTE_EVENTS};
  for (size_t i = 0; i < kPlanBenchWords; ++i) {
    mailbox[i] = 0;
  }
  mailbox[1] = kPlanBenchVersion;
  mailbox[2] = kPlanBenchWords;
  b->initialized = true;
  Snapshot(b);
  atomic_thread_fence(memory_order_release);
  mailbox[0] = kPlanBenchMagic;
  return true;
}
static void Config(const uint8_t* data, PlannerJobConfig* config,
                   RouteSmoothConfig* shape) {
  const float f[17] = {Number(data),      Number(data + 4),  Number(data + 8),
                       Number(data + 12), Number(data + 16), Number(data + 20),
                       Number(data + 24), Number(data + 28), Number(data + 32),
                       Number(data + 36), Number(data + 40), Number(data + 44),
                       Number(data + 48), Number(data + 52), Number(data + 56),
                       Number(data + 60), Number(data + 64)};
  config->speed = (RoutePlanConfig){.max_speed_m_s = f[0],
                                    .lateral_accel_m_s2 = f[1],
                                    .accel_m_s2 = f[2],
                                    .decel_m_s2 = f[3],
                                    .start_speed_m_s = f[4],
                                    .finish_speed_m_s = f[5],
                                    .curvature_window_m = f[6],
                                    .position_margin_m = f[7],
                                    .curvature_factor = f[8],
                                    .motor_force_accel_m_s2 = f[9],
                                    .motor_drag_per_s = f[10],
                                    .steering_reserve = f[11],
                                    .response_time_s = f[12],
                                    .stop_clear_m = f[13],
                                    .stop_limit_m = f[14],
                                    .stop_margin_m = f[15],
                                    .stop_delay_s = f[16]};
  *shape = (RouteSmoothConfig){.max_offset_m = Number(data + 68),
                               .body_radius_m = Number(data + 72),
                               .line_width_m = Number(data + 76),
                               .position_margin_m = Number(data + 80),
                               .marker_lock_m = Number(data + 84),
                               .iterations = Word(data + 88),
                               .max_point_visits = Word(data + 92),
                               .body_width_m = Number(data + 96),
                               .body_depth_m = Number(data + 100),
                               .smoothing_span_m = Number(data + 104)};
}
static bool ReadPlan(const PlanBench* b, uint32_t stream, size_t offset,
                     uint8_t* data, size_t length) {
  if (!b->plan.ready || stream > 4 || (stream != 0 && !b->path.ready) ||
      (stream == 4 && (!b->guard.ready || b->guard.zones == NULL ||
                       b->path.count != b->plan.count))) {
    return false;
  }
  // Stream 4: one RouteVisibility byte per path point.
  const size_t stride = stream == 0   ? 12
                        : stream == 1 ? 8
                        : stream == 4 ? 1
                                      : 4;
  const size_t count =
      stream == 3 ? b->upload.record.event_count : b->plan.count;
  if (length == 0 || length > kDiagRecordChunkBytes ||
      offset > count * stride || length > count * stride - offset) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    const size_t at = offset + i, row = at / stride, field = at % stride / 4;
    if (stream == 4) {
      data[i] = b->guard.zones[at];
      continue;
    }
    uint32_t word;
    if (stream == 0) {
      const RoutePlanPoint q = b->plan.points[row];
      word = Bits(field == 0   ? q.distance_m
                  : field == 1 ? q.curvature_per_m
                               : q.speed_m_s);
    } else if (stream == 1) {
      word =
          Bits(field == 0 ? b->path.points[row].x_m : b->path.points[row].y_m);
    } else if (stream == 2) {
      const RoutePathShift q =
          b->path.shifts == NULL ? (RoutePathShift){0} : b->path.shifts[row];
      word = (uint32_t)(uint16_t)q.x_units | (uint32_t)(uint16_t)q.y_units
                                                 << 16;
    } else {
      word = Bits(b->plan.event_progress_m[row]);
    }
    data[i] = (uint8_t)(word >> (8 * (at % 4)));
  }
  return true;
}
static PlanBenchReply Dispatch(PlanBench* b, uint32_t command,
                               const uint32_t* args, uint8_t* data,
                               size_t length, size_t* reply_length,
                               uint64_t now_us) {
  switch (command) {
    case kPlanBenchUploadBegin: {
      ClearPlan(b);
      const DiagRecordHeader h = {
          .version = args[0],
          .contract = {args[1], args[2], args[3]},
          .config = {.interval_m = FloatWord(args[7]),
                     .distance_tolerance_m = FloatWord(args[8]),
                     .max_pose_age_us = args[9],
                     .max_line_age_us = args[10]},
          .point_count = args[4],
          .event_count = args[5],
          .payload_bytes = args[6],
          .crc32 = args[11]};
      return DiagRecordBegin(&b->upload, &h, true) ? kPlanBenchOk
                                                   : kPlanBenchRejected;
    }
    case kPlanBenchUploadWrite:
      return DiagRecordWrite(&b->upload, args[0], data, length, true)
                 ? kPlanBenchOk
                 : kPlanBenchRejected;
    case kPlanBenchUploadCommit:
      return DiagRecordCommit(&b->upload, true) ? kPlanBenchOk
                                                : kPlanBenchRejected;
    case kPlanBenchReadRecord:
      if (!DiagRecordRead(&b->upload, args[0], data, args[1])) {
        return kPlanBenchRejected;
      }
      *reply_length = args[1];
      return kPlanBenchOk;
    case kPlanBenchReadPlan:
      if (!ReadPlan(b, args[0], args[1], data, args[2])) {
        return kPlanBenchRejected;
      }
      *reply_length = args[2];
      return kPlanBenchOk;
    case kPlanBenchPlanBegin: {
      ClearPlan(b);
      if (length != kPlanBenchConfigBytes) {
        return kPlanBenchBadLength;
      }
      if (Crc32(data, length) != args[3]) {
        return kPlanBenchRejected;
      }
      const RouteRecord* r = DiagRecordData(&b->upload);
      if (r == NULL || args[0] > kPlannerJobAdvanced) {
        return kPlanBenchBadState;
      }
      PlannerJobConfig config = {.mode = (PlannerJobMode)args[0],
                                 .work_budget = args[1],
                                 .deadline_us = args[2]};
      RouteSmoothConfig shape;
      Config(data, &config, &shape);
      b->config_crc32 = args[3];
      // The uploaded record has no RunRecord fingerprint; its upload CRC-32
      // labels the plan identity on the bench.
      const uint32_t record_id = b->upload.header.crc32;
      bool ok;
      if (config.mode == kPlannerJobBasic) {
        ok = PlannerJobBegin(&b->job, &b->plan, r, &config,
                             b->workspace.plan_points,
                             b->workspace.point_capacity, now_us, true);
      } else if (config.mode == kPlannerJobPath) {
        ok = PlannerJobBeginPath(&b->job, &b->plan, &b->path, r, record_id,
                                 &config, &b->workspace, now_us, true);
      } else {
        ok = PlannerJobBeginWidth(
            &b->job, &b->plan, &b->path, &b->optimized, &b->guard, r, record_id,
            &config, &shape, &kLineSensorConfig, &b->workspace, now_us, true);
      }
      b->plan_started_us = now_us;
      b->elapsed_us = b->slice_cycles = 0;
      b->max_slice_cycles = b->slices = 0;
      return ok ? kPlanBenchOk : kPlanBenchRejected;
    }
    case kPlanBenchCancel:
      if (args[0] > 2) {
        return kPlanBenchBadCommand;
      }
      ClearPlan(b);
      if (args[0] != 0) {
        DiagRecordCancel(&b->upload);
      }
      return kPlanBenchOk;
    case kPlanBenchStatus:
      return kPlanBenchOk;
    default:
      return kPlanBenchBadCommand;
  }
}
bool PlanBenchPoll(PlanBench* b, uint64_t now_us, bool stopped) {
  if (b == NULL || !b->initialized) {
    return false;
  }
  volatile uint32_t* m = b->mailbox;
  const uint32_t request = m[kPlanBenchRequest];
  if (!stopped) {
    ClearPlan(b);
    DiagRecordCancel(&b->upload);
  }
  if (request != m[kPlanBenchAck]) {
    atomic_thread_fence(memory_order_acquire);
    const uint32_t command = m[kPlanBenchCommand], length = m[kPlanBenchLength];
    uint32_t args[kPlanBenchArgumentWords];
    uint8_t data[kDiagRecordChunkBytes];
    for (size_t i = 0; i < kPlanBenchArgumentWords; ++i) {
      args[i] = m[kPlanBenchArgs + i];
    }
    for (size_t i = 0; i < kDiagRecordChunkBytes; ++i) {
      data[i] = (uint8_t)(m[kPlanBenchPayload + i / 4] >> (8 * (i % 4)));
    }
    size_t reply_length = 0;
    PlanBenchReply reply;
    if (m[0] != kPlanBenchMagic || m[1] != kPlanBenchVersion ||
        m[2] != kPlanBenchWords || request == 0 ||
        request != m[kPlanBenchRequest]) {
      reply = kPlanBenchBadHeader;
    } else if (!stopped) {
      reply = kPlanBenchNotStopped;
    } else if (length > kDiagRecordChunkBytes) {
      reply = kPlanBenchBadLength;
    } else {
      reply = Dispatch(b, command, args, data, length, &reply_length, now_us);
    }
    for (size_t i = 0; i < (reply_length + 3) / 4; ++i) {
      uint32_t word = 0;
      for (size_t j = 0; j < 4 && 4 * i + j < reply_length; ++j) {
        word |= (uint32_t)data[4 * i + j] << (8 * j);
      }
      m[kPlanBenchPayload + i] = word;
    }
    m[kPlanBenchLength] = (uint32_t)reply_length;
    m[kPlanBenchReply] = (uint32_t)reply;
    Snapshot(b);
    atomic_thread_fence(memory_order_release);
    m[kPlanBenchAck] = request;
  }
  if (b->job.status == kPlannerJobRunning) {
    PlannerJobStep(&b->job, now_us, stopped);
    return true;
  }
  return false;
}
void PlanBenchReportSlice(PlanBench* b, uint32_t cycles, uint64_t after_us) {
  if (b != NULL && b->initialized) {
    b->slice_cycles += cycles;
    if (cycles > b->max_slice_cycles) {
      b->max_slice_cycles = cycles;
    }
    ++b->slices;
    b->elapsed_us =
        after_us >= b->plan_started_us ? after_us - b->plan_started_us : 0;
  }
}
