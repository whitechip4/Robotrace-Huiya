#include "tune_log.h"

#include <math.h>
#include <string.h>

#include "crc32.h"

static void Put16(uint8_t* p, uint16_t v) {
  p[0] = (uint8_t)v;
  p[1] = (uint8_t)(v >> 8);
}
static void Put32(uint8_t* p, uint32_t v) {
  Put16(p, (uint16_t)v);
  Put16(p + 2, (uint16_t)(v >> 16));
}
static uint32_t RecordsOffset(const TuneLog* log) {
  return log->version == TUNE_LOG_VERSION ? TUNE_LOG_RECORDS_OFFSET
                                          : TUNE_LOG_HEADER_BYTES;
}
static uint32_t RecordBytes(const TuneLog* log) {
  return log->version == FUSION_LOG_VERSION ? FUSION_LOG_RECORD_BYTES
                                            : TUNE_LOG_RECORD_BYTES;
}
static uint32_t Size(const TuneLog* log) {
  return RecordsOffset(log) + log->count * RecordBytes(log) +
         log->trailer_bytes;
}
void TuneLogInit(TuneLog* log, uint8_t* buffer) {
  if (log == NULL) {
    return;
  }
  *log = (TuneLog){.buffer = buffer};
}
bool TuneLogStart(TuneLog* log, TuneRunKind kind, uint32_t param_crc,
                  const uint8_t* params) {
  if (log == NULL || log->buffer == NULL || log->state != kTuneLogIdle ||
      kind < kTuneRunForward || kind > kTuneRunLine ||
      log->generation == UINT32_MAX) {
    return false;
  }
  uint8_t* block = log->buffer + TUNE_LOG_HEADER_BYTES;
  if (params != NULL) {
    memcpy(block, params, TUNE_LOG_PARAM_BYTES);
  } else {
    memset(block, 0, TUNE_LOG_PARAM_BYTES);
  }
  log->count = 0;
  log->overflow = 0;
  ++log->generation;
  log->param_crc = param_crc;
  log->crc = 0;
  log->seal_offset = 0;
  log->seal_state = 0;
  log->trailer_bytes = 0;
  log->run_kind = (uint16_t)kind;
  log->version = TUNE_LOG_VERSION;
  log->end_reason = 0;
  log->state = kTuneLogRecording;
  return true;
}
static bool StartRun(TuneLog* log, uint16_t run_kind, uint16_t version,
                     bool route_field) {
  if (log == NULL || log->buffer == NULL || log->generation == UINT32_MAX) {
    return false;
  }
  TuneLogState expected = kTuneLogAvailable;
  if (!atomic_compare_exchange_strong(&log->state, &expected,
                                      kTuneLogRecording)) {
    expected = kTuneLogIdle;
    if (!atomic_compare_exchange_strong(&log->state, &expected,
                                        kTuneLogRecording)) {
      return false;
    }
  }
  log->count = 0U;
  log->overflow = 0U;
  ++log->generation;
  // only a run log (not the fusion log) carries the route
  // field mark.
  log->param_crc = route_field && version == RUN_LOG_VERSION &&
                           TuneRunLogRouteField(run_kind)
                       ? RUN_LOG_ROUTE_FIELD
                       : 0U;
  if (log->param_crc && (run_kind & 0xFFU) == kTuneRunSecondAdvanced) {
    log->param_crc |= RUN_LOG_PLAN_FIELD;
  }
  log->crc = 0U;
  log->seal_offset = 0U;
  log->seal_state = 0U;
  log->trailer_bytes = 0U;
  log->end_reason = 0U;
  log->version = version;
  log->run_kind = run_kind;
  return true;
}
bool TuneLogStartRun(TuneLog* log, uint16_t run_kind) {
  return StartRun(log, run_kind, RUN_LOG_VERSION, false);
}
bool TuneLogStartRunRoute(TuneLog* log, uint16_t run_kind, bool route_field) {
  return StartRun(log, run_kind, RUN_LOG_VERSION, route_field);
}
bool TuneLogStartFusion(TuneLog* log, uint16_t run_kind) {
  return StartRun(log, run_kind, FUSION_LOG_VERSION, false);
}
void TuneLogAppendFusion(TuneLog* log, const uint16_t words[12]) {
  if (log == NULL || words == NULL || log->state != kTuneLogRecording ||
      log->version != FUSION_LOG_VERSION || log->trailer_bytes != 0U) {
    return;
  }
  if (log->count == FUSION_LOG_MAX_RECORDS) {
    if (log->overflow != UINT32_MAX) {
      ++log->overflow;
    }
    return;
  }
  uint8_t* row = log->buffer + TUNE_LOG_HEADER_BYTES +
                 (size_t)log->count * FUSION_LOG_RECORD_BYTES;
  ++log->count;
  for (unsigned i = 0; i < FUSION_LOG_RECORD_BYTES / 2U; ++i) {
    Put16(row + 2U * i, words[i]);
  }
}
void TuneLogAppend(TuneLog* log, const TuneLogRecord* r) {
  if (log == NULL || r == NULL || log->state != kTuneLogRecording ||
      log->version == FUSION_LOG_VERSION) {
    return;
  }
  const bool ring = log->version == RUN_LOG_VERSION;
  if (log->trailer_bytes != 0U ||
      (!ring && log->count >= TUNE_LOG_MAX_RECORDS)) {
    if (ring) {
      return;  // トレーラー後は追記しない。overflowは上書き数のみ。
    }
    if (log->overflow != UINT32_MAX) {
      ++log->overflow;
    }
    return;
  }
  if (ring) {
    // 版7の時刻は16 bitで周回。記録中だけseal_offsetを前時刻に再利用。
    if (log->count != 0U && r->t_ms < log->seal_offset) {
      const uint32_t epoch = log->param_crc & RUN_LOG_EPOCH_MASK;
      if (epoch != RUN_LOG_EPOCH_MASK) {
        log->param_crc += 1U << RUN_LOG_EPOCH_SHIFT;
      }
    }
    log->seal_offset = r->t_ms;
  }
  uint32_t index = log->count;
  if (ring && log->count == TUNE_LOG_MAX_RECORDS) {
    index = log->param_crc & RUN_LOG_HEAD_MASK;
    log->param_crc =
        (log->param_crc &
         (RUN_LOG_EPOCH_MASK | RUN_LOG_ROUTE_FIELD | RUN_LOG_PLAN_FIELD)) |
        RUN_LOG_WRAPPED |
        ((index + 1U == TUNE_LOG_MAX_RECORDS) ? 0U : index + 1U);
    if (log->overflow != UINT32_MAX) {
      ++log->overflow;
    }
  } else {
    ++log->count;
  }
  uint8_t* p =
      log->buffer + RecordsOffset(log) + (size_t)index * TUNE_LOG_RECORD_BYTES;
  Put16(p, r->t_ms);
  Put16(p + 2, (uint16_t)r->speed_ref_mm_s);
  Put16(p + 4, (uint16_t)r->speed_meas_mm_s);
  Put16(p + 6, (uint16_t)r->left_speed_mm_s);
  Put16(p + 8, (uint16_t)r->right_speed_mm_s);
  Put16(p + 10, (uint16_t)r->yaw_ref_mrad_s);
  Put16(p + 12, (uint16_t)r->yaw_meas_mrad_s);
  Put16(p + 14, (uint16_t)r->left_iq_ma);
  Put16(p + 16, (uint16_t)r->right_iq_ma);
  Put16(p + 18, (uint16_t)r->ff_force_cn);
  Put16(p + 20, (uint16_t)r->fb_force_cn);
  Put16(p + 22, (uint16_t)r->left_iq_meas_ma);
  Put16(p + 24, (uint16_t)r->right_iq_meas_ma);
  Put16(p + 26, (uint16_t)r->bus_mv);
  Put16(p + 28, r->flags);
}
uint8_t* TuneLogTrailerSpace(TuneLog* log, uint32_t* capacity) {
  if (log == NULL || capacity == NULL || log->state != kTuneLogRecording ||
      log->version != RUN_LOG_VERSION || log->trailer_bytes != 0U) {
    return NULL;
  }
  *capacity = RUN_LOG_TRAILER_BYTES;
  return log->buffer + RecordsOffset(log) +
         (size_t)log->count * RecordBytes(log);
}
bool TuneLogTrailerCommit(TuneLog* log, uint32_t size) {
  if (log == NULL || log->state != kTuneLogRecording ||
      log->version != RUN_LOG_VERSION || log->trailer_bytes != 0U ||
      size == 0U || size > RUN_LOG_TRAILER_BYTES) {
    return false;
  }
  log->trailer_bytes = size;
  return true;
}
bool TuneLogAttach(TuneLog* log, const uint8_t* bytes, uint32_t size) {
  if (log == NULL || bytes == NULL || log->state != kTuneLogRecording ||
      log->trailer_bytes != 0U || size == 0U ||
      (log->version == FUSION_LOG_VERSION
           ? size != FUSION_LOG_METADATA_BYTES
           : size > (log->version == RUN_LOG_VERSION
                         ? RUN_LOG_TRAILER_BYTES
                         : TUNE_LOG_TRAILER_BYTES))) {
    return false;
  }
  memcpy(
      log->buffer + RecordsOffset(log) + (size_t)log->count * RecordBytes(log),
      bytes, size);
  log->trailer_bytes = size;
  return true;
}
bool TuneLogImuEncode(const TuneLogImuStats* stats, uint8_t* out, size_t size) {
  if (stats == NULL || out == NULL || size < TUNE_LOG_IMU_BYTES) {
    return false;
  }
  Put32(out, TUNE_LOG_IMU_MAGIC);
  Put16(out + 4, TUNE_LOG_IMU_VERSION);
  Put16(out + 6, TUNE_LOG_IMU_BYTES);
  Put32(out + 8, stats->max_interval_us);
  Put32(out + 12, stats->max_gyro_age_us);
  Put32(out + 16, stats->floating_reads);
  Put32(out + 20, stats->dropped_reads);
  Put32(out + 24, stats->imu_restarts);
  Put32(out + 28, stats->wake_wait_timeouts);
  return true;
}
void TuneLogFinish(TuneLog* log, TuneEndReason reason) {
  if (log == NULL || log->state != kTuneLogRecording) {
    return;
  }
  log->end_reason = (uint16_t)reason;
  log->seal_offset = 0;
  log->seal_state = UINT32_MAX;
  log->state = kTuneLogSealing;
}
bool TuneLogSealStep(TuneLog* log) {
  if (log == NULL) {
    return false;
  }
  if (log->state == kTuneLogAvailable || log->state == kTuneLogReadHeld) {
    return true;
  }
  if (log->state != kTuneLogSealing) {
    return false;
  }
  if (log->seal_offset == 0) {
    uint8_t* h = log->buffer;
    Put32(h, TUNE_LOG_MAGIC);
    Put16(h + 4, log->version);
    Put16(h + 6, (uint16_t)RecordBytes(log));
    Put32(h + 8, TUNE_LOG_PERIOD_US);
    Put32(h + 12, log->count);
    Put32(h + 16, log->overflow);
    Put32(h + 20, log->generation);
    Put16(h + 24, log->run_kind);
    Put16(h + 26, log->end_reason);
    Put32(h + 28, log->param_crc);
  }
  const uint32_t size = Size(log);
  size_t n = size - log->seal_offset;
  if (n > TUNE_LOG_SEAL_SLICE_BYTES) {
    n = TUNE_LOG_SEAL_SLICE_BYTES;
  }
  log->seal_state =
      Crc32Update(log->seal_state, log->buffer + log->seal_offset, n);
  log->seal_offset += (uint32_t)n;
  if (log->seal_offset != size) {
    return false;
  }
  log->crc = log->seal_state ^ UINT32_MAX;
  log->state = kTuneLogAvailable;
  return true;
}
uint32_t TuneLogObjectSize(const TuneLog* log) {
  if (log == NULL ||
      (log->state != kTuneLogAvailable && log->state != kTuneLogReadHeld)) {
    return 0;
  }
  return Size(log);
}
const uint8_t* TuneLogObjectData(const TuneLog* log) {
  return TuneLogObjectSize(log) ? log->buffer : NULL;
}
bool TuneLogHold(TuneLog* log, uint32_t generation) {
  if (log == NULL) {
    return false;
  }
  TuneLogState expected = kTuneLogAvailable;
  if (!atomic_compare_exchange_strong(&log->state, &expected,
                                      kTuneLogReadHeld)) {
    return false;
  }
  if (generation != log->generation) {
    log->state = kTuneLogAvailable;
    return false;
  }
  return true;
}
void TuneLogRelease(TuneLog* log) {
  if (log != NULL && log->state == kTuneLogReadHeld) {
    log->state = kTuneLogAvailable;
  }
}
bool TuneLogDiscard(TuneLog* log) {
  if (log == NULL) {
    return false;
  }
  // 背景の確認直後にT0の制御がidleから開始しても、recordingを上書きしない。
  TuneLogState expected = kTuneLogAvailable;
  return atomic_compare_exchange_strong(&log->state, &expected, kTuneLogIdle) ||
         expected == kTuneLogIdle;
}
int16_t TuneLogScale(float value, float scale) {
  const float scaled = value * scale;
  if (!isfinite(scaled)) {
    return 0;
  }
  if (scaled >= 32767.f) {
    return INT16_MAX;
  }
  if (scaled <= -32768.f) {
    return INT16_MIN;
  }
  return (int16_t)(scaled >= 0 ? scaled + .5f : scaled - .5f);
}
