#include "diag_record.h"

#include <float.h>
#include <string.h>

#include "crc32.h"
#include "route_memory.h"

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
                   FLT_MAX_EXP == 128,
               "Diagnostic wire format requires binary32");
static uint32_t Read32(const uint8_t* p) {
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
         (uint32_t)p[3] << 24;
}
static void Write32(uint8_t* p, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) {
    p[i] = (uint8_t)(value >> (8 * i));
  }
}
static float ReadFloat(const uint8_t* p) {
  const uint32_t bits = Read32(p);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}
static uint32_t FloatBits(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}
static void WriteFloat(uint8_t* p, float value) {
  Write32(p, FloatBits(value));
}
static bool Fail(DiagRecord* u, DiagRecordReason reason) {
  if (u != NULL) {
    u->ready = u->receiving = false;
    u->reason = reason;
    u->detail = kRouteAcceptOk;
    u->record.complete = false;
    u->record.phase = kRouteInvalid;
  }
  return false;
}
bool DiagRecordInit(DiagRecord* u, RoutePoint* points, size_t point_capacity,
                    RouteEvent* events, size_t event_capacity) {
  if (u == NULL) {
    return false;
  }
  *u = (DiagRecord){0};
  if (points == NULL || events == NULL || point_capacity < 3 ||
      point_capacity > HUIYA_ROUTE_POINTS || event_capacity < 2 ||
      event_capacity > HUIYA_ROUTE_EVENTS) {
    return false;
  }
  *u = (DiagRecord){.points = points,
                    .events = events,
                    .point_capacity = point_capacity,
                    .event_capacity = event_capacity,
                    .initialized = true};
  u->record.phase = kRouteInvalid;
  return true;
}
uint32_t DiagRecordHeaderCrc(const DiagRecordHeader* h) {
  if (h == NULL) {
    return 0;
  }
  const uint32_t words[] = {h->version,
                            h->contract.version,
                            h->contract.geometry_version,
                            h->contract.marker_quiet_mm,
                            h->point_count,
                            h->event_count,
                            h->payload_bytes,
                            FloatBits(h->config.interval_m),
                            FloatBits(h->config.distance_tolerance_m),
                            h->config.max_pose_age_us,
                            h->config.max_line_age_us};
  uint32_t crc = UINT32_MAX;
  for (size_t i = 0; i < sizeof(words) / sizeof(words[0]); ++i) {
    uint8_t bytes[4];
    Write32(bytes, words[i]);
    crc = Crc32Update(crc, bytes, 4);
  }
  return crc;
}
bool DiagRecordBegin(DiagRecord* u, const DiagRecordHeader* h, bool stopped) {
  if (u == NULL || !u->initialized) {
    return false;
  }
  if (!stopped) {
    return Fail(u, kDiagRecordNotStopped);
  }
  if (h == NULL || h->version != kDiagRecordVersion ||
      h->contract.version != 1 || h->contract.geometry_version != 1 ||
      !RouteMarkerQuietKnown(h->contract.marker_quiet_mm) ||
      h->point_count < 3 || h->point_count > u->point_capacity ||
      h->event_count < 2 || h->event_count > u->event_capacity ||
      (uint64_t)h->point_count * kDiagRecordPointBytes +
              (uint64_t)h->event_count * kDiagRecordEventBytes !=
          h->payload_bytes) {
    return Fail(u, kDiagRecordHeader);
  }
  u->record = (RouteRecord){.phase = kRouteInvalid};
  u->header = *h;
  u->received_bytes = u->partial_bytes = u->rows = 0;
  u->crc_state = DiagRecordHeaderCrc(h);
  u->receiving = true;
  u->ready = false;
  u->reason = kDiagRecordReceiving;
  u->detail = kRouteAcceptOk;
  return true;
}
static void DecodeRow(DiagRecord* u) {
  const uint8_t* p = u->partial;
  if (u->rows < u->header.point_count) {
    // The codes are copied as they are; RouteLoad's acceptance contract
    // refuses the unused angle code -32768 and nonzero codes without Measured.
    u->points[u->rows] = (RoutePoint){
        .elapsed_us = Read32(p),
        .distance_m = ReadFloat(p + 4),
        .x_m = ReadFloat(p + 8),
        .y_m = ReadFloat(p + 12),
        .heading_rad = ReadFloat(p + 16),
        .line_angle_code = (int16_t)(uint16_t)(p[20] | (unsigned)p[21] << 8),
        .line_inset_code = p[22],
        .flags = p[23]};
  } else {
    u->events[u->rows - u->header.point_count] =
        (RouteEvent){.kind = (RouteEventKind)Read32(p),
                     .id = Read32(p + 4),
                     .position_m = ReadFloat(p + 8),
                     .snapshot_distance_m = ReadFloat(p + 12),
                     .detected_elapsed_us = Read32(p + 16),
                     .confirmed_elapsed_us = Read32(p + 20),
                     .snapshot_elapsed_us = Read32(p + 24),
                     .row_index = Read32(p + 28)};
  }
  ++u->rows;
  u->partial_bytes = 0;
}
bool DiagRecordWrite(DiagRecord* u, size_t offset, const uint8_t* data,
                     size_t length, bool stopped) {
  if (u == NULL || !u->initialized) {
    return false;
  }
  if (!stopped) {
    return Fail(u, kDiagRecordNotStopped);
  }
  if (!u->receiving || offset != u->received_bytes) {
    return Fail(u, kDiagRecordOrder);
  }
  if (data == NULL || length == 0 || length > kDiagRecordChunkBytes ||
      length > u->header.payload_bytes - u->received_bytes) {
    return Fail(u, kDiagRecordLength);
  }
  u->crc_state = Crc32Update(u->crc_state, data, length);
  for (size_t i = 0; i < length; ++i) {
    u->partial[u->partial_bytes++] = data[i];
    const size_t row_bytes = u->rows < u->header.point_count
                                 ? kDiagRecordPointBytes
                                 : kDiagRecordEventBytes;
    if (u->partial_bytes == row_bytes) {
      DecodeRow(u);
    }
  }
  u->received_bytes += length;
  return true;
}
bool DiagRecordCommit(DiagRecord* u, bool stopped) {
  if (u == NULL || !u->initialized) {
    return false;
  }
  if (!stopped) {
    return Fail(u, kDiagRecordNotStopped);
  }
  if (!u->receiving || u->received_bytes != u->header.payload_bytes ||
      u->partial_bytes != 0) {
    return Fail(u, kDiagRecordLength);
  }
  if ((u->crc_state ^ UINT32_MAX) != u->header.crc32) {
    return Fail(u, kDiagRecordCrc);
  }
  if (!RouteLoad(&u->record, &u->header.config, &u->header.contract, u->points,
                 u->header.point_count, u->point_capacity, u->events,
                 u->header.event_count, u->event_capacity)) {
    const RouteAcceptReason detail = u->record.accept_reason;
    (void)Fail(u, kDiagRecordSemantic);
    u->detail = detail;  // Which acceptance item refused (plan bench word 77).
    return false;
  }
  u->receiving = false;
  u->ready = true;
  u->reason = kDiagRecordReady;
  return true;
}
void DiagRecordCancel(DiagRecord* u) { (void)Fail(u, kDiagRecordCancelled); }
const RouteRecord* DiagRecordData(const DiagRecord* u) {
  return u != NULL && u->ready && u->record.complete ? &u->record : NULL;
}
static void EncodeRow(const DiagRecord* u, size_t row, uint8_t* p) {
  if (row < u->header.point_count) {
    const RoutePoint* q = &u->points[row];
    Write32(p, q->elapsed_us);
    WriteFloat(p + 4, q->distance_m);
    WriteFloat(p + 8, q->x_m);
    WriteFloat(p + 12, q->y_m);
    WriteFloat(p + 16, q->heading_rad);
    const uint16_t angle = (uint16_t)q->line_angle_code;
    p[20] = (uint8_t)angle;
    p[21] = (uint8_t)(angle >> 8);
    p[22] = q->line_inset_code;
    p[23] = q->flags;
  } else {
    const RouteEvent* e = &u->events[row - u->header.point_count];
    Write32(p, (uint32_t)e->kind);
    Write32(p + 4, e->id);
    WriteFloat(p + 8, e->position_m);
    WriteFloat(p + 12, e->snapshot_distance_m);
    Write32(p + 16, e->detected_elapsed_us);
    Write32(p + 20, e->confirmed_elapsed_us);
    Write32(p + 24, e->snapshot_elapsed_us);
    Write32(p + 28, e->row_index);
  }
}
bool DiagRecordRead(const DiagRecord* u, size_t offset, uint8_t* data,
                    size_t length) {
  if (DiagRecordData(u) == NULL || data == NULL || length == 0 ||
      length > kDiagRecordChunkBytes || offset > u->header.payload_bytes ||
      length > u->header.payload_bytes - offset) {
    return false;
  }
  const size_t point_bytes =
      (size_t)u->header.point_count * kDiagRecordPointBytes;
  for (size_t done = 0; done < length;) {
    const size_t position = offset + done;
    const bool point = position < point_bytes;
    const size_t row_bytes =
        point ? kDiagRecordPointBytes : kDiagRecordEventBytes;
    const size_t relative = point ? position : position - point_bytes;
    const size_t row =
        (point ? 0 : u->header.point_count) + relative / row_bytes;
    const size_t from = relative % row_bytes;
    size_t count = row_bytes - from;
    if (count > length - done) {
      count = length - done;
    }
    uint8_t bytes[kDiagRecordRowBytes];
    EncodeRow(u, row, bytes);
    memcpy(data + done, bytes + from, count);
    done += count;
  }
  return true;
}
