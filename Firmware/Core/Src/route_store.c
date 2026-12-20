#include "route_store.h"

#include <float.h>
#include <string.h>

#include "crc32.h"

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24 &&
                   FLT_MAX_EXP == 128,
               "Store format requires binary32");
// One row size for the exclusion head and its intervals.
_Static_assert(kRouteStoreExclusionHeadBytes == kRouteStoreIntervalBytes,
               "Exclusion rows share one size");

#define ROUTE_STORE_ALIGN(x)                                       \
  (((x) + kRouteStoreProgramBytes - 1) / kRouteStoreProgramBytes * \
   kRouteStoreProgramBytes)
// The largest record (8192 points, 512 events, 128 exclusion intervals) fits
// sectors 1..30, the section offsets starting on a sector boundary.
_Static_assert(
    ROUTE_STORE_ALIGN((size_t)HUIYA_ROUTE_POINTS* kRouteStorePointBytes) +
            ROUTE_STORE_ALIGN((size_t)HUIYA_ROUTE_EVENTS *
                              kRouteStoreEventBytes) +
            ROUTE_STORE_ALIGN((size_t)kRouteStoreConfigBytes) +
            ROUTE_STORE_ALIGN((size_t)kRouteStoreExclusionHeadBytes +
                              (size_t)kRouteExclusionMaxIntervals *
                                  kRouteStoreIntervalBytes) +
            ROUTE_STORE_ALIGN((size_t)kRouteStoreInfoBytes) <=
        (size_t)(kRouteStoreSectionLimit - kRouteStoreSectionOffset),
    "Largest record must fit sectors 1..30");
_Static_assert(kRouteStoreHeaderProgramBytes ==
                   ROUTE_STORE_ALIGN(kRouteStoreHeaderBytes),
               "Header is programmed in 16-byte units");
// The shape of the area (M2a stage 2): header sector first, commit sector
// last, all of it inside Bank 2, and every IO in whole program units.
_Static_assert(kRouteStoreHeaderSector == 0 &&
                   kRouteStoreSectionOffset ==
                       (kRouteStoreHeaderSector + 1) * kRouteStoreSectorBytes,
               "Header sector first and alone");
_Static_assert(kRouteStoreCommitSector == kRouteStoreSectors - 1,
               "Commit sector is the last sector of the area");
_Static_assert(kRouteStoreCommitOffset + kRouteStoreCommitBytes <=
                   kRouteStoreSectors * kRouteStoreSectorBytes,
               "Commit inside the area");
_Static_assert((long)kRouteStoreSectors* kRouteStoreSectorBytes <=
                   kRouteStorePartitionBytes,
               "32 x 8 KiB within the 1 MiB partition");
_Static_assert(kRouteStoreHeaderProgramBytes <= kRouteStoreIoBytes &&
                   kRouteStoreCommitBytes <= kRouteStoreIoBytes,
               "Header and commit each one program");
_Static_assert(kRouteStoreIoBytes % kRouteStoreProgramBytes == 0 &&
                   kRouteStoreSectorBytes % kRouteStoreProgramBytes == 0,
               "IO chunks keep 16-byte alignment");

static const uint8_t kHeaderMagic[4] = {'H', 'R', 'S', 'H'};
static const uint8_t kCommitMagic[4] = {'H', 'R', 'S', 'C'};
enum {
  kHeaderCrcAt = kRouteStoreHeaderBytes - 4,
  kSectionTableAt = 28,
  kSummaryAt = kSectionTableAt + 16 * kRouteStoreSectionCount,
  kLineKnown = 1u << 0,
  kLinePolarityKnown = 1u << 1,
  kLineBlack = 1u << 2,
  kExclusionPresent = 1u << 0,
  kExclusionComplete = 1u << 1,
};
_Static_assert(kSummaryAt + 28 == kHeaderCrcAt, "Header field table");

static uint32_t Read32(const uint8_t* p) {
  return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 |
         (uint32_t)p[3] << 24;
}
static void Write32(uint8_t* p, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) {
    p[i] = (uint8_t)(value >> (8 * i));
  }
}
static uint32_t FloatBits(float value) {
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  return bits;
}
static float ReadFloat(const uint8_t* p) {
  const uint32_t bits = Read32(p);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}
static void WriteFloat(uint8_t* p, float value) {
  Write32(p, FloatBits(value));
}
static bool Erased(const uint8_t* p, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    if (p[i] != 0xFF) {
      return false;
    }
  }
  return true;
}

// The acquisition contract RouteLoad accepts.
static bool ContractKnown(const RouteContract* c) {
  return c->version == 1 && c->geometry_version == 1 &&
         RouteMarkerQuietKnown(c->marker_quiet_mm);
}
static uint32_t LineFlags(const RouteStoreLineIdentity* line) {
  return (line->known ? kLineKnown : 0u) |
         (line->polarity_known ? kLinePolarityKnown : 0u) |
         (line->black_line ? kLineBlack : 0u);
}
static bool ReadLine(const uint8_t* p, RouteStoreLineIdentity* line) {
  const uint32_t flags = Read32(p + 8);
  *line = (RouteStoreLineIdentity){
      .geometry_id = Read32(p),
      .calibration_id = Read32(p + 4),
      .known = (flags & kLineKnown) != 0,
      .polarity_known = (flags & kLinePolarityKnown) != 0,
      .black_line = (flags & kLineBlack) != 0};
  return (flags & ~(uint32_t)(kLineKnown | kLinePolarityKnown | kLineBlack)) ==
         0;
}
static void WriteLine(uint8_t* p, const RouteStoreLineIdentity* line) {
  Write32(p, line->geometry_id);
  Write32(p + 4, line->calibration_id);
  Write32(p + 8, LineFlags(line));
}
static bool LineEqual(const RouteStoreLineIdentity* a,
                      const RouteStoreLineIdentity* b) {
  return a->geometry_id == b->geometry_id &&
         a->calibration_id == b->calibration_id && LineFlags(a) == LineFlags(b);
}

// ---- Layout -----------------------------------------------------------------
static size_t RowBytes(uint32_t kind) {
  switch (kind) {
    case kRouteStoreSectionPoints:
      return kRouteStorePointBytes;
    case kRouteStoreSectionEvents:
      return kRouteStoreEventBytes;
    case kRouteStoreSectionConfig:
      return kRouteStoreConfigBytes;
    case kRouteStoreSectionExclusions:
      return kRouteStoreIntervalBytes;
    case kRouteStoreSectionInfo:
      return kRouteStoreInfoBytes;
    default:
      return 0;
  }
}
static void Layout(RouteStoreSection* s, size_t points, size_t events,
                   size_t intervals) {
  const uint32_t lengths[kRouteStoreSectionCount] = {
      (uint32_t)(points * kRouteStorePointBytes),
      (uint32_t)(events * kRouteStoreEventBytes), kRouteStoreConfigBytes,
      (uint32_t)(kRouteStoreExclusionHeadBytes +
                 intervals * kRouteStoreIntervalBytes),
      kRouteStoreInfoBytes};
  uint32_t offset = kRouteStoreSectionOffset;
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    s[i] = (RouteStoreSection){
        .kind = i + 1, .offset = offset, .length = lengths[i]};
    offset = ROUTE_STORE_ALIGN(offset + lengths[i]);
  }
}
static uint32_t AreaEnd(const RouteStoreHeader* h) {
  const RouteStoreSection* last = &h->sections[kRouteStoreSectionCount - 1];
  return ROUTE_STORE_ALIGN(last->offset + last->length);
}
size_t RouteStoreAreaBytes(size_t points, size_t events, size_t intervals) {
  RouteStoreHeader h;
  Layout(h.sections, points, events, intervals);
  return AreaEnd(&h) - kRouteStoreSectionOffset;
}
// The only v1 layout: kinds in order, packed on 16-byte boundaries from
// sector 1, every section holding whole rows and at least one, the counts
// within the record limits and the summary's point count the points'.
static bool LayoutValid(const RouteStoreHeader* h) {
  const RouteStoreSection* s = h->sections;
  if (s[0].length % kRouteStorePointBytes != 0 ||
      s[1].length % kRouteStoreEventBytes != 0 ||
      s[3].length < kRouteStoreExclusionHeadBytes ||
      (s[3].length - kRouteStoreExclusionHeadBytes) %
              kRouteStoreIntervalBytes !=
          0) {
    return false;
  }
  const size_t points = s[0].length / kRouteStorePointBytes;
  const size_t events = s[1].length / kRouteStoreEventBytes;
  const size_t intervals =
      (s[3].length - kRouteStoreExclusionHeadBytes) / kRouteStoreIntervalBytes;
  if (points == 0 || points > HUIYA_ROUTE_POINTS || events == 0 ||
      events > HUIYA_ROUTE_EVENTS || intervals > kRouteExclusionMaxIntervals ||
      h->summary.point_count != points) {
    return false;
  }
  RouteStoreSection expected[kRouteStoreSectionCount];
  Layout(expected, points, events, intervals);
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    if (s[i].kind != expected[i].kind || s[i].offset != expected[i].offset ||
        s[i].length != expected[i].length) {
      return false;
    }
  }
  return AreaEnd(h) <= kRouteStoreSectionLimit;
}

// ---- Header and commit
// -------------------------------------------------------
static void EncodeHeader(const RouteStoreHeader* h, uint8_t* out) {
  memset(out, 0, kRouteStoreHeaderProgramBytes);
  memcpy(out, kHeaderMagic, 4);
  Write32(out + 4, h->version);
  Write32(out + 8, h->generation);
  Write32(out + 12, h->contract.version);
  Write32(out + 16, h->contract.geometry_version);
  Write32(out + 20, h->contract.marker_quiet_mm);
  Write32(out + 24, kRouteStoreSectionCount);
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    uint8_t* p = out + kSectionTableAt + 16 * i;
    Write32(p, h->sections[i].kind);
    Write32(p + 4, h->sections[i].offset);
    Write32(p + 8, h->sections[i].length);
    Write32(p + 12, h->sections[i].crc);
  }
  uint8_t* p = out + kSummaryAt;
  Write32(p, h->summary.point_count);
  WriteFloat(p + 4, h->summary.start_goal_m);
  Write32(p + 8, h->summary.firmware_id);
  Write32(p + 12, h->summary.record_id);
  WriteLine(p + 16, &h->summary.line);
  Write32(out + kHeaderCrcAt, Crc32(out, kHeaderCrcAt));
}
// Erased: None. Then magic, version (an unknown format is not parsed
// further), CRC, contract versions and the layout.
static RouteStoreReason ParseHeader(const uint8_t* b, RouteStoreHeader* h) {
  if (Erased(b, kRouteStoreHeaderBytes)) {
    return kRouteStoreNone;
  }
  if (memcmp(b, kHeaderMagic, 4) != 0) {
    return kRouteStoreCrc;
  }
  if (Read32(b + 4) != kRouteStoreFormatVersion) {
    return kRouteStoreVersion;
  }
  if (Crc32(b, kHeaderCrcAt) != Read32(b + kHeaderCrcAt)) {
    return kRouteStoreCrc;
  }
  *h = (RouteStoreHeader){.version = Read32(b + 4),
                          .generation = Read32(b + 8),
                          .contract = {.version = Read32(b + 12),
                                       .geometry_version = Read32(b + 16),
                                       .marker_quiet_mm = Read32(b + 20)},
                          .crc = Read32(b + kHeaderCrcAt)};
  if (!ContractKnown(&h->contract)) {
    return kRouteStoreVersion;
  }
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    const uint8_t* p = b + kSectionTableAt + 16 * i;
    h->sections[i] = (RouteStoreSection){.kind = Read32(p),
                                         .offset = Read32(p + 4),
                                         .length = Read32(p + 8),
                                         .crc = Read32(p + 12)};
  }
  const uint8_t* p = b + kSummaryAt;
  h->summary = (RouteStoreSummary){.generation = h->generation,
                                   .point_count = Read32(p),
                                   .start_goal_m = ReadFloat(p + 4),
                                   .firmware_id = Read32(p + 8),
                                   .record_id = Read32(p + 12)};
  if (Read32(b + 24) != kRouteStoreSectionCount ||
      !ReadLine(p + 16, &h->summary.line) || !LayoutValid(h)) {
    return kRouteStoreLayout;
  }
  return kRouteStoreOk;
}
static void EncodeCommit(const RouteStoreHeader* h, uint8_t* out) {
  memcpy(out, kCommitMagic, 4);
  Write32(out + 4, h->generation);
  Write32(out + 8, h->crc);
  Write32(out + 12, Crc32(out, 12));
}
RouteStoreReason RouteStoreInspect(const uint8_t* header_bytes,
                                   const uint8_t* commit_bytes,
                                   RouteStoreHeader* header,
                                   RouteStoreSummary* summary) {
  if (header_bytes == NULL || commit_bytes == NULL) {
    return kRouteStoreInput;
  }
  RouteStoreHeader h = {0};
  const RouteStoreReason header_reason = ParseHeader(header_bytes, &h);
  // The commit is erased first and written last: without it a save stopped.
  if (Erased(commit_bytes, kRouteStoreCommitBytes)) {
    return header_reason == kRouteStoreNone ? kRouteStoreNone
                                            : kRouteStoreInterrupted;
  }
  if (memcmp(commit_bytes, kCommitMagic, 4) != 0 ||
      Crc32(commit_bytes, 12) != Read32(commit_bytes + 12)) {
    return kRouteStoreCrc;
  }
  if (header_reason == kRouteStoreNone) {
    return kRouteStoreMismatch;  // A commit without any header.
  }
  if (header_reason != kRouteStoreOk) {
    return header_reason;
  }
  if (Read32(commit_bytes + 4) != h.generation ||
      Read32(commit_bytes + 8) != h.crc) {
    return kRouteStoreMismatch;
  }
  if (header != NULL) {
    *header = h;
  }
  if (summary != NULL) {
    *summary = h.summary;
  }
  return kRouteStoreOk;
}

// ---- Rows -------------------------------------------------------------------
static void EncodePoint(const RoutePoint* q, uint8_t* p) {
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
}
static RoutePoint DecodePoint(const uint8_t* p) {
  return (RoutePoint){
      .elapsed_us = Read32(p),
      .distance_m = ReadFloat(p + 4),
      .x_m = ReadFloat(p + 8),
      .y_m = ReadFloat(p + 12),
      .heading_rad = ReadFloat(p + 16),
      .line_angle_code = (int16_t)(uint16_t)(p[20] | (unsigned)p[21] << 8),
      .line_inset_code = p[22],
      .flags = p[23]};
}
static void EncodeEvent(const RouteEvent* e, uint8_t* p) {
  Write32(p, (uint32_t)e->kind);
  Write32(p + 4, e->id);
  WriteFloat(p + 8, e->position_m);
  WriteFloat(p + 12, e->snapshot_distance_m);
  Write32(p + 16, e->detected_elapsed_us);
  Write32(p + 20, e->confirmed_elapsed_us);
  Write32(p + 24, e->snapshot_elapsed_us);
  Write32(p + 28, e->row_index);
}
static RouteEvent DecodeEvent(const uint8_t* p) {
  // Kinds are copied as they are; RouteLoad's contract refuses unknown ones.
  return (RouteEvent){.kind = (RouteEventKind)Read32(p),
                      .id = Read32(p + 4),
                      .position_m = ReadFloat(p + 8),
                      .snapshot_distance_m = ReadFloat(p + 12),
                      .detected_elapsed_us = Read32(p + 16),
                      .confirmed_elapsed_us = Read32(p + 20),
                      .snapshot_elapsed_us = Read32(p + 24),
                      .row_index = Read32(p + 28)};
}
static void EncodeInterval(const RouteExclusionInterval* i, uint8_t* p) {
  WriteFloat(p, i->begin_m);
  WriteFloat(p + 4, i->end_m);
  Write32(p + 8, i->first_row);
  Write32(p + 12, i->last_row);
  p[16] = (uint8_t)i->reasons;
  p[17] = (uint8_t)(i->reasons >> 8);
  p[18] = i->sources;
  p[19] = i->quality;
}
static RouteExclusionInterval DecodeInterval(const uint8_t* p) {
  return (RouteExclusionInterval){
      .begin_m = ReadFloat(p),
      .end_m = ReadFloat(p + 4),
      .first_row = Read32(p + 8),
      .last_row = Read32(p + 12),
      .reasons = (uint16_t)(p[16] | (unsigned)p[17] << 8),
      .sources = p[18],
      .quality = p[19]};
}
static void EncodeInfo(const RouteStoreInfo* info, uint8_t* p) {
  Write32(p, info->record_id);
  WriteLine(p + 4, &info->line);
  WriteFloat(p + 16, info->wheel_radius_m);
  Write32(p + 20, info->firmware_id);
  Write32(p + 24, info->point_count);
  WriteFloat(p + 28, info->start_goal_m);
}
static bool RowsWithin(const RouteExclusion* e, size_t points) {
  for (size_t i = 0; i < e->count; ++i) {
    if (e->intervals[i].last_row >= points) {
      return false;
    }
  }
  return true;
}

// ---- Writer -----------------------------------------------------------------
RouteStoreReason RouteStoreWriterInit(
    RouteStoreWriter* w, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, uint32_t generation, bool* exclusions_stored) {
  if (exclusions_stored != NULL) {
    *exclusions_stored = false;
  }
  if (w == NULL) {
    return kRouteStoreInput;
  }
  *w = (RouteStoreWriter){0};
  if (record == NULL || contract == NULL || info == NULL || !record->complete ||
      record->phase != kRouteComplete || !ContractKnown(contract) ||
      !RouteRecordAcceptable(record, NULL)) {
    return kRouteStoreInput;
  }
  const bool keep = exclusions != NULL && RouteExclusionValidate(exclusions) &&
                    RowsWithin(exclusions, record->point_count);
  w->record = record;
  w->exclusions = keep ? exclusions : NULL;
  w->contract = *contract;
  w->info = *info;
  w->info.point_count = (uint32_t)record->point_count;
  // Goal minus Start event, the way RouteLoad sets goal_m and start_m.
  w->info.start_goal_m = record->events[record->event_count - 1].position_m -
                         record->events[0].position_m;
  w->header =
      (RouteStoreHeader){.version = kRouteStoreFormatVersion,
                         .generation = generation,
                         .contract = *contract,
                         .summary = {.generation = generation,
                                     .point_count = w->info.point_count,
                                     .firmware_id = w->info.firmware_id,
                                     .record_id = w->info.record_id,
                                     .start_goal_m = w->info.start_goal_m,
                                     .line = w->info.line}};
  Layout(w->header.sections, record->point_count, record->event_count,
         keep ? exclusions->count : 0);
  if (!LayoutValid(&w->header)) {
    *w = (RouteStoreWriter){0};
    return kRouteStoreInput;
  }
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    w->crc_state[i] = UINT32_MAX;
  }
  w->offset = kRouteStoreSectionOffset;
  w->end = AreaEnd(&w->header);
  w->initialized = true;
  if (exclusions_stored != NULL) {
    *exclusions_stored = keep;
  }
  return kRouteStoreOk;
}
static void EncodeRow(const RouteStoreWriter* w, unsigned section, size_t row,
                      uint8_t* p) {
  switch (section + 1) {
    case kRouteStoreSectionPoints:
      EncodePoint(&w->record->points[row], p);
      break;
    case kRouteStoreSectionEvents:
      EncodeEvent(&w->record->events[row], p);
      break;
    case kRouteStoreSectionConfig:
      WriteFloat(p, w->record->config.interval_m);
      WriteFloat(p + 4, w->record->config.distance_tolerance_m);
      Write32(p + 8, w->record->config.max_pose_age_us);
      Write32(p + 12, w->record->config.max_line_age_us);
      Write32(p + 16, w->contract.version);
      Write32(p + 20, w->contract.geometry_version);
      Write32(p + 24, w->contract.marker_quiet_mm);
      break;
    case kRouteStoreSectionExclusions: {
      const RouteExclusion* e = w->exclusions;
      if (row > 0) {
        EncodeInterval(&e->intervals[row - 1], p);
      } else if (e == NULL) {
        memset(p, 0, kRouteStoreExclusionHeadBytes);
      } else {
        Write32(p, kExclusionPresent | (e->complete ? kExclusionComplete : 0));
        Write32(p + 4, e->version);
        Write32(p + 8, e->geometry_version);
        Write32(p + 12, e->marker_quiet_mm);
        Write32(p + 16, (uint32_t)e->count);
      }
      break;
    }
    default:
      EncodeInfo(&w->info, p);
      break;
  }
}
size_t RouteStoreWriterNext(RouteStoreWriter* w, uint8_t* out, size_t size) {
  if (w == NULL || !w->initialized || w->sealed || out == NULL || size == 0 ||
      size % kRouteStoreProgramBytes != 0) {
    return 0;
  }
  if (size > w->end - w->offset) {
    size = w->end - w->offset;
  }
  for (size_t done = 0; done < size;) {
    const uint32_t at = w->offset + (uint32_t)done;
    unsigned i = 0;
    while (i < kRouteStoreSectionCount &&
           at >= w->header.sections[i].offset + w->header.sections[i].length) {
      ++i;
    }
    size_t take = size - done;
    if (i == kRouteStoreSectionCount || at < w->header.sections[i].offset) {
      const uint32_t next =
          i == kRouteStoreSectionCount ? w->end : w->header.sections[i].offset;
      if (take > next - at) {
        take = next - at;
      }
      memset(out + done, 0, take);
    } else {
      const RouteStoreSection* s = &w->header.sections[i];
      const size_t row_bytes = RowBytes(s->kind);
      const size_t relative = at - s->offset;
      const size_t from = relative % row_bytes;
      if (take > row_bytes - from) {
        take = row_bytes - from;
      }
      uint8_t row[32];
      EncodeRow(w, i, relative / row_bytes, row);
      memcpy(out + done, row + from, take);
      w->crc_state[i] = Crc32Update(w->crc_state[i], out + done, take);
    }
    done += take;
  }
  w->offset += (uint32_t)size;
  if (w->offset == w->end) {
    for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
      w->header.sections[i].crc = w->crc_state[i] ^ UINT32_MAX;
    }
    uint8_t bytes[kRouteStoreHeaderProgramBytes];
    EncodeHeader(&w->header, bytes);
    w->header.crc = Read32(bytes + kHeaderCrcAt);
    w->sealed = true;
  }
  return size;
}
bool RouteStoreWriterHeader(const RouteStoreWriter* w,
                            uint8_t out[kRouteStoreHeaderProgramBytes]) {
  if (w == NULL || !w->sealed || out == NULL) {
    return false;
  }
  EncodeHeader(&w->header, out);
  return true;
}
bool RouteStoreWriterCommit(const RouteStoreWriter* w,
                            uint8_t out[kRouteStoreCommitBytes]) {
  if (w == NULL || !w->sealed || out == NULL) {
    return false;
  }
  EncodeCommit(&w->header, out);
  return true;
}

bool RouteStoreWriterRead(const RouteStoreWriter* w, uint32_t offset,
                          uint8_t* out, size_t size) {
  const uint32_t limit = kRouteStoreCommitOffset + kRouteStoreCommitBytes;
  if (w == NULL || !w->sealed || out == NULL || offset > limit ||
      size > limit - offset) {
    return false;
  }
  for (size_t done = 0; done < size;) {
    const uint32_t at = offset + (uint32_t)done;
    uint8_t row[kRouteStoreHeaderProgramBytes];
    size_t from = 0, take = size - done;
    if (at < kRouteStoreHeaderProgramBytes) {
      EncodeHeader(&w->header, row);
      from = at;
      if (take > sizeof(row) - from) {
        take = sizeof(row) - from;
      }
    } else if (at >= kRouteStoreCommitOffset) {
      EncodeCommit(&w->header, row);
      from = at - kRouteStoreCommitOffset;
      if (take > kRouteStoreCommitBytes - from) {
        take = kRouteStoreCommitBytes - from;
      }
    } else {
      uint32_t next = kRouteStoreCommitOffset;
      bool found = false;
      for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
        const RouteStoreSection* s = &w->header.sections[i];
        if (at < s->offset) {
          next = s->offset;
          break;
        }
        if (at < s->offset + s->length) {
          const size_t bytes = RowBytes(s->kind);
          from = (at - s->offset) % bytes;
          EncodeRow(w, i, (at - s->offset) / bytes, row);
          if (take > bytes - from) {
            take = bytes - from;
          }
          found = true;
          break;
        }
        const uint32_t end = ROUTE_STORE_ALIGN(s->offset + s->length);
        if (at < end) {
          next = end;
          break;
        }
      }
      if (!found) {
        if (take > next - at) {
          take = next - at;
        }
        // Only inter-section alignment bytes were programmed as zero.
        memset(out + done,
               at >= kRouteStoreSectionOffset && at < w->end ? 0 : 0xff, take);
        done += take;
        continue;
      }
    }
    memcpy(out + done, row + from, take);
    done += take;
  }
  return true;
}

// ---- Reader -----------------------------------------------------------------
// Keeps the destinations invalid: the record not complete (its accept_reason
// stays), no exclusions, an empty info. Ends the load.
static bool Fail(RouteStoreReader* r, RouteStoreReason reason,
                 RouteStoreSectionKind section) {
  r->active = false;
  r->result = (RouteStoreLoadResult){
      .reason = reason, .section = section, .accept = r->result.accept};
  if (r->record != NULL) {
    r->record->complete = false;
    r->record->phase = kRouteInvalid;
  }
  if (r->exclusions != NULL) {
    *r->exclusions = (RouteExclusion){0};
  }
  if (r->info != NULL) {
    *r->info = (RouteStoreInfo){0};
  }
  return false;
}
bool RouteStoreReaderBegin(RouteStoreReader* r,
                           const RouteStoreStorage* storage,
                           RouteRecord* record, RouteExclusion* exclusions,
                           RouteStoreInfo* info, const uint8_t* header_bytes,
                           const uint8_t* commit_bytes) {
  // Destinations first, before any check.
  if (record != NULL) {
    *record = (RouteRecord){.phase = kRouteInvalid};
  }
  if (exclusions != NULL) {
    *exclusions = (RouteExclusion){0};
  }
  if (info != NULL) {
    *info = (RouteStoreInfo){0};
  }
  if (r == NULL) {
    return false;
  }
  *r = (RouteStoreReader){
      .record = record, .exclusions = exclusions, .info = info};
  if (storage == NULL || record == NULL || exclusions == NULL || info == NULL ||
      storage->points == NULL || storage->events == NULL ||
      storage->intervals == NULL || storage->interval_capacity == 0 ||
      storage->interval_capacity > kRouteExclusionMaxIntervals) {
    return Fail(r, kRouteStoreInput, kRouteStoreSectionNone);
  }
  const RouteStoreReason reason =
      RouteStoreInspect(header_bytes, commit_bytes, &r->header, NULL);
  if (reason != kRouteStoreOk) {
    return Fail(r, reason, kRouteStoreSectionNone);
  }
  if (r->header.summary.point_count > storage->point_capacity ||
      r->header.sections[1].length / kRouteStoreEventBytes >
          storage->event_capacity) {
    return Fail(r, kRouteStoreInput, kRouteStoreSectionNone);
  }
  r->storage = *storage;
  r->crc_state = UINT32_MAX;
  r->offset = kRouteStoreSectionOffset;
  r->end = AreaEnd(&r->header);
  r->active = true;
  return true;
}
static bool DecodeRow(RouteStoreReader* r) {
  const uint8_t* p = r->partial;
  switch (r->section + 1) {
    case kRouteStoreSectionPoints:
      r->storage.points[r->row] = DecodePoint(p);
      return true;
    case kRouteStoreSectionEvents:
      r->storage.events[r->row] = DecodeEvent(p);
      return true;
    case kRouteStoreSectionConfig:
      r->config = (RouteRecordConfig){.interval_m = ReadFloat(p),
                                      .distance_tolerance_m = ReadFloat(p + 4),
                                      .max_pose_age_us = Read32(p + 8),
                                      .max_line_age_us = Read32(p + 12)};
      r->contract = (RouteContract){.version = Read32(p + 16),
                                    .geometry_version = Read32(p + 20),
                                    .marker_quiet_mm = Read32(p + 24)};
      return true;
    case kRouteStoreSectionExclusions:
      if (r->row == 0) {
        const RouteStoreSection* s = &r->header.sections[r->section];
        r->exclusion_flags = Read32(p);
        r->exclusion_version = Read32(p + 4);
        r->exclusion_geometry = Read32(p + 8);
        r->exclusion_quiet = Read32(p + 12);
        r->exclusion_count = Read32(p + 16);
        const uint32_t rows = (s->length - kRouteStoreExclusionHeadBytes) /
                              kRouteStoreIntervalBytes;
        return (r->exclusion_flags &
                ~(uint32_t)(kExclusionPresent | kExclusionComplete)) == 0 &&
               r->exclusion_count == rows &&
               ((r->exclusion_flags & kExclusionPresent) != 0 || rows == 0);
      }
      if (r->row - 1 < r->storage.interval_capacity) {
        r->storage.intervals[r->row - 1] = DecodeInterval(p);
      }
      return true;
    default:
      r->decoded = (RouteStoreInfo){.record_id = Read32(p),
                                    .wheel_radius_m = ReadFloat(p + 16),
                                    .firmware_id = Read32(p + 20),
                                    .point_count = Read32(p + 24),
                                    .start_goal_m = ReadFloat(p + 28)};
      return ReadLine(p + 4, &r->decoded.line);
  }
}
bool RouteStoreReaderFeed(RouteStoreReader* r, uint32_t offset,
                          const uint8_t* data, size_t size) {
  if (r == NULL || !r->active) {
    return false;
  }
  if (data == NULL || size == 0 || offset != r->offset ||
      size > r->end - r->offset) {
    return Fail(r, kRouteStoreInput, kRouteStoreSectionNone);
  }
  for (size_t done = 0; done < size;) {
    size_t take = size - done;
    if (r->section == kRouteStoreSectionCount) {
      r->offset += (uint32_t)take;  // Padding after the last section.
      done += take;
      continue;
    }
    const RouteStoreSection* s = &r->header.sections[r->section];
    if (r->offset < s->offset) {
      if (take > s->offset - r->offset) {
        take = s->offset - r->offset;  // Padding before this section.
      }
      r->offset += (uint32_t)take;
      done += take;
      continue;
    }
    const size_t row_bytes = RowBytes(s->kind);
    if (take > row_bytes - r->partial_bytes) {
      take = row_bytes - r->partial_bytes;
    }
    r->crc_state = Crc32Update(r->crc_state, data + done, take);
    memcpy(r->partial + r->partial_bytes, data + done, take);
    r->partial_bytes += take;
    r->offset += (uint32_t)take;
    done += take;
    if (r->partial_bytes < row_bytes) {
      continue;
    }
    if (!DecodeRow(r)) {
      return Fail(r, kRouteStoreLayout, (RouteStoreSectionKind)s->kind);
    }
    r->partial_bytes = 0;
    ++r->row;
    if (r->offset == s->offset + s->length) {
      if ((r->crc_state ^ UINT32_MAX) != s->crc) {
        return Fail(r, kRouteStoreCrc, (RouteStoreSectionKind)s->kind);
      }
      ++r->section;
      r->row = 0;
      r->crc_state = UINT32_MAX;
    }
  }
  return true;
}
uint32_t RouteStoreReaderRemaining(const RouteStoreReader* r) {
  return r != NULL && r->active ? r->end - r->offset : 0;
}
static bool InfoMatchesSummary(const RouteStoreInfo* info,
                               const RouteStoreSummary* s) {
  return info->point_count == s->point_count &&
         info->firmware_id == s->firmware_id &&
         info->record_id == s->record_id &&
         FloatBits(info->start_goal_m) == FloatBits(s->start_goal_m) &&
         LineEqual(&info->line, &s->line);
}
bool RouteStoreReaderFinish(RouteStoreReader* r) {
  if (r == NULL || !r->active) {
    return false;
  }
  if (r->offset != r->end) {
    return Fail(r, kRouteStoreInput, kRouteStoreSectionNone);
  }
  const RouteContract* h = &r->header.contract;
  if (r->contract.version != h->version ||
      r->contract.geometry_version != h->geometry_version ||
      r->contract.marker_quiet_mm != h->marker_quiet_mm) {
    return Fail(r, kRouteStoreMismatch, kRouteStoreSectionConfig);
  }
  if (!InfoMatchesSummary(&r->decoded, &r->header.summary)) {
    return Fail(r, kRouteStoreMismatch, kRouteStoreSectionInfo);
  }
  const size_t points = r->header.summary.point_count;
  const size_t events = r->header.sections[1].length / kRouteStoreEventBytes;
  if (!RouteLoad(r->record, &r->config, &r->contract, r->storage.points, points,
                 r->storage.point_capacity, r->storage.events, events,
                 r->storage.event_capacity)) {
    r->result.accept = r->record->accept_reason;
    return Fail(r, kRouteStoreRefused, kRouteStoreSectionNone);
  }
  // The display copy agrees with the record RouteLoad accepted.
  if (FloatBits(r->decoded.start_goal_m) !=
      FloatBits(r->record->goal_m - r->record->start_m)) {
    return Fail(r, kRouteStoreMismatch, kRouteStoreSectionInfo);
  }
  r->active = false;
  r->result =
      (RouteStoreLoadResult){.reason = kRouteStoreOk, .accept = kRouteAcceptOk};
  if ((r->exclusion_flags & kExclusionPresent) != 0) {
    const RouteExclusion e = {
        .intervals = r->storage.intervals,
        .count = r->exclusion_count,
        .capacity = r->storage.interval_capacity,
        .version = r->exclusion_version,
        .geometry_version = r->exclusion_geometry,
        .marker_quiet_mm = r->exclusion_quiet,
        .complete = (r->exclusion_flags & kExclusionComplete) != 0,
        .sealed = true};
    // Only the exclusions fail here; the record still loads.
    if (r->exclusion_count <= r->storage.interval_capacity &&
        RouteExclusionValidate(&e) && RowsWithin(&e, points)) {
      *r->exclusions = e;
      r->result.exclusions_attached = true;
    } else {
      r->result.exclusions_dropped = true;
    }
  }
  *r->info = r->decoded;
  return true;
}

// ---- Generation -------------------------------------------------------------
uint32_t RouteStoreNextGeneration(const uint8_t* header_bytes) {
  uint32_t last = 0;
  if (header_bytes != NULL && memcmp(header_bytes, kHeaderMagic, 4) == 0 &&
      Crc32(header_bytes, kHeaderCrcAt) ==
          Read32(header_bytes + kHeaderCrcAt)) {
    last = Read32(header_bytes + 8);
  }
  return last == UINT32_MAX ? 1u : last + 1u;
}

// ---- Job --------------------------------------------------------------------
enum {
  // Save.
  kSaveProbeHeader,
  kSaveReadHeader,
  kSaveEraseCommit,
  kSaveErase,
  kSaveProgram,
  kSaveVerifyProbe,
  kSaveVerifyRead,
  kSaveHeaderProgram,
  kSaveHeaderProbe,
  kSaveHeaderRead,
  kSaveCommitProgram,
  kSaveCommitProbe,
  kSaveCommitRead,
  // Inspect and the start of Load.
  kCheckProbeHeader,
  kCheckProbeCommit,
  kCheckReadHeader,
  kCheckReadCommit,
  // Load.
  kLoadProbe,
  kLoadRead,
};

static unsigned SectorOf(uint32_t offset) {
  return offset / kRouteStoreSectorBytes;
}
// The bytes from offset to the next sector boundary, the pass end or the IO
// limit, whichever comes first.
static size_t Chunk(uint32_t offset, uint32_t end) {
  const uint32_t sector_end = (SectorOf(offset) + 1u) * kRouteStoreSectorBytes;
  uint32_t limit = end < sector_end ? end : sector_end;
  if (limit - offset > kRouteStoreIoBytes) {
    limit = offset + kRouteStoreIoBytes;
  }
  return limit - offset;
}
static void InvalidateLoad(RouteStoreJob* j) {
  j->reader.active = false;
  if (j->record != NULL) {
    j->record->complete = false;
    j->record->phase = kRouteInvalid;
  }
  if (j->exclusions != NULL) {
    *j->exclusions = (RouteExclusion){0};
  }
  if (j->info != NULL) {
    *j->info = (RouteStoreInfo){0};
  }
}
static RouteStoreJobPhase JobFail(RouteStoreJob* j, RouteStoreReason reason,
                                  RouteStoreSectionKind section) {
  j->phase = kRouteStoreJobFailed;
  j->reason = reason;
  j->section = section;
  if (j->kind == kRouteStoreJobLoad) {
    InvalidateLoad(j);
    // The reader's result says the same as the job (never Ok on failure).
    j->reader.result.reason = reason;
    j->reader.result.section = section;
  }
  return j->phase;
}
static RouteStoreJobPhase JobDone(RouteStoreJob* j) {
  j->phase = kRouteStoreJobDone;
  j->reason = kRouteStoreOk;
  j->section = kRouteStoreSectionNone;
  return j->phase;
}
// After starting an operation: wait for it, then go to `next`. On Error fail
// with `error`, or skip to `skip` when error is Ok.
static RouteStoreJobPhase Await(RouteStoreJob* j, bool started, unsigned next,
                                RouteStoreReason error, unsigned skip) {
  if (!started) {
    return JobFail(j, kRouteStoreIo, kRouteStoreSectionNone);
  }
  j->io_pending = true;
  j->wait_next = next;
  j->wait_error = error;
  j->wait_skip = skip;
  return j->phase;
}
static RouteStoreJobPhase Probe(RouteStoreJob* j, unsigned sector,
                                unsigned next) {
  return Await(j, j->io.probe(j->io.context, sector), next, kRouteStoreEcc, 0);
}
static RouteStoreJobPhase Read(RouteStoreJob* j, uint32_t offset, uint8_t* data,
                               size_t size) {
  if (!j->io.read(j->io.context, offset, data, size)) {
    return JobFail(j, kRouteStoreIo, kRouteStoreSectionNone);
  }
  return j->phase;
}

bool RouteStoreJobInit(RouteStoreJob* j, const RouteStoreIo* io) {
  if (j == NULL || io == NULL || io->probe == NULL || io->read == NULL ||
      io->erase == NULL || io->program == NULL || io->poll == NULL) {
    return false;
  }
  *j = (RouteStoreJob){.io = *io};
  return true;
}
static bool Startable(const RouteStoreJob* j) {
  return j != NULL && j->io.poll != NULL && !RouteStoreJobActive(j);
}
static void Start(RouteStoreJob* j, RouteStoreJobKind kind, unsigned stage) {
  j->kind = kind;
  j->phase = kRouteStoreJobBusy;
  j->reason = kRouteStoreOk;
  j->section = kRouteStoreSectionNone;
  j->stage = stage;
  j->header_read = j->commit_started = false;
}

RouteStoreReason RouteStoreJobBeginSave(
    RouteStoreJob* j, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, bool outputs_off, bool* exclusions_stored) {
  if (exclusions_stored != NULL) {
    *exclusions_stored = false;
  }
  if (!Startable(j)) {
    return kRouteStoreInput;
  }
  if (!outputs_off) {
    return kRouteStoreOutputsOn;
  }
  // The generation is set once sectors 0 and 31 are read.
  RouteStoreWriter writer;
  const RouteStoreReason reason = RouteStoreWriterInit(
      &writer, record, exclusions, contract, info, 0, exclusions_stored);
  if (reason != kRouteStoreOk) {
    return reason;
  }
  j->writer = writer;
  j->last_sector = SectorOf(writer.end - 1u);
  j->generation = 0;
  Start(j, kRouteStoreJobSave, kSaveProbeHeader);
  return kRouteStoreOk;
}
RouteStoreReason RouteStoreJobBeginInspect(RouteStoreJob* j, bool outputs_off) {
  if (!Startable(j)) {
    return kRouteStoreInput;
  }
  if (!outputs_off) {
    return kRouteStoreOutputsOn;
  }
  j->summary = (RouteStoreSummary){0};
  Start(j, kRouteStoreJobInspect, kCheckProbeHeader);
  return kRouteStoreOk;
}
RouteStoreReason RouteStoreJobBeginLoad(
    RouteStoreJob* j, const RouteStoreStorage* storage, RouteRecord* record,
    RouteExclusion* exclusions, RouteStoreInfo* info, bool outputs_off) {
  if (!Startable(j) || storage == NULL || record == NULL ||
      exclusions == NULL || info == NULL) {
    return kRouteStoreInput;
  }
  if (!outputs_off) {
    return kRouteStoreOutputsOn;
  }
  j->storage = *storage;
  j->record = record;
  j->exclusions = exclusions;
  j->info = info;
  j->reader = (RouteStoreReader){0};
  Start(j, kRouteStoreJobLoad, kCheckProbeHeader);
  // the destinations are invalid before any IO.
  InvalidateLoad(j);
  return kRouteStoreOk;
}

// Adds the read-back bytes at offset to the CRC of each section they cover.
static void VerifyUpdate(RouteStoreJob* j, uint32_t offset, size_t size) {
  for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
    const RouteStoreSection* s = &j->writer.header.sections[i];
    const uint32_t from = offset > s->offset ? offset : s->offset;
    const uint32_t end = s->offset + s->length;
    const uint32_t to =
        offset + (uint32_t)size < end ? offset + (uint32_t)size : end;
    if (from < to) {
      j->verify_crc[i] =
          Crc32Update(j->verify_crc[i], j->buffer + (from - offset), to - from);
    }
  }
}
static RouteStoreJobPhase SaveStep(RouteStoreJob* j) {
  RouteStoreWriter* w = &j->writer;
  switch (j->stage) {
    case kSaveProbeHeader:
      // An unreadable sector only leaves the generation unknown.
      return Await(j, j->io.probe(j->io.context, kRouteStoreHeaderSector),
                   kSaveReadHeader, kRouteStoreOk, kSaveEraseCommit);
    case kSaveReadHeader:
      j->header_read =
          j->io.read(j->io.context, 0, j->header, kRouteStoreHeaderBytes);
      j->stage = kSaveEraseCommit;
      return j->phase;
    case kSaveEraseCommit:
      j->generation =
          RouteStoreNextGeneration(j->header_read ? j->header : NULL);
      w->header.generation = j->generation;
      w->header.summary.generation = j->generation;
      // The commit goes first: from here no old commit can name a header.
      j->sector = kRouteStoreHeaderSector;
      return Await(j, j->io.erase(j->io.context, kRouteStoreCommitSector),
                   kSaveErase, kRouteStoreIo, 0);
    case kSaveErase: {
      const unsigned sector = j->sector++;
      return Await(j, j->io.erase(j->io.context, sector),
                   j->sector > j->last_sector ? kSaveProgram : kSaveErase,
                   kRouteStoreIo, 0);
    }
    case kSaveProgram: {
      const uint32_t offset = w->offset;
      const size_t size =
          RouteStoreWriterNext(w, j->buffer, Chunk(offset, w->end));
      if (size == 0) {
        return JobFail(j, kRouteStoreInput, kRouteStoreSectionNone);
      }
      if (w->sealed) {
        for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
          j->verify_crc[i] = UINT32_MAX;
        }
        j->sector = SectorOf(kRouteStoreSectionOffset);
        j->offset = kRouteStoreSectionOffset;
        j->end = w->end;
      }
      return Await(j, j->io.program(j->io.context, offset, j->buffer, size),
                   w->sealed ? kSaveVerifyProbe : kSaveProgram, kRouteStoreIo,
                   0);
    }
    case kSaveVerifyProbe:
      return Probe(j, j->sector, kSaveVerifyRead);
    case kSaveVerifyRead: {
      const size_t size = Chunk(j->offset, j->end);
      if (Read(j, j->offset, j->buffer, size) != kRouteStoreJobBusy) {
        return j->phase;
      }
      VerifyUpdate(j, j->offset, size);
      j->offset += (uint32_t)size;
      if (j->offset < j->end) {
        if (j->offset % kRouteStoreSectorBytes == 0) {
          ++j->sector;
          j->stage = kSaveVerifyProbe;
        }
        return j->phase;
      }
      for (unsigned i = 0; i < kRouteStoreSectionCount; ++i) {
        if ((j->verify_crc[i] ^ UINT32_MAX) != w->header.sections[i].crc) {
          return JobFail(j, kRouteStoreCrc, (RouteStoreSectionKind)(i + 1));
        }
      }
      j->stage = kSaveHeaderProgram;
      return j->phase;
    }
    case kSaveHeaderProgram:
      RouteStoreWriterHeader(w, j->header);
      return Await(j,
                   j->io.program(j->io.context, 0, j->header,
                                 kRouteStoreHeaderProgramBytes),
                   kSaveHeaderProbe, kRouteStoreIo, 0);
    case kSaveHeaderProbe:
      return Probe(j, kRouteStoreHeaderSector, kSaveHeaderRead);
    case kSaveHeaderRead:
      if (Read(j, 0, j->buffer, kRouteStoreHeaderProgramBytes) !=
          kRouteStoreJobBusy) {
        return j->phase;
      }
      if (memcmp(j->buffer, j->header, kRouteStoreHeaderProgramBytes) != 0) {
        return JobFail(j, kRouteStoreCrc, kRouteStoreSectionNone);
      }
      j->stage = kSaveCommitProgram;
      return j->phase;
    case kSaveCommitProgram: {
      RouteStoreWriterCommit(w, j->commit);
      // Set only when the program really started: a refused one wrote
      // nothing.
      const bool started = j->io.program(j->io.context, kRouteStoreCommitOffset,
                                         j->commit, kRouteStoreCommitBytes);
      j->commit_started = started;
      return Await(j, started, kSaveCommitProbe, kRouteStoreIo, 0);
    }
    case kSaveCommitProbe:
      return Probe(j, kRouteStoreCommitSector, kSaveCommitRead);
    case kSaveCommitRead:
      if (Read(j, kRouteStoreCommitOffset, j->buffer, kRouteStoreCommitBytes) !=
          kRouteStoreJobBusy) {
        return j->phase;
      }
      if (memcmp(j->buffer, j->commit, kRouteStoreCommitBytes) != 0) {
        return JobFail(j, kRouteStoreCrc, kRouteStoreSectionNone);
      }
      return JobDone(j);
    default:
      return JobFail(j, kRouteStoreInput, kRouteStoreSectionNone);
  }
}
// Inspect, and the first part of Load: sectors 0 and 31 only.
static RouteStoreJobPhase CheckStep(RouteStoreJob* j) {
  switch (j->stage) {
    case kCheckProbeHeader:
      return Probe(j, kRouteStoreHeaderSector, kCheckProbeCommit);
    case kCheckProbeCommit:
      return Probe(j, kRouteStoreCommitSector, kCheckReadHeader);
    case kCheckReadHeader:
      j->stage = kCheckReadCommit;
      return Read(j, 0, j->header, kRouteStoreHeaderBytes);
    default:
      break;
  }
  if (Read(j, kRouteStoreCommitOffset, j->commit, kRouteStoreCommitBytes) !=
      kRouteStoreJobBusy) {
    return j->phase;
  }
  if (j->kind == kRouteStoreJobInspect) {
    const RouteStoreReason reason =
        RouteStoreInspect(j->header, j->commit, NULL, &j->summary);
    if (reason != kRouteStoreOk) {
      j->summary = (RouteStoreSummary){0};
      return JobFail(j, reason, kRouteStoreSectionNone);
    }
    return JobDone(j);
  }
  if (!RouteStoreReaderBegin(&j->reader, &j->storage, j->record, j->exclusions,
                             j->info, j->header, j->commit)) {
    return JobFail(j, j->reader.result.reason, j->reader.result.section);
  }
  j->sector = SectorOf(kRouteStoreSectionOffset);
  j->last_sector = SectorOf(j->reader.end - 1u);
  j->offset = kRouteStoreSectionOffset;
  j->end = j->reader.end;
  j->stage = kLoadProbe;
  return j->phase;
}
static RouteStoreJobPhase LoadStep(RouteStoreJob* j) {
  if (j->stage == kLoadProbe) {
    // Every section sector is probed before the first section byte is read.
    const unsigned sector = j->sector++;
    return Probe(j, sector,
                 j->sector > j->last_sector ? kLoadRead : kLoadProbe);
  }
  const size_t size = Chunk(j->offset, j->end);
  if (Read(j, j->offset, j->buffer, size) != kRouteStoreJobBusy) {
    return j->phase;
  }
  if (!RouteStoreReaderFeed(&j->reader, j->offset, j->buffer, size)) {
    return JobFail(j, j->reader.result.reason, j->reader.result.section);
  }
  j->offset += (uint32_t)size;
  if (j->offset < j->end) {
    return j->phase;
  }
  if (!RouteStoreReaderFinish(&j->reader)) {
    return JobFail(j, j->reader.result.reason, j->reader.result.section);
  }
  return JobDone(j);
}
RouteStoreJobPhase RouteStoreJobStep(RouteStoreJob* j, bool outputs_off) {
  if (j == NULL) {
    return kRouteStoreJobIdle;
  }
  if (j->phase != kRouteStoreJobBusy) {
    // Only polls, until an operation left by a failure ends.
    if (j->io_pending && j->io.poll(j->io.context) != kRouteStoreIoBusy) {
      j->io_pending = false;
    }
    return j->phase;
  }
  if (!outputs_off) {
    return JobFail(j, kRouteStoreOutputsOn, kRouteStoreSectionNone);
  }
  if (j->io_pending) {
    const RouteStoreIoStatus status = j->io.poll(j->io.context);
    if (status == kRouteStoreIoBusy) {
      return j->phase;
    }
    j->io_pending = false;
    if (status == kRouteStoreIoDone) {
      j->stage = j->wait_next;
    } else if (j->wait_error == kRouteStoreOk) {
      j->stage = j->wait_skip;
    } else {
      return JobFail(j, j->wait_error, kRouteStoreSectionNone);
    }
    return j->phase;
  }
  switch (j->kind) {
    case kRouteStoreJobSave:
      return SaveStep(j);
    case kRouteStoreJobInspect:
      return CheckStep(j);
    case kRouteStoreJobLoad:
      return j->stage < kLoadProbe ? CheckStep(j) : LoadStep(j);
    default:
      return JobFail(j, kRouteStoreInput, kRouteStoreSectionNone);
  }
}
void RouteStoreJobCancel(RouteStoreJob* j) {
  if (j != NULL && j->phase == kRouteStoreJobBusy) {
    JobFail(j, kRouteStoreCancelled, kRouteStoreSectionNone);
  }
}
bool RouteStoreJobActive(const RouteStoreJob* j) {
  return j != NULL && (j->phase == kRouteStoreJobBusy || j->io_pending);
}
bool RouteStoreJobNextErases(const RouteStoreJob* j) {
  return j != NULL && j->kind == kRouteStoreJobSave &&
         j->phase == kRouteStoreJobBusy && !j->io_pending &&
         (j->stage == kSaveEraseCommit || j->stage == kSaveErase);
}
bool RouteStoreJobCommitStarted(const RouteStoreJob* j) {
  return j != NULL && j->kind == kRouteStoreJobSave && j->commit_started;
}
