#ifndef HUIYA_CORE_INC_DIAG_RECORD_H_
#define HUIYA_CORE_INC_DIAG_RECORD_H_

#include "route_load.h"

enum {
  kDiagRecordChunkBytes = 256,
  kDiagRecordVersion = 2,  // 24-byte points; version 1 refused.
  kDiagRecordPointBytes = 24,
  kDiagRecordEventBytes = 32,
  // The larger of the two row kinds (the partial-row buffer).
  kDiagRecordRowBytes = kDiagRecordEventBytes
};
typedef enum {
  kDiagRecordNone,
  kDiagRecordReceiving,
  kDiagRecordReady,
  kDiagRecordNotStopped,
  kDiagRecordHeader,
  kDiagRecordOrder,
  kDiagRecordLength,
  kDiagRecordCrc,
  kDiagRecordSemantic,
  kDiagRecordCancelled
} DiagRecordReason;
typedef struct {
  uint32_t version;
  RouteContract contract;
  RouteRecordConfig config;
  uint32_t point_count, event_count, payload_bytes, crc32;
} DiagRecordHeader;
typedef struct {
  RouteRecord record;
  DiagRecordHeader header;
  RoutePoint* points;
  RouteEvent* events;
  size_t point_capacity, event_capacity, received_bytes, rows;
  uint32_t crc_state;
  uint8_t partial[kDiagRecordRowBytes];
  size_t partial_bytes;
  DiagRecordReason reason;
  // With kDiagRecordSemantic: the acceptance item RouteLoad refused.
  RouteAcceptReason detail;
  bool initialized, receiving, ready;
} DiagRecord;

// Diagnostic upload/readback only. Not a normal UART-v1 command or Flash
// format. Caller owns exclusive, independent, fixed buffers and invalidates old
// plans before Begin. No addresses come from the transport and no outputs are
// touched.
bool DiagRecordInit(DiagRecord* upload, RoutePoint* points,
                    size_t point_capacity, RouteEvent* events,
                    size_t event_capacity);
// CRC32/ISO-HDLC seed after explicit LE header words: version, contract
// version, geometry, quiet_mm, point_count, event_count, payload_bytes,
// IEEE-binary32 interval/tolerance bits, max_pose_age_us, max_line_age_us.
// crc32 is excluded. Continue with Crc32Update(payload), then xor UINT32_MAX.
// No native struct bytes.
uint32_t DiagRecordHeaderCrc(const DiagRecordHeader* header);
bool DiagRecordBegin(DiagRecord* upload, const DiagRecordHeader* header,
                     bool outputs_disabled);
// Exact sequential byte offsets, 1..256 bytes/call, arbitrary row
// fragmentation. Payload = explicit LE point fields (24B: u32 elapsed_us,
// binary32 distance/x/y/heading, i16 line angle code, u8 line inset code, u8
// flags) followed by event fields (32B), in route_record.h field order. Header
// version must be kDiagRecordVersion. Failures and lost stopped-state revoke
// publication.
bool DiagRecordWrite(DiagRecord* upload, size_t offset, const uint8_t* data,
                     size_t length, bool outputs_disabled);
// Stopped final CRC and production RouteLoad validation. RouteLoad scans the
// bounded record once; this Commit is separate from incremental planning work.
bool DiagRecordCommit(DiagRecord* upload, bool outputs_disabled);
void DiagRecordCancel(DiagRecord* upload);
const RouteRecord* DiagRecordData(const DiagRecord* upload);
// Ready records only, at most256 bytes. Canonical readback includes no padding.
bool DiagRecordRead(const DiagRecord* upload, size_t offset, uint8_t* data,
                    size_t length);

#endif  // HUIYA_CORE_INC_DIAG_RECORD_H_
