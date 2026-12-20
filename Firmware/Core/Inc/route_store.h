// Primary record store format, version 1.
// The run-data partition (Bank 2) keeps one record in its first 32 sectors:
//   sector 0      header: magic, version, generation, acquisition contract,
//                 the section table (kind, offset, length, CRC-32) and a
//                 display copy of the summary, then the header CRC;
//   sectors 1..30 the five sections, back to back on 16-byte boundaries;
//   sector 31     the commit record (16 bytes) alone.
// Every field is serialized explicitly, little-endian, floats as IEEE 754
// binary32; no RAM struct is copied as bytes. The byte tables are in
// 5.
//
// This module is the pure format (M2a stage 1): a writer that produces the
// bytes in order for programming, and a reader that checks and decodes them
// back into caller RAM; and the job (stage 2) that drives probe, read, erase
// and program through a table of callbacks for save, startup check and load.
// No Flash, cache, interrupt or hardware access here; the Bank 2 adapter
// supplies the callbacks and the owner
// (route_store_owner.h) holds the stopped-work arbiter around a job.
#ifndef HUIYA_CORE_INC_ROUTE_STORE_H_
#define HUIYA_CORE_INC_ROUTE_STORE_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "route_exclusion.h"
#include "route_load.h"

enum {
  kRouteStoreFormatVersion = 1,
  kRouteStoreSectorBytes = 8192,
  kRouteStoreSectors = 32,
  kRouteStoreHeaderSector = 0,
  kRouteStoreCommitSector = 31,
  kRouteStoreProgramBytes = 16,  // Flash programming unit and section align.
  kRouteStoreSectionCount = 5,
  // Offsets are relative to the partition start, never physical addresses.
  kRouteStoreSectionOffset = kRouteStoreSectorBytes,
  kRouteStoreSectionLimit = kRouteStoreCommitSector * kRouteStoreSectorBytes,
  kRouteStoreCommitOffset = kRouteStoreSectionLimit,
  // Header: 136 bytes of fields and the CRC, programmed as 144 (zero pad).
  kRouteStoreHeaderBytes = 140,
  kRouteStoreHeaderProgramBytes = 144,
  kRouteStoreCommitBytes = 16,
  // Rows of the sections.
  kRouteStorePointBytes = 24,
  kRouteStoreEventBytes = 32,
  kRouteStoreConfigBytes = 28,
  kRouteStoreExclusionHeadBytes = 20,
  kRouteStoreIntervalBytes = 20,
  kRouteStoreInfoBytes = 32,
  // The partition (Bank 2) and the largest single read or program.
  kRouteStorePartitionBytes = 128 * kRouteStoreSectorBytes,
  kRouteStoreIoBytes = 480,
};

typedef enum {
  kRouteStoreSectionNone,
  kRouteStoreSectionPoints,
  kRouteStoreSectionEvents,
  kRouteStoreSectionConfig,
  kRouteStoreSectionExclusions,
  kRouteStoreSectionInfo,
} RouteStoreSectionKind;

typedef enum {
  kRouteStoreOk,
  kRouteStoreNone,         // Nothing saved: header and commit sectors erased.
  kRouteStoreInterrupted,  // A save stopped before its commit was written.
  kRouteStoreEcc,          // A pre-read probe failed (set by the engine).
  kRouteStoreCrc,          // Header, commit or a section CRC differs.
  kRouteStoreVersion,      // Unknown format, contract or geometry version.
  kRouteStoreLayout,       // A CRC-valid table that is not the v1 layout.
  kRouteStoreMismatch,     // Commit vs header, or a copy vs its section.
  kRouteStoreRefused,      // RouteLoad refused the decoded record.
  kRouteStoreInput,        // Bad arguments or a record that cannot be saved.
  kRouteStoreIo,           // A callback refused, or erase/program failed.
  kRouteStoreOutputsOn,    // Outputs were on at the start or during the job.
  kRouteStoreCancelled,    // RouteStoreJobCancel.
  // Set by the owner (route_store_owner.h), never by the job:
  kRouteStoreBusy,     // The stopped-work arbiter or Bank 2 was taken.
  kRouteStoreTimeout,  // poll stayed Busy past the owner's limit.
} RouteStoreReason;

// The line calibration the record was made with; the same meaning as
// RunRecordLineIdentity (run_record.h), copied so this format does not
// depend on the record owner.
typedef struct {
  uint32_t geometry_id, calibration_id;
  bool black_line, polarity_known, known;
} RouteStoreLineIdentity;

// The info section. The writer fills point_count and start_goal_m from the
// record; the caller gives the rest.
typedef struct {
  uint32_t record_id;  // RFP2 fingerprint (RunRecord.fingerprint).
  RouteStoreLineIdentity line;
  float wheel_radius_m;
  uint32_t firmware_id;
  uint32_t point_count;
  float start_goal_m;  // Goal minus Start event position.
} RouteStoreInfo;

// What the startup check shows (from sectors 0 and 31 only).
typedef struct {
  uint32_t generation, point_count, firmware_id, record_id;
  float start_goal_m;
  RouteStoreLineIdentity line;
} RouteStoreSummary;

typedef struct {
  uint32_t kind, offset, length, crc;
} RouteStoreSection;

typedef struct {
  uint32_t version, generation;
  RouteContract contract;
  RouteStoreSection sections[kRouteStoreSectionCount];
  RouteStoreSummary summary;  // Display copy; must equal the info section.
  uint32_t crc;               // Of the 136 header bytes before it.
} RouteStoreHeader;

// The section area of the largest record fits sectors 1..30.
size_t RouteStoreAreaBytes(size_t points, size_t events, size_t intervals);

// ---- Writer -----------------------------------------------------------------
// Reads the record, exclusions and info in place and never writes them, so
// the RAM record stays usable whatever happens to the save.
typedef struct {
  const RouteRecord* record;
  const RouteExclusion* exclusions;  // NULL when none is stored.
  RouteContract contract;
  RouteStoreInfo info;
  RouteStoreHeader header;  // Section CRCs are final once sealed.
  uint32_t crc_state[kRouteStoreSectionCount];
  uint32_t offset;  // Next partition offset Next emits.
  uint32_t end;     // End of the section area (16-byte aligned).
  bool initialized, sealed;
} RouteStoreWriter;

// Accepts only a complete record that passes RouteRecordAcceptable, with the
// contract RouteLoad accepts. Exclusions are stored when they pass
// RouteExclusionValidate and every row lies within the record; otherwise
// (or NULL) the section says none (`exclusions_stored` false). The record,
// exclusions and info must stay unchanged until the save ends.
// kRouteStoreOk or kRouteStoreInput; a refused writer stays uninitialized.
RouteStoreReason RouteStoreWriterInit(
    RouteStoreWriter* writer, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, uint32_t generation, bool* exclusions_stored);
// The next bytes of the section area in order, from kRouteStoreSectionOffset
// to `end`; padding between sections is zero. size must be a multiple of
// kRouteStoreProgramBytes. Returns the bytes written, 0 once all are out
// (then the writer is sealed and the section CRCs are final).
size_t RouteStoreWriterNext(RouteStoreWriter* writer, uint8_t* out,
                            size_t size);
// Header and commit bytes; false until sealed.
bool RouteStoreWriterHeader(const RouteStoreWriter* writer,
                            uint8_t out[kRouteStoreHeaderProgramBytes]);
bool RouteStoreWriterCommit(const RouteStoreWriter* writer,
                            uint8_t out[kRouteStoreCommitBytes]);
// Read-only virtual v1 image through the commit, generated from sealed RAM.
// No allocation or Flash access. Unprogrammed gaps read as 0xff.
bool RouteStoreWriterRead(const RouteStoreWriter* writer, uint32_t offset,
                          uint8_t* out, size_t size);

// ---- Startup check ----------------------------------------------------------
// The header bytes (first kRouteStoreHeaderBytes of sector 0) and the commit
// bytes (first 16 of sector 31), already read after a passed probe. Checks
// magic, version, CRCs, the v1 layout and that the commit names this header.
// Ok fills header and summary (either may be NULL). Never writes anything
// else.
RouteStoreReason RouteStoreInspect(const uint8_t* header_bytes,
                                   const uint8_t* commit_bytes,
                                   RouteStoreHeader* header,
                                   RouteStoreSummary* summary);

// ---- Reader -----------------------------------------------------------------
typedef struct {
  RoutePoint* points;
  size_t point_capacity;
  RouteEvent* events;
  size_t event_capacity;
  RouteExclusionInterval* intervals;
  size_t interval_capacity;
} RouteStoreStorage;

typedef struct {
  RouteStoreReason reason;
  RouteStoreSectionKind section;  // The section that failed, if any.
  RouteAcceptReason accept;       // RouteLoad's reason when Refused.
  bool exclusions_attached;       // Stored, checked and attached.
  bool exclusions_dropped;        // Stored but failed the checks: removed.
} RouteStoreLoadResult;

typedef struct {
  RouteStoreStorage storage;
  RouteRecord* record;
  RouteExclusion* exclusions;
  RouteStoreInfo* info;
  RouteStoreHeader header;
  RouteRecordConfig config;
  RouteContract contract;
  RouteStoreInfo decoded;
  uint32_t exclusion_flags, exclusion_count;
  uint32_t exclusion_version, exclusion_geometry, exclusion_quiet;
  uint32_t crc_state;
  uint32_t offset;  // Next partition offset Feed expects.
  uint32_t end;
  unsigned section;  // Index of the section the next byte belongs to.
  size_t row;        // Row within that section.
  uint8_t partial[32];
  size_t partial_bytes;
  RouteStoreLoadResult result;
  bool active;  // Between a successful Begin and Finish/failure.
} RouteStoreReader;

// Load step (2) first: invalidates the destination record, exclusions and
// info before anything else, so a load stopped anywhere never shows a
// partial record. Then checks the header and commit as RouteStoreInspect
// and the counts against the storage. false: result.reason says why and the
// destinations stay invalid.
bool RouteStoreReaderBegin(RouteStoreReader* reader,
                           const RouteStoreStorage* storage,
                           RouteRecord* record, RouteExclusion* exclusions,
                           RouteStoreInfo* info, const uint8_t* header_bytes,
                           const uint8_t* commit_bytes);
// The section area in order from kRouteStoreSectionOffset to the end the
// header gives, in any chunk sizes. Each section's CRC is checked when its
// last byte arrives; a mismatch fails the load naming the section.
bool RouteStoreReaderFeed(RouteStoreReader* reader, uint32_t offset,
                          const uint8_t* data, size_t size);
// After the last byte: checks the decoded config and info against the
// header, runs RouteLoad, then attaches the exclusions only when they pass
// RouteExclusionValidate and lie within the record (only they are dropped
// otherwise). Fills info on success. The result is also in reader->result.
bool RouteStoreReaderFinish(RouteStoreReader* reader);
// The bytes Feed still expects (0 when everything arrived).
uint32_t RouteStoreReaderRemaining(const RouteStoreReader* reader);

// ---- Generation -------------------------------------------------------------
// The generation of the next save: one more than the generation in the
// header bytes (sector 0) when their magic and CRC hold, whatever the version
// or layout, skipping 0 after UINT32_MAX; 1 otherwise (NULL: the sector
// failed its probe). The header is written in every save before the commit,
// so a save stopped after its header still advances the count; one stopped
// before it starts again from 1. The generation is shown and binds the
// commit to its header; nothing compares generations to choose a record:
// there is one commit position (sector 31), erased first in every save, and
// a commit counts only when it names the header's generation and header CRC
// (RouteStoreInspect), so a stale commit never validates a newer header.
uint32_t RouteStoreNextGeneration(const uint8_t* header_bytes);

// ---- Job: the order of IO ---------------------------------------------------
typedef enum {
  kRouteStoreIoBusy,
  kRouteStoreIoDone,
  kRouteStoreIoError,
} RouteStoreIoStatus;

// Offsets are relative to the partition start, never physical addresses.
// The job only reads a sector it has probed since that sector was last
// erased or programmed, and probes such a sector once.
typedef struct {
  void* context;
  // Starts a hardware CRC scan of a whole sector. poll: Done when the scan
  // raised no error flag, Error otherwise (an uncorrectable ECC word).
  bool (*probe)(void* context, unsigned sector);
  // Synchronous, within one sector, at most kRouteStoreIoBytes.
  bool (*read)(void* context, uint32_t offset, uint8_t* data, size_t size);
  bool (*erase)(void* context, unsigned sector);
  // 16-byte aligned, within one sector, at most kRouteStoreIoBytes. The size
  // is a multiple of 16 bytes (one 128-bit H7A3 Flash word), and each word is
  // programmed at most once after its sector's erase; the pseudo Flash of
  // route_store_test.c and the Bank 2 adapter (route_store_flash.h) refuse
  // anything else. The data stays unchanged until poll reports Done or Error.
  bool (*program)(void* context, uint32_t offset, const uint8_t* data,
                  size_t size);
  // Done or Error both mean the controller is quiescent.
  RouteStoreIoStatus (*poll)(void* context);
} RouteStoreIo;

typedef enum {
  kRouteStoreJobIdle,
  kRouteStoreJobBusy,
  kRouteStoreJobDone,
  kRouteStoreJobFailed,
} RouteStoreJobPhase;

typedef enum {
  kRouteStoreJobNone,
  kRouteStoreJobSave,
  kRouteStoreJobInspect,
  kRouteStoreJobLoad,
} RouteStoreJobKind;

typedef struct {
  RouteStoreIo io;
  RouteStoreJobKind kind;
  RouteStoreJobPhase phase;
  RouteStoreReason reason;        // Ok when Done; why when Failed.
  RouteStoreSectionKind section;  // The section a save's read-back failed.
  RouteStoreSummary summary;      // Inspect: valid when Done.
  uint32_t generation;            // Save: the generation being written.
  RouteStoreWriter writer;
  RouteStoreReader reader;
  RouteStoreStorage storage;  // Load destinations, kept until Begin.
  RouteRecord* record;
  RouteExclusion* exclusions;
  RouteStoreInfo* info;
  uint32_t verify_crc[kRouteStoreSectionCount];
  uint32_t offset, end;  // Cursor and end of the current pass.
  unsigned stage, sector, last_sector;
  // While an operation is in flight: the stage after Done, and after Error
  // either the reason to fail with or (Ok) the stage to skip to.
  unsigned wait_next, wait_skip;
  RouteStoreReason wait_error;
  bool io_pending, header_read, commit_started;
  _Alignas(16) uint8_t buffer[kRouteStoreIoBytes];
  _Alignas(16) uint8_t header[kRouteStoreHeaderProgramBytes];
  _Alignas(16) uint8_t commit[kRouteStoreCommitBytes];
} RouteStoreJob;

// The job never waits and never touches hardware itself. The owner holds
// Bank 2 (no other read or write of it, raw catalog 2 BUSY) while
// RouteStoreJobActive.
bool RouteStoreJobInit(RouteStoreJob* job, const RouteStoreIo* io);

// Save: probe and read sector 0 for the generation (no
// write yet: stopped here, the old record stays as it was), erase sector 31
// (the commit) first, then sector 0 and the section sectors, program the
// sections, probe and read them all back against the section CRCs, program
// the header and read it back, and last program the commit and read it
// back. Stopped anywhere from the commit erase until the commit program
// completes, sector 31 holds no commit for any header, so Flash has no
// valid record. The record, exclusions and
// info are only read (RouteStoreWriterInit) and must stay unchanged until
// the job ends. Refused (nothing starts) unless idle, outputs off and the
// record saveable: kRouteStoreOutputsOn, kRouteStoreInput.
RouteStoreReason RouteStoreJobBeginSave(
    RouteStoreJob* job, const RouteRecord* record,
    const RouteExclusion* exclusions, const RouteContract* contract,
    const RouteStoreInfo* info, bool outputs_off, bool* exclusions_stored);
// Startup check: probes sectors 0 and 31, reads the header and the commit,
// RouteStoreInspect. A failed probe is kRouteStoreEcc and that sector is
// never read. Touches no other sector and writes nothing.
RouteStoreReason RouteStoreJobBeginInspect(RouteStoreJob* job,
                                           bool outputs_off);
// Load: once started, first invalidates the destination
// record, exclusions and info; then probes sectors 0 and 31, reads and
// checks the header and commit (RouteStoreReaderBegin), probes every section
// sector, reads the section area in order (Feed) and Finish. Any failure,
// cancel or cut leaves the destinations invalid. job->reason and
// job->section say why; job->reader.result keeps RouteLoad's reason and
// whether the exclusions were attached or dropped. A refused Begin changes
// nothing.
RouteStoreReason RouteStoreJobBeginLoad(RouteStoreJob* job,
                                        const RouteStoreStorage* storage,
                                        RouteRecord* record,
                                        RouteExclusion* exclusions,
                                        RouteStoreInfo* info, bool outputs_off);
// At most one callback per call (one IO start, one poll or one read).
// Outputs on during a job fail it (kRouteStoreOutputsOn). After a failure
// with an erase, program or probe in flight, keep calling Step: it only
// polls until the controller is quiescent.
RouteStoreJobPhase RouteStoreJobStep(RouteStoreJob* job, bool outputs_off);
// Fails a busy job with kRouteStoreCancelled; no further erase or program
// starts. A save cancelled before its commit program started leaves no
// valid record of this save (RouteStoreJobCommitStarted false); cancelled
// before its commit erase started, it wrote nothing.
void RouteStoreJobCancel(RouteStoreJob* job);
// Busy, or failed with an operation still in flight: the owner keeps Bank 2.
bool RouteStoreJobActive(const RouteStoreJob* job);
// The next step of a running save erases a sector (the longest primitive,
// up to 2.2 ms masked): the caller's pass budget looks ahead with it.
bool RouteStoreJobNextErases(const RouteStoreJob* job);
// The commit program has started: a cancel or a cut from here may leave the
// new record valid.
bool RouteStoreJobCommitStarted(const RouteStoreJob* job);

#endif  // HUIYA_CORE_INC_ROUTE_STORE_H_
