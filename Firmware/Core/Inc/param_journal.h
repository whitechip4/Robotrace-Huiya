#ifndef HUIYA_CORE_INC_PARAM_JOURNAL_H_
#define HUIYA_CORE_INC_PARAM_JOURNAL_H_

#include "param_registry.h"

enum {
  kParamSectorBytes = 8192,
  kParamProgramBytes = 16,
  kParamJobBytes = 480,
  kParamImageBytes = 32 + kParamMaxCount * 8
};
typedef enum { kParamIoBusy, kParamIoDone, kParamIoError } ParamIoStatus;
typedef struct {
  void* context;
  // Offset is relative to the16KiB parameter region, never a physical address.
  // read is bounded/nonblocking, <=480B; false includes ECC/read failure.
  bool (*read)(void* context, uint32_t offset, uint8_t* data, size_t size);
  bool (*erase)(void* context, unsigned sector);
  // Starts one16B-aligned operation, <=480B. The input stays immutable until
  // poll reports Done/Error. false means no operation was started.
  bool (*program)(void* context, uint32_t offset, const uint8_t* data,
                  size_t size);
  // Done/Error both mean the controller is quiescent. Busy may outlive timeout.
  ParamIoStatus (*poll)(void* context);
} ParamFlashIo;
typedef enum {
  kParamJournalIdle,
  kParamJournalBusy,
  kParamJournalDone,
  kParamJournalFailed
} ParamJournalPhase;
typedef enum {
  kParamJournalNone,
  kParamJournalLoad,
  kParamJournalSave
} ParamJournalOperation;
typedef struct {
  ParamFlashIo io;
  _Alignas(16) uint8_t image[kParamImageBytes];
  _Alignas(16) uint8_t scan[kParamImageBytes];
  _Alignas(16) uint8_t scratch[kParamJobBytes];
  _Alignas(16) uint8_t commit[kParamProgramBytes];
  uint32_t started_ms, expected_schema, generation, best_generation;
  uint32_t best_schema, best_crc, scan_crc, build_crc;
  size_t image_size, scan_size, cursor, amount;
  unsigned sector, best_sector, stage;
  ParamError error, scan_error;
  ParamJournalPhase phase;
  ParamJournalOperation operation;
  bool initialized, best_valid, io_pending, locked;
  uint8_t unreadable_mask;
} ParamJournal;

// Pure journal engine; callbacks alone know STM32 addresses/cache/controller.
// Caller must exclude all other storage writers and run start while Locked.
ParamError ParamJournalInit(ParamJournal* state, const ParamFlashIo* io);
ParamError ParamJournalBeginSave(ParamJournal* state,
                                 const ParamSnapshot* snapshot, uint32_t now_ms,
                                 bool stopped);
ParamError ParamJournalBeginLoad(ParamJournal* state, uint32_t schema,
                                 uint32_t now_ms, bool stopped);
// Each call performs at most one read/start/poll callback. Pure engine never
// waits; a stopped-only maintenance adapter may synchronously bound a same-bank
// hardware operation in ITCM, while all devices are quiescent. Sector
// erase is asynchronous; program/read chunks are <=480B. Save verifies before
// programming a separate final16B commit word, then verifies that commit.
// Error/timeout never starts a delayed commit. A busy controller keeps Locked
// even after Failed; continue Step until quiescent. No reset is requested here.
ParamError ParamJournalStep(ParamJournal* state, uint32_t now_ms, bool stopped);
// Valid only after a successful Load. Registry independently validates schema,
// complete persist set, ranges and cross-field constraints before publication.
ParamError ParamJournalSnapshot(const ParamJournal* state,
                                ParamSnapshot* snapshot);
bool ParamJournalLocked(const ParamJournal* state);
// Once true, no additional erase/program callbacks remain: only poll and final
// commit readback. A stopped owner may finish these after cancellation and
// report durable success, while retaining quiescence until Locked clears.
bool ParamJournalCommitStarted(const ParamJournal* state);

#endif  // HUIYA_CORE_INC_PARAM_JOURNAL_H_
