#ifndef HUIYA_CORE_INC_UART_SERVICE_H_
#define HUIYA_CORE_INC_UART_SERVICE_H_

#include "param_journal.h"
#include "uart_session.h"

typedef enum {
  kUartOk,
  kUartSyntax,
  kUartRange,
  kUartUnsupported,
  kUartNotFound,
  kUartState,
  kUartBusy,
  kUartReadOnly,
  kUartPolicy,
  kUartSchema,
  kUartCrc,
  kUartOffset,
  kUartSize,
  kUartExpired,
  kUartIo,
  kUartValidation,
  kUartTimeout,
  kUartInternal
} UartResult;
typedef enum { kUartStopped, kUartRunning, kUartFault } UartRunState;
typedef struct {
  uint32_t id, generation, version, size, crc;
  char format[49];
} UartObject;
typedef struct {
  void* context;
  // Ready catalog metadata is immutable for its revision. Return Busy while
  // incremental CRC preparation is pending; step does<=480B of I/O per call.
  // Catalog includes opaque/version1 object1(16384B), object2(1048576B), then
  // every committed logical object, sorted by ID/generation. No firmware image.
  UartResult (*catalog)(void* context, uint32_t* revision, uint32_t* count);
  UartResult (*info)(void* context, uint32_t revision, uint32_t index,
                     UartObject* object);
  // open atomically locks an immutable backing snapshot. Busy must not open it.
  UartResult (*open)(void* context, uint32_t id, uint32_t generation,
                     UartObject* object);
  UartResult (*read)(void* context, const UartObject* object, uint32_t offset,
                     uint8_t* data, size_t size);
  void (*close)(void* context);
  // Exclusive storage ownership for SAVE/LOAD; conflicts include non-UART
  // writers. These ownership callbacks are bounded and perform no I/O.
  UartResult (*claim)(void* context);
  void (*release)(void* context);
  void (*step)(void* context);
  // Optional composite persistence adapter. All three are supplied together.
  // encode preserves non-registry data and replaces schema with journal_schema.
  // decode checks embedded registry identity before removing unrelated entries.
  uint32_t journal_schema;
  ParamError (*encode)(void* context, ParamSnapshot* snapshot);
  ParamError (*decode)(void* context, ParamSnapshot* snapshot);
  void (*saved)(void* context, const ParamSnapshot* snapshot);
  // Optional capability tokens appended after "flash,params" in INFO:
  // lowercase [a-z0-9_] tokens, comma-separated, sorted after "params".
  const char* capabilities;
  // Optional immutable boot/reset evidence, read-only STATUS RESET. Returns
  // payload length, or zero when unsupported. Never touches hardware/storage.
  size_t (*reset_status)(void* context, char* text, size_t capacity);
  // Optional read-only IMU acquisition counters, STATUS IMU.
  // Same contract as reset_status.
  size_t (*imu_status)(void* context, char* text, size_t capacity);
  // Optional read-only current records of the last run, STATUS CURRENT.
  // Same contract as reset_status.
  size_t (*current_status)(void* context, char* text, size_t capacity);
  // Optional two-phase counts of the last run, STATUS CURRENT TWOPHASE,
  // versioned. Same contract as reset_status.
  size_t (*current_two_phase_status)(void* context, char* text,
                                     size_t capacity);
  size_t (*lap_status)(void* context, char* text, size_t capacity);
  // Optional read-only transport counters, STATUS UART.
  size_t (*uart_status)(void* context, char* text, size_t capacity);
  // Optional read-only timing counts:
  // STATUS TIMING (since power-on, which 0), STATUS TIMING RUN (the last
  // run's window, 1), STATUS TIMING LOAD (existing load counters, 2) and
  // STATUS TIMING OPTICS (optical acquisition diagnostics, 3) and STATUS
  // TIMING FLASH (the first-run record's Flash times and results, 4).
  // Same contract as reset_status.
  size_t (*timing_status)(void* context, unsigned which, char* text,
                          size_t capacity);
  // Optional read-only normal-image record status, ASCII fields after OK RAM.
  void (*ram_status)(void* context, char* text, size_t size);
  // Optional read-only second-run distances, STATUS GATES.
  size_t (*gate_status)(void* context, char* text, size_t capacity);
  size_t (*steering_status)(void* context, char* text, size_t capacity);
  // Optional, STATUS STEERING FALLBACK: the 26 fields of STATUS
  // STEERING and the 4 switch-to-line fields after them.
  size_t (*steering_fallback_status)(void* context, char* text,
                                     size_t capacity);
  // Optional, STATUS STEERING PATH: the coordinate
  // run's path output periods by reason and its drops to the slow speed.
  size_t (*steering_path_status)(void* context, char* text, size_t capacity);
  size_t (*fusion_status)(void* context, char* text, size_t capacity);
  size_t (*fusion_detail_status)(void* context, char* text, size_t capacity);
  size_t (*line_sat_status)(void* context, char* text, size_t capacity);
  // Optional read-only first-run Start check, STATUS START: the
  // record's length, the crossings rejected before Start and the record's
  // marker acquisition gaps.
  size_t (*start_status)(void* context, char* text, size_t capacity);
  // Optional, STATUS START ALIGN: how the last coordinate second run
  // aligned its heading at Start.
  size_t (*start_align_status)(void* context, char* text, size_t capacity);
  // Optional, STATUS ANCHOR: the last second run's progress
  // corrections at markers and why the others were not used.
  size_t (*anchor_status)(void* context, char* text, size_t capacity);
  size_t (*corner_status)(void* context, bool advanced, uint32_t index,
                          char* text, size_t capacity);
  size_t (*correction_status)(void* context, uint32_t index, char* text,
                              size_t capacity);
  size_t (*optics_cal_status)(void* context, char* text, size_t capacity);
  size_t (*anchor_fit_status)(void* context, char* text, size_t capacity);
  size_t (*slow_status)(void* context, char* text, size_t capacity);
} UartStorageIo;
typedef enum {
  kUartOpNone,
  kUartOpSet,
  kUartOpSave,
  kUartOpLoad
} UartOperationKind;
typedef enum { kUartOpPending, kUartOpDone, kUartOpFailed } UartOperationPhase;
typedef struct {
  uint32_t id, started_ms, result;
  UartOperationKind kind;
  UartOperationPhase phase;
  UartResult error;
} UartOperation;
typedef struct {
  UartSession session;
  ParamRegistry* parameters;
  ParamJournal* journal;
  UartStorageIo storage;
  ParamSnapshot snapshot;
  UartOperation active, history[32];
  UartObject object;
  char command[kUartPayloadCapacity + 1];
  uint32_t last_operation, saved_ram_generation;
  uint32_t handle, allocated_handles, session_epoch;
  size_t history_next, history_count;
  UartRunState run_state;
  bool stopped, writer_claimed, await_boundary, initialized;
} UartService;

// Pure complete protocol service, not a declaration that the production UART
// is wired/conformant. All callbacks and the application registry must be real
// before enabling that runtime. boot comes from hardware RNG, never a constant.
// A single owner serializes Process/Step/Boundary and registry/storage writers.
bool UartServiceInit(UartService* state, uint64_t boot,
                     ParamRegistry* parameters, ParamJournal* journal,
                     const UartStorageIo* storage);
bool UartServiceProcess(UartService* state, const UartFrame* request,
                        uint32_t now_ms, UartRunState run_state, bool stopped,
                        uint8_t* reserved_wire, size_t capacity,
                        size_t* length);
// One bounded background job; no busy wait. Accepted operations survive session
// replacement/expiry. Failures retain storage exclusion until hardware
// quiesces.
void UartServiceStep(UartService* state, uint32_t now_ms,
                     UartRunState run_state, bool stopped);
// Explicit application/control-boundary publication, never UART reception.
UartResult UartServiceBoundary(UartService* state, uint32_t now_ms,
                               bool stopped);
bool UartServiceRunBlocked(const UartService* state);
bool UartServiceSessionActive(const UartService* state);
const char* UartResultName(UartResult result);

#endif  // HUIYA_CORE_INC_UART_SERVICE_H_
