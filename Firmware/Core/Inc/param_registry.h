#ifndef HUIYA_CORE_INC_PARAM_REGISTRY_H_
#define HUIYA_CORE_INC_PARAM_REGISTRY_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  kParamMaxCount = 128,
  kParamValueTextBytes = 33,
  kParamLoadDiagnostics = 3
};
typedef enum {
  kParamOk,
  kParamSyntax,
  kParamRange,
  kParamNotFound,
  kParamReadOnly,
  kParamState,
  kParamBusy,
  kParamValidation,
  kParamSize,
  kParamSchema,
  kParamCrc,
  kParamIo,
  kParamTimeout
} ParamError;
typedef enum { kParamBool, kParamU32, kParamI32, kParamF32 } ParamType;
typedef enum { kParamRo, kParamStopped, kParamBoundary } ParamPolicy;
typedef union {
  uint32_t u32;
  int32_t i32;
  float f32;
} ParamValue;
typedef struct {
  const char* name;
  ParamType type;
  const char* unit;
  const char* minimum;
  const char* maximum;
  const char* default_value;
  ParamPolicy policy;
  bool persist;
} ParamDefinition;
typedef struct {
  uint16_t index;
  ParamType type;
  ParamValue value;
} ParamEntry;
typedef struct {
  uint32_t schema;
  uint32_t ram_generation;  // Boot-local capture identity; not stored in Flash.
  size_t count;
  ParamEntry entries[kParamMaxCount];
  // RAM-only read-only values produced by the layout decoder.
  size_t diagnostic_count;
  ParamEntry diagnostics[kParamLoadDiagnostics];
} ParamSnapshot;
typedef bool (*ParamValidator)(void* context, const ParamValue* values,
                               size_t count);
typedef struct {
  const ParamDefinition* definitions;
  size_t count;
  ParamValue values[kParamMaxCount];
  ParamValue shadow[kParamMaxCount];
  ParamValidator validate;
  void* context;
  uint32_t schema, persist_schema, ram_generation, saved_generation;
  uint32_t token, started_ms;
  ParamPolicy pending_policy;
  bool pending, pending_load, initialized;
} ParamRegistry;

// No application names/approved tuning values are invented here. The owner
// supplies immutable, lexicographically sorted definitions for this boot.
// All APIs share one serialized owner; publish/copy at the control boundary.
// The validator is bounded/pure and checks the entire proposed configuration.
ParamError ParamRegistryInit(ParamRegistry* state,
                             const ParamDefinition* definitions, size_t count,
                             ParamValidator validate, void* context);
ParamError ParamParseValue(ParamType type, const char* text, ParamValue* value);
ParamError ParamFormatValue(ParamType type, ParamValue value, char* text,
                            size_t capacity);
// Metadata substring name..persist, without index/schema/newline or OK META.
ParamError ParamRegistryMeta(const ParamRegistry* state, size_t index,
                             char* text, size_t capacity);
ParamError ParamRegistryFind(const ParamRegistry* state, const char* name,
                             size_t* index);
ParamError ParamRegistryGet(const ParamRegistry* state, const char* name,
                            ParamValue* value, uint32_t* generation);
// Restore one writable RAM-only setting, including any prepared transaction.
void ParamRegistryResetTransient(ParamRegistry* state, const char* name);
// Nonzero token is allocated by the command owner. Prepare never publishes.
ParamError ParamRegistryPrepareSet(ParamRegistry* state, const char* name,
                                   const char* value, uint32_t token,
                                   uint32_t now_ms, bool stopped);
ParamError ParamRegistryPrepareLoad(ParamRegistry* state,
                                    const ParamSnapshot* snapshot,
                                    uint32_t token, uint32_t now_ms,
                                    bool stopped);
// Commit at an owner-controlled boundary. A timed-out/revoked token cannot be
// applied later. Unsigned ms differences support wrap (<2^31ms intervals).
ParamError ParamRegistryCommit(ParamRegistry* state, uint32_t token,
                               uint32_t now_ms, bool stopped);
ParamError ParamRegistryExpire(ParamRegistry* state, uint32_t now_ms);
ParamError ParamRegistryCancel(ParamRegistry* state, uint32_t token);
// Before UART/local writers become available: ramgen remains1, savedgen=1.
ParamError ParamRegistryBootLoad(ParamRegistry* state,
                                 const ParamSnapshot* snapshot);
ParamError ParamRegistryExport(const ParamRegistry* state,
                               ParamSnapshot* snapshot);
ParamError ParamRegistryMarkSaved(ParamRegistry* state,
                                  uint32_t captured_ram_generation);

#endif  // HUIYA_CORE_INC_PARAM_REGISTRY_H_
