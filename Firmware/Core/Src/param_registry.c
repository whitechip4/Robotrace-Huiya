#include "param_registry.h"

#include <float.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "crc32.h"

_Static_assert(sizeof(float) == 4 && FLT_RADIX == 2 && FLT_MANT_DIG == 24,
               "Parameter format requires IEEE754 binary32");
static const uint32_t kCommitTimeoutMs = 1000;
static const uint32_t kLoadTimeoutMs = 30000;
static const char* const kTypes[] = {"bool", "u32", "i32", "f32"};
static const char* const kPolicies[] = {"ro", "stopped", "boundary"};

static size_t Length(const char* text, size_t maximum) {
  if (text == NULL) {
    return SIZE_MAX;
  }
  for (size_t i = 0; i <= maximum; ++i) {
    if (text[i] == '\0') {
      return i;
    }
  }
  return SIZE_MAX;
}
static bool Name(const char* text) {
  const size_t length = Length(text, 48);
  if (length == SIZE_MAX || length == 0 || text[0] < 'a' || text[0] > 'z') {
    return false;
  }
  for (size_t i = 1; i < length; ++i) {
    const char c = text[i];
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_' ||
          c == '.' || c == '-')) {
      return false;
    }
  }
  return true;
}
static ParamError Unsigned(const char* text, uint32_t limit, uint32_t* value) {
  const size_t length = Length(text, 32);
  if (length == SIZE_MAX || length == 0 || (length > 1 && text[0] == '0')) {
    return kParamSyntax;
  }
  uint32_t result = 0;
  for (size_t i = 0; i < length; ++i) {
    if (text[i] < '0' || text[i] > '9') {
      return kParamSyntax;
    }
    const uint32_t digit = (uint32_t)(text[i] - '0');
    if (digit > limit || result > (limit - digit) / 10U) {
      return kParamRange;
    }
    result = result * 10U + digit;
  }
  *value = result;
  return kParamOk;
}
static bool FloatGrammar(const char* text, bool* nonzero) {
  const size_t length = Length(text, 32);
  if (length == SIZE_MAX || length == 0) {
    return false;
  }
  size_t i = text[0] == '-' ? 1U : 0U;
  *nonzero = false;
  if (i == length || text[i] < '0' || text[i] > '9') {
    return false;
  }
  const bool leading_zero = text[i] == '0';
  size_t digits = 0;
  while (i < length && text[i] >= '0' && text[i] <= '9') {
    *nonzero = *nonzero || text[i] != '0';
    ++digits;
    ++i;
  }
  if (leading_zero && digits > 1) {
    return false;
  }
  if (i < length && text[i] == '.') {
    ++i;
    const size_t begin = i;
    while (i < length && text[i] >= '0' && text[i] <= '9') {
      *nonzero = *nonzero || text[i] != '0';
      ++i;
    }
    if (i == begin) {
      return false;
    }
  }
  if (i < length && (text[i] == 'e' || text[i] == 'E')) {
    ++i;
    if (i < length && (text[i] == '+' || text[i] == '-')) {
      ++i;
    }
    const size_t begin = i;
    while (i < length && text[i] >= '0' && text[i] <= '9') {
      ++i;
    }
    if (i == begin) {
      return false;
    }
  }
  return i == length;
}
ParamError ParamParseValue(ParamType type, const char* text,
                           ParamValue* value) {
  if (value == NULL || text == NULL) {
    return kParamValidation;
  }
  if (Length(text, 32) == SIZE_MAX) {
    return kParamSyntax;
  }
  ParamValue result = {0};
  ParamError error;
  switch (type) {
    case kParamBool:
    case kParamU32:
      error = Unsigned(text, type == kParamBool ? 1U : UINT32_MAX, &result.u32);
      if (error != kParamOk) {
        return error;
      }
      break;
    case kParamI32: {
      const bool negative = text[0] == '-';
      uint32_t magnitude;
      error = Unsigned(text + (negative ? 1 : 0),
                       negative ? UINT32_C(2147483648) : INT32_MAX, &magnitude);
      if (error != kParamOk) {
        return error;
      }
      if (negative && magnitude == 0) {
        return kParamSyntax;
      }
      result.i32 =
          negative ? (magnitude == UINT32_C(2147483648) ? INT32_MIN
                                                        : -(int32_t)magnitude)
                   : (int32_t)magnitude;
      break;
    }
    case kParamF32: {
      bool nonzero;
      if (!FloatGrammar(text, &nonzero)) {
        return kParamSyntax;
      }
      char* end;
      // C locale/default IEEE rounding is the firmware's numeric environment.
      // ERANGE alone is not rejection: representable subnormals are allowed.
      result.f32 = strtof(text, &end);
      if (*end != '\0' || !isfinite(result.f32) ||
          (nonzero && result.f32 == 0)) {
        return kParamRange;
      }
      if (result.f32 == 0) {
        result.f32 = 0;
      }
      break;
    }
    default:
      return kParamValidation;
  }
  *value = result;
  return kParamOk;
}
static bool ValueValid(ParamType type, ParamValue value) {
  return type == kParamBool ? value.u32 <= 1U
                            : (type == kParamU32 || type == kParamI32 ||
                               (type == kParamF32 && isfinite(value.f32)));
}
ParamError ParamFormatValue(ParamType type, ParamValue value, char* text,
                            size_t capacity) {
  if (text == NULL || capacity == 0) {
    return kParamSize;
  }
  text[0] = '\0';
  if (!ValueValid(type, value)) {
    return kParamRange;
  }
  int length;
  if (type == kParamF32) {
    length = snprintf(text, capacity, "%.9g",
                      value.f32 == 0 ? 0.0 : (double)value.f32);
  } else if (type == kParamI32) {
    length = snprintf(text, capacity, "%" PRId32, value.i32);
  } else {
    length = snprintf(text, capacity, "%" PRIu32, value.u32);
  }
  return length < 0 || (size_t)length >= capacity ? kParamSize : kParamOk;
}
static bool Between(ParamType type, ParamValue value, ParamValue low,
                    ParamValue high) {
  if (!ValueValid(type, value)) {
    return false;
  }
  if (type == kParamF32) {
    return value.f32 >= low.f32 && value.f32 <= high.f32;
  }
  if (type == kParamI32) {
    return value.i32 >= low.i32 && value.i32 <= high.i32;
  }
  return value.u32 >= low.u32 && value.u32 <= high.u32;
}
static bool InBounds(const ParamDefinition* d, ParamValue value) {
  ParamValue low, high;
  return ParamParseValue(d->type, d->minimum, &low) == kParamOk &&
         ParamParseValue(d->type, d->maximum, &high) == kParamOk &&
         Between(d->type, value, low, high);
}
ParamError ParamRegistryMeta(const ParamRegistry* state, size_t index,
                             char* text, size_t capacity) {
  if (state == NULL || !state->initialized) {
    return kParamState;
  }
  if (index >= state->count) {
    return kParamNotFound;
  }
  if (text == NULL || capacity == 0) {
    return kParamSize;
  }
  const ParamDefinition* d = &state->definitions[index];
  char numbers[3][kParamValueTextBytes];
  const char* tokens[] = {d->minimum, d->maximum, d->default_value};
  for (unsigned i = 0; i < 3U; ++i) {
    ParamValue value;
    if (ParamParseValue(d->type, tokens[i], &value) != kParamOk ||
        ParamFormatValue(d->type, value, numbers[i], sizeof(numbers[i])) !=
            kParamOk) {
      return kParamValidation;
    }
  }
  const int length =
      snprintf(text, capacity, "%s %s %s %s %s %s %s %u", d->name,
               kTypes[d->type], d->unit, numbers[0], numbers[1], numbers[2],
               kPolicies[d->policy], d->persist ? 1U : 0U);
  return length < 0 || (size_t)length >= capacity ? kParamSize : kParamOk;
}
ParamError ParamRegistryInit(ParamRegistry* state,
                             const ParamDefinition* definitions, size_t count,
                             ParamValidator validate, void* context) {
  if (state == NULL || count > kParamMaxCount ||
      (count != 0 && definitions == NULL)) {
    return kParamValidation;
  }
  ParamRegistry next = {.definitions = definitions,
                        .count = count,
                        .validate = validate,
                        .context = context,
                        .ram_generation = 1,
                        .initialized = true};
  uint32_t crc = UINT32_MAX;
  uint32_t persist_crc = UINT32_MAX;
  for (size_t i = 0; i < count; ++i) {
    const ParamDefinition* d = &definitions[i];
    if (!Name(d->name) || d->unit == NULL ||
        !(strcmp(d->unit, "-") == 0 || Name(d->unit)) ||
        (unsigned)d->type > kParamF32 || (unsigned)d->policy > kParamBoundary ||
        (i != 0 && strcmp(definitions[i - 1].name, d->name) >= 0) ||
        ParamParseValue(d->type, d->default_value, &next.values[i]) !=
            kParamOk ||
        !InBounds(d, next.values[i])) {
      return kParamValidation;
    }
    char row[256];
    if (ParamRegistryMeta(&next, i, row, sizeof(row)) != kParamOk) {
      return kParamValidation;
    }
    const size_t length = strlen(row);
    crc = Crc32Update(crc, (const uint8_t*)row, length);
    static const uint8_t kNewline = '\n';
    crc = Crc32Update(crc, &kNewline, 1);
    if (d->persist) {
      persist_crc = Crc32Update(persist_crc, (const uint8_t*)row, length);
      persist_crc = Crc32Update(persist_crc, &kNewline, 1);
    }
  }
  if (validate != NULL && !validate(context, next.values, count)) {
    return kParamValidation;
  }
  next.schema = crc ^ UINT32_MAX;
  next.persist_schema = persist_crc ^ UINT32_MAX;
  *state = next;
  return kParamOk;
}
ParamError ParamRegistryFind(const ParamRegistry* state, const char* name,
                             size_t* index) {
  if (state == NULL || !state->initialized || index == NULL) {
    return kParamState;
  }
  if (!Name(name)) {
    return kParamNotFound;
  }
  size_t left = 0, right = state->count;
  while (left < right) {
    const size_t middle = left + (right - left) / 2;
    const int difference = strcmp(name, state->definitions[middle].name);
    if (difference == 0) {
      *index = middle;
      return kParamOk;
    }
    if (difference < 0) {
      right = middle;
    } else {
      left = middle + 1;
    }
  }
  return kParamNotFound;
}
ParamError ParamRegistryGet(const ParamRegistry* state, const char* name,
                            ParamValue* value, uint32_t* generation) {
  if (value == NULL || generation == NULL) {
    return kParamValidation;
  }
  size_t index;
  const ParamError error = ParamRegistryFind(state, name, &index);
  if (error != kParamOk) {
    return error;
  }
  *value = state->values[index];
  *generation = state->ram_generation;
  return kParamOk;
}
void ParamRegistryResetTransient(ParamRegistry* state, const char* name) {
  size_t index;
  if (ParamRegistryFind(state, name, &index) != kParamOk) {
    return;
  }
  const ParamDefinition* d = &state->definitions[index];
  if (!d->persist && d->policy != kParamRo) {
    ParamValue initial;
    if (ParamParseValue(d->type, d->default_value, &initial) == kParamOk) {
      state->values[index] = initial;
      state->shadow[index] = initial;
    }
  }
}
static ParamError CanPrepare(ParamRegistry* state, uint32_t token) {
  if (state == NULL || !state->initialized || token == 0) {
    return kParamState;
  }
  if (state->pending) {
    return kParamBusy;
  }
  return state->ram_generation == UINT32_MAX ? kParamSize : kParamOk;
}
static void Prepared(ParamRegistry* state, uint32_t token, uint32_t now_ms,
                     ParamPolicy policy, bool load) {
  state->token = token;
  state->started_ms = now_ms;
  state->pending_policy = policy;
  state->pending_load = load;
  state->pending = true;
}
ParamError ParamRegistryPrepareSet(ParamRegistry* state, const char* name,
                                   const char* value, uint32_t token,
                                   uint32_t now_ms, bool stopped) {
  ParamError error = CanPrepare(state, token);
  if (error != kParamOk) {
    return error;
  }
  size_t index;
  error = ParamRegistryFind(state, name, &index);
  if (error != kParamOk) {
    return error;
  }
  const ParamDefinition* d = &state->definitions[index];
  if (d->policy == kParamRo) {
    return kParamReadOnly;
  }
  if (d->policy == kParamStopped && !stopped) {
    return kParamState;
  }
  ParamValue parsed;
  error = ParamParseValue(d->type, value, &parsed);
  if (error != kParamOk) {
    return error;
  }
  if (!InBounds(d, parsed)) {
    return kParamRange;
  }
  memcpy(state->shadow, state->values, state->count * sizeof(ParamValue));
  state->shadow[index] = parsed;
  if (state->validate != NULL &&
      !state->validate(state->context, state->shadow, state->count)) {
    return kParamValidation;
  }
  Prepared(state, token, now_ms, d->policy, false);
  return kParamOk;
}
static ParamError LoadShadow(ParamRegistry* state,
                             const ParamSnapshot* snapshot) {
  if (snapshot == NULL) {
    return kParamValidation;
  }
  if (snapshot->schema != state->schema) {
    return kParamSchema;
  }
  if (snapshot->count > kParamMaxCount) {
    return kParamSize;
  }
  memcpy(state->shadow, state->values, state->count * sizeof(ParamValue));
  size_t entry = 0;
  for (size_t i = 0; i < state->count; ++i) {
    const ParamDefinition* d = &state->definitions[i];
    if (!d->persist) {
      continue;
    }
    if (entry >= snapshot->count || snapshot->entries[entry].index != i ||
        snapshot->entries[entry].type != d->type ||
        !InBounds(d, snapshot->entries[entry].value)) {
      return kParamValidation;
    }
    state->shadow[i] = snapshot->entries[entry++].value;
  }
  // Bad diagnostics keep their current values and do not prevent LOAD.
  const size_t diagnostic_count =
      snapshot->diagnostic_count <= kParamLoadDiagnostics
          ? snapshot->diagnostic_count
          : 0;
  for (size_t i = 0; i < diagnostic_count; ++i) {
    const ParamEntry* diagnostic = &snapshot->diagnostics[i];
    if (diagnostic->index >= state->count) {
      continue;
    }
    const ParamDefinition* d = &state->definitions[diagnostic->index];
    if (d->persist || d->policy != kParamRo || d->type != diagnostic->type ||
        !InBounds(d, diagnostic->value)) {
      continue;
    }
    state->shadow[diagnostic->index] = diagnostic->value;
  }
  if (entry != snapshot->count ||
      (state->validate != NULL &&
       !state->validate(state->context, state->shadow, state->count))) {
    return kParamValidation;
  }
  return kParamOk;
}
ParamError ParamRegistryPrepareLoad(ParamRegistry* state,
                                    const ParamSnapshot* snapshot,
                                    uint32_t token, uint32_t now_ms,
                                    bool stopped) {
  const ParamError error = CanPrepare(state, token);
  if (error != kParamOk) {
    return error;
  }
  if (!stopped) {
    return kParamState;
  }
  const ParamError loaded = LoadShadow(state, snapshot);
  if (loaded != kParamOk) {
    return loaded;
  }
  Prepared(state, token, now_ms, kParamStopped, true);
  return kParamOk;
}
ParamError ParamRegistryExpire(ParamRegistry* state, uint32_t now_ms) {
  if (state == NULL || !state->initialized) {
    return kParamState;
  }
  const uint32_t timeout =
      state->pending_load ? kLoadTimeoutMs : kCommitTimeoutMs;
  if (state->pending && now_ms - state->started_ms >= timeout) {
    state->pending = false;
    return kParamTimeout;
  }
  return kParamOk;
}
ParamError ParamRegistryCancel(ParamRegistry* state, uint32_t token) {
  if (state == NULL || !state->initialized) {
    return kParamState;
  }
  if (!state->pending || state->token != token) {
    return kParamNotFound;
  }
  state->pending = false;
  return kParamOk;
}
ParamError ParamRegistryCommit(ParamRegistry* state, uint32_t token,
                               uint32_t now_ms, bool stopped) {
  if (state == NULL || !state->initialized) {
    return kParamState;
  }
  if (!state->pending || state->token != token) {
    return kParamNotFound;
  }
  const ParamError expired = ParamRegistryExpire(state, now_ms);
  if (expired != kParamOk) {
    return expired;
  }
  state->pending = false;
  if (state->pending_policy == kParamStopped && !stopped) {
    return kParamState;
  }
  if (state->ram_generation == UINT32_MAX) {
    return kParamSize;
  }
  if (state->validate != NULL &&
      !state->validate(state->context, state->shadow, state->count)) {
    return kParamValidation;
  }
  memcpy(state->values, state->shadow, state->count * sizeof(ParamValue));
  ++state->ram_generation;
  if (state->pending_load) {
    state->saved_generation = state->ram_generation;
  }
  return kParamOk;
}
ParamError ParamRegistryBootLoad(ParamRegistry* state,
                                 const ParamSnapshot* snapshot) {
  if (state == NULL || !state->initialized || state->pending ||
      state->ram_generation != 1 || state->saved_generation != 0) {
    return kParamState;
  }
  const ParamError error = LoadShadow(state, snapshot);
  if (error != kParamOk) {
    return error;
  }
  memcpy(state->values, state->shadow, state->count * sizeof(ParamValue));
  state->saved_generation = 1;
  return kParamOk;
}
ParamError ParamRegistryExport(const ParamRegistry* state,
                               ParamSnapshot* snapshot) {
  if (state == NULL || !state->initialized || snapshot == NULL) {
    return kParamState;
  }
  snapshot->schema = state->schema;
  snapshot->ram_generation = state->ram_generation;
  snapshot->count = 0;
  snapshot->diagnostic_count = 0;
  for (size_t i = 0; i < state->count; ++i) {
    if (state->definitions[i].persist) {
      snapshot->entries[snapshot->count++] =
          (ParamEntry){.index = (uint16_t)i,
                       .type = state->definitions[i].type,
                       .value = state->values[i]};
    }
  }
  return kParamOk;
}
ParamError ParamRegistryMarkSaved(ParamRegistry* state,
                                  uint32_t captured_ram_generation) {
  if (state == NULL || !state->initialized) {
    return kParamState;
  }
  if (captured_ram_generation == 0 ||
      captured_ram_generation > state->ram_generation) {
    return kParamRange;
  }
  state->saved_generation = captured_ram_generation;
  return kParamOk;
}
