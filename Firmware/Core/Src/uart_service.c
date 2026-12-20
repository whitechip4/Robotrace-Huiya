#include "uart_service.h"

#include <inttypes.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#include "crc32.h"

static const char* const kResults[] = {
    "NONE", "SYNTAX",    "RANGE",  "UNSUPPORTED", "NOT_FOUND", "STATE",
    "BUSY", "READ_ONLY", "POLICY", "SCHEMA",      "CRC",       "OFFSET",
    "SIZE", "EXPIRED",   "IO",     "VALIDATION",  "TIMEOUT",   "INTERNAL"};
const char* UartResultName(UartResult result) {
  return (unsigned)result < sizeof(kResults) / sizeof(kResults[0])
             ? kResults[result]
             : "INTERNAL";
}
static UartResult ParamResult(ParamError result) {
  static const UartResult kMap[] = {
      kUartOk,    kUartSyntax, kUartRange,      kUartNotFound, kUartReadOnly,
      kUartState, kUartBusy,   kUartValidation, kUartSize,     kUartSchema,
      kUartCrc,   kUartIo,     kUartTimeout};
  return (unsigned)result < sizeof(kMap) / sizeof(kMap[0]) ? kMap[result]
                                                           : kUartInternal;
}
static void Reply(uint8_t* out, size_t* length, const char* format, ...) {
  va_list arguments;
  va_start(arguments, format);
  const int size =
      vsnprintf((char*)out, kUartPayloadCapacity, format, arguments);
  va_end(arguments);
  if (size < 0 || size >= kUartPayloadCapacity) {
    memcpy(out, "ERR INTERNAL", 12);
    *length = 12;
  } else {
    *length = (size_t)size;
  }
}
static void Error(uint8_t* out, size_t* length, UartResult result) {
  Reply(out, length, "ERR %s", UartResultName(result));
}
static void Epoch(UartService* s) {
  if (s->session_epoch != s->session.epoch) {
    if (s->handle != 0) {
      s->storage.close(s->storage.context);
    }
    s->handle = 0;
    s->allocated_handles = 0;
    s->session_epoch = s->session.epoch;
  }
}
static void Release(UartService* s) {
  if (s->writer_claimed && !ParamJournalLocked(s->journal) &&
      s->active.id == 0) {
    s->storage.release(s->storage.context);
    s->writer_claimed = false;
  }
}
static void Finished(UartService* s, UartResult error, uint32_t result) {
  if (s->active.id == 0) {
    return;
  }
  if (error != kUartOk) {
    (void)ParamRegistryCancel(s->parameters, s->active.id);
  }
  s->active.phase = error == kUartOk ? kUartOpDone : kUartOpFailed;
  s->active.error = error;
  s->active.result = error == kUartOk ? result : 0;
  s->history[s->history_next] = s->active;
  s->history_next = (s->history_next + 1U) % 32U;
  if (s->history_count < 32U) {
    ++s->history_count;
  }
  s->active = (UartOperation){0};
  s->await_boundary = false;
  Release(s);
}
static uint32_t Timeout(const UartService* s) {
  return s->active.kind == kUartOpSet ? 1000U : 30000U;
}
static bool Name(const char* value) {
  size_t i = 0;
  if (value == NULL || value[0] < 'a' || value[0] > 'z') {
    return false;
  }
  while (i < 49U && value[i] != '\0') {
    const char c = value[i++];
    if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '.' ||
          c == '_' || c == '-')) {
      return false;
    }
  }
  return i <= 48U;
}
static bool ObjectValid(const UartObject* object) {
  if (object->id == 0 || object->generation == 0 || object->version == 0 ||
      !Name(object->format)) {
    return false;
  }
  if (object->id <= 2U) {
    return strcmp(object->format, "opaque") == 0 && object->version == 1 &&
           object->size == (object->id == 1U ? 16384U : 1048576U);
  }
  return true;
}
static bool CapabilitiesValid(const char* caps) {
  if (caps == NULL) {
    return true;
  }
  const char* previous = "params";
  const char* token = caps;
  for (;;) {
    size_t n = 0;
    while (token[n] && token[n] != ',') {
      const char c = token[n];
      if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) {
        return false;
      }
      ++n;
    }
    if (n == 0 || n > 16 || strncmp(previous, token, n) >= 0) {
      return false;
    }
    previous = token;
    if (token[n] == 0) {
      // The INFO reply is far below the 512-byte payload; the normal
      // image's list is 85 characters with 's run_path.
      return (size_t)(token + n - caps) <= 128;
    }
    token += n + 1;
  }
}
bool UartServiceInit(UartService* s, uint64_t boot, ParamRegistry* parameters,
                     ParamJournal* journal, const UartStorageIo* storage) {
  if (s == NULL || parameters == NULL || !parameters->initialized ||
      storage == NULL || !CapabilitiesValid(storage->capabilities) ||
      journal == NULL || !journal->initialized || storage == NULL ||
      storage->catalog == NULL || storage->info == NULL ||
      storage->open == NULL || storage->read == NULL ||
      storage->close == NULL || storage->claim == NULL ||
      storage->release == NULL ||
      ((storage->encode != NULL || storage->decode != NULL ||
        storage->saved != NULL) &&
       (storage->encode == NULL || storage->decode == NULL ||
        storage->saved == NULL || storage->journal_schema == 0))) {
    return false;
  }
  *s = (UartService){.parameters = parameters,
                     .journal = journal,
                     .storage = *storage,
                     .run_state = kUartStopped,
                     .stopped = true,
                     .initialized = true};
  UartSessionInit(&s->session, boot);
  return true;
}
static UartResult Number(const char* text, uint32_t* number) {
  ParamValue value;
  const UartResult result =
      ParamResult(ParamParseValue(kParamU32, text, &value));
  if (result == kUartOk) {
    *number = value.u32;
  }
  return result;
}
static size_t Tokens(UartService* s, const uint8_t* input, size_t length,
                     char* tokens[5]) {
  if (length == 0 || length > kUartPayloadCapacity) {
    return 0;
  }
  size_t count = 1;
  tokens[0] = s->command;
  for (size_t i = 0; i < length; ++i) {
    const uint8_t c = input[i];
    if (c == ' ') {
      if (i == 0 || i + 1 == length || input[i - 1] == ' ' || count == 5) {
        return 0;
      }
      s->command[i] = '\0';
      tokens[count++] = s->command + i + 1;
    } else {
      if (c < '!' || c > '~') {
        return 0;
      }
      s->command[i] = (char)c;
    }
  }
  s->command[length] = '\0';
  return count;
}
static UartResult Accept(UartService* s, UartOperationKind kind,
                         const char* name, const char* value, uint32_t now_ms) {
  if (kind == kUartOpLoad && s->stopped) {
    // A stopped LOAD clears the setting even when the journal is busy.
    ParamRegistryResetTransient(s->parameters, "run.goal_skip");
  }
  if (s->active.id != 0 || ParamJournalLocked(s->journal) ||
      s->writer_claimed) {
    return kUartBusy;
  }
  if (s->last_operation == UINT32_MAX) {
    return kUartSize;
  }
  if (kind != kUartOpSet && (!s->stopped || s->handle != 0)) {
    return !s->stopped ? kUartState : kUartBusy;
  }
  const uint32_t id = s->last_operation + 1U;
  UartResult result;
  if (kind == kUartOpSet) {
    result = ParamResult(ParamRegistryPrepareSet(s->parameters, name, value, id,
                                                 now_ms, s->stopped));
  } else {
    result = s->storage.claim(s->storage.context);
    if (result != kUartOk) {
      return result;
    }
    s->writer_claimed = true;
    if (kind == kUartOpSave) {
      result = ParamResult(ParamRegistryExport(s->parameters, &s->snapshot));
      s->saved_ram_generation = s->snapshot.ram_generation;
      if (result == kUartOk && s->storage.encode != NULL) {
        result =
            ParamResult(s->storage.encode(s->storage.context, &s->snapshot));
      }
      if (result == kUartOk) {
        result = ParamResult(ParamJournalBeginSave(s->journal, &s->snapshot,
                                                   now_ms, s->stopped));
      }
    } else {
      result = ParamResult(ParamJournalBeginLoad(s->journal,
                                                 s->storage.decode != NULL
                                                     ? s->storage.journal_schema
                                                     : s->parameters->schema,
                                                 now_ms, s->stopped));
    }
    if (result != kUartOk) {
      Release(s);
      return result;
    }
  }
  if (result != kUartOk) {
    return result;
  }
  s->last_operation = id;
  s->active = (UartOperation){.id = id,
                              .started_ms = now_ms,
                              .kind = kind,
                              .phase = kUartOpPending,
                              .error = kUartOk};
  s->await_boundary = kind == kUartOpSet;
  return kUartOk;
}
static const UartOperation* FindOperation(const UartService* s, uint32_t id) {
  if (id != 0 && s->active.id == id) {
    return &s->active;
  }
  for (size_t i = 0; i < s->history_count; ++i) {
    if (id != 0 && s->history[i].id == id) {
      return &s->history[i];
    }
  }
  return NULL;
}
static void Write32(uint8_t* p, uint32_t value) {
  for (unsigned i = 0; i < 4U; ++i) {
    p[i] = (uint8_t)(value >> (i * 8U));
  }
}
static void Dispatch(void* context, const uint8_t* input, size_t input_length,
                     uint32_t now_ms, uint8_t* kind, uint8_t* out,
                     size_t* length) {
  UartService* s = context;
  char* t[5];
  const size_t n = Tokens(s, input, input_length, t);
  UartResult error = kUartOk;
  *kind = kUartResponse;
  if (n == 0) {
    Error(out, length, kUartSyntax);
    return;
  }
  if (strcmp(t[0], "INFO") == 0) {
    if (n != 1) {
      error = kUartSyntax;
    } else {
      const char* caps = s->storage.capabilities;
      Reply(out, length,
            "OK INFO 1 %08" PRIX32 "%08" PRIX32 " 512 480 flash,params%s%s",
            (uint32_t)(s->session.boot >> 32), (uint32_t)s->session.boot,
            caps ? "," : "", caps ? caps : "");
      return;
    }
  } else if (strcmp(t[0], "STATUS") == 0) {
    static const char* const kStates[] = {"STOPPED", "RUNNING", "FAULT"};
    const bool reset = n == 2 && strcmp(t[1], "RESET") == 0;
    const bool imu = n == 2 && strcmp(t[1], "IMU") == 0;
    const bool current = n == 2 && strcmp(t[1], "CURRENT") == 0;
    const bool two_phase =
        n == 3 && strcmp(t[1], "CURRENT") == 0 && strcmp(t[2], "TWOPHASE") == 0;
    const bool uart = n == 2 && strcmp(t[1], "UART") == 0;
    const bool laps = n == 2 && strcmp(t[1], "LAPS") == 0;
    const bool gates = n == 2 && strcmp(t[1], "GATES") == 0;
    const bool steering = n == 2 && strcmp(t[1], "STEERING") == 0;
    // the old 26 fields by default; FALLBACK adds the 4 switches.
    const bool steering_fallback = n == 3 && strcmp(t[1], "STEERING") == 0 &&
                                   strcmp(t[2], "FALLBACK") == 0;
    // why C's path output was not valid.
    const bool steering_path =
        n == 3 && strcmp(t[1], "STEERING") == 0 && strcmp(t[2], "PATH") == 0;
    const bool fusion = n == 2 && strcmp(t[1], "FUSION") == 0;
    const bool fusion_detail = n == 2 && strcmp(t[1], "FUSION_DETAIL") == 0;
    const bool line_sat =
        n == 3 && strcmp(t[1], "LINE") == 0 && strcmp(t[2], "SAT") == 0;
    const bool start = n == 2 && strcmp(t[1], "START") == 0;
    const bool start_align =
        n == 3 && strcmp(t[1], "START") == 0 && strcmp(t[2], "ALIGN") == 0;
    const bool anchor = n == 2 && strcmp(t[1], "ANCHOR") == 0;
    const bool anchor_fit =
        n == 3 && strcmp(t[1], "ANCHOR") == 0 && strcmp(t[2], "FIT") == 0;
    const bool corner =
        n == 5 && strcmp(t[1], "ANCHOR") == 0 && strcmp(t[2], "SELECT") == 0;
    const bool correction = n == 3 && strcmp(t[1], "CORRECTION") == 0;
    const bool optics_cal =
        n == 3 && strcmp(t[1], "OPTICS") == 0 && strcmp(t[2], "CAL") == 0;
    const bool slow = n == 2 && strcmp(t[1], "SLOW") == 0;
    const bool timing = (n == 2 || n == 3) && strcmp(t[1], "TIMING") == 0;
    if (corner) {
      uint32_t index = 0;
      const bool advanced = strcmp(t[3], "X") == 0;
      if (!advanced && strcmp(t[3], "NC") != 0) {
        error = kUartSyntax;
      } else if ((error = Number(t[4], &index)) == kUartOk) {
        if (s->storage.corner_status == NULL) {
          error = kUartUnsupported;
        } else {
          const size_t size =
              s->storage.corner_status(s->storage.context, advanced, index,
                                       (char*)out, kUartPayloadCapacity);
          if (size > 0 && size < kUartPayloadCapacity) {
            *length = size;
            return;
          }
          error = kUartInternal;
        }
      }
    } else if (correction) {
      uint32_t index;
      if ((error = Number(t[2], &index)) == kUartOk) {
        if (!s->storage.correction_status) {
          error = kUartUnsupported;
        } else {
          const size_t size = s->storage.correction_status(
              s->storage.context, index, (char*)out, kUartPayloadCapacity);
          if (size > 0 && size < kUartPayloadCapacity) {
            *length = size;
            return;
          }
          error = kUartInternal;
        }
      }
    } else if (timing) {
      const unsigned which = n == 2                        ? 0U
                             : strcmp(t[2], "RUN") == 0    ? 1U
                             : strcmp(t[2], "LOAD") == 0   ? 2U
                             : strcmp(t[2], "OPTICS") == 0 ? 3U
                             : strcmp(t[2], "FLASH") == 0  ? 4U
                                                           : 5U;
      if (which > 4U) {
        error = kUartSyntax;
      } else if (!s->storage.timing_status) {
        error = kUartUnsupported;
      } else {
        const size_t size = s->storage.timing_status(
            s->storage.context, which, (char*)out, kUartPayloadCapacity);
        if (size > 0 && size < kUartPayloadCapacity) {
          *length = size;
          return;
        }
        error = kUartInternal;
      }
    } else if (reset || imu || current || two_phase || gates || laps ||
               steering || steering_fallback || steering_path || fusion ||
               fusion_detail || line_sat || uart || start || start_align ||
               anchor || anchor_fit || slow || optics_cal) {
      size_t (*reader)(void*, char*, size_t) =
          laps ? s->storage.lap_status : s->storage.gate_status;
      if (reset) {
        reader = s->storage.reset_status;
      } else if (imu) {
        reader = s->storage.imu_status;
      } else if (current) {
        reader = s->storage.current_status;
      } else if (two_phase) {
        reader = s->storage.current_two_phase_status;
      } else if (uart) {
        reader = s->storage.uart_status;
      } else if (steering) {
        reader = s->storage.steering_status;
      } else if (steering_fallback) {
        reader = s->storage.steering_fallback_status;
      } else if (steering_path) {
        reader = s->storage.steering_path_status;
      } else if (fusion) {
        reader = s->storage.fusion_status;
      } else if (fusion_detail) {
        reader = s->storage.fusion_detail_status;
      } else if (line_sat) {
        reader = s->storage.line_sat_status;
      } else if (start) {
        reader = s->storage.start_status;
      } else if (start_align) {
        reader = s->storage.start_align_status;
      } else if (anchor) {
        reader = s->storage.anchor_status;
      } else if (anchor_fit) {
        reader = s->storage.anchor_fit_status;
      } else if (slow) {
        reader = s->storage.slow_status;
      } else if (optics_cal) {
        reader = s->storage.optics_cal_status;
      }
      if (!reader) {
        error = kUartUnsupported;
      } else {
        const size_t size =
            reader(s->storage.context, (char*)out, kUartPayloadCapacity);
        if (size > 0 && size < kUartPayloadCapacity) {
          *length = size;
          return;
        }
        error = kUartInternal;
      }
    } else if (n != 1) {
      error = kUartSyntax;
    } else {
      Reply(out, length,
            "OK STATUS %s %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32,
            kStates[s->run_state], s->parameters->ram_generation,
            s->parameters->saved_generation, s->active.id, s->last_operation);
      return;
    }
  } else if (strcmp(t[0], "RAM") == 0) {
    if (n != 1) {
      error = kUartSyntax;
    } else if (s->storage.ram_status == NULL) {
      error = kUartUnsupported;
    } else {
      // The widest reply is over 384 characters: the
      // whole payload after "OK RAM ". Static, off the 2 KiB uartTask stack:
      // only the one UART service task replies.
      static char text[kUartPayloadCapacity - sizeof("OK RAM ") + 1U];
      s->storage.ram_status(s->storage.context, text, sizeof(text));
      Reply(out, length, "OK RAM %s", text);
      return;
    }
  } else if (strcmp(t[0], "PARAM") == 0) {
    if (n == 2 && strcmp(t[1], "COUNT") == 0) {
      Reply(out, length, "OK PARAM COUNT %" PRIu32 " %08" PRIX32,
            (uint32_t)s->parameters->count, s->parameters->schema);
      return;
    }
    uint32_t index = 0;
    if (n != 3 || strcmp(t[1], "META") != 0) {
      error = kUartSyntax;
    } else if ((error = Number(t[2], &index)) == kUartOk) {
      char meta[256];
      error = ParamResult(
          ParamRegistryMeta(s->parameters, index, meta, sizeof(meta)));
      if (error == kUartOk) {
        Reply(out, length, "OK META %" PRIu32 " %s %08" PRIX32, index, meta,
              s->parameters->schema);
        return;
      }
    }
  } else if (strcmp(t[0], "GET") == 0) {
    if (n != 2) {
      error = kUartSyntax;
    } else {
      size_t index;
      error = ParamResult(ParamRegistryFind(s->parameters, t[1], &index));
      if (error == kUartOk) {
        char value[kParamValueTextBytes];
        error = ParamResult(ParamFormatValue(
            s->parameters->definitions[index].type,
            s->parameters->values[index], value, sizeof(value)));
        if (error == kUartOk) {
          Reply(out, length, "OK GET %s %s %" PRIu32, t[1], value,
                s->parameters->ram_generation);
          return;
        }
      }
    }
  } else if (strcmp(t[0], "SET") == 0 || strcmp(t[0], "SAVE") == 0 ||
             strcmp(t[0], "LOAD") == 0) {
    const UartOperationKind operation =
        strcmp(t[0], "SET") == 0
            ? kUartOpSet
            : (strcmp(t[0], "SAVE") == 0 ? kUartOpSave : kUartOpLoad);
    if (n != (operation == kUartOpSet ? 3U : 1U)) {
      error = kUartSyntax;
    } else {
      error = Accept(s, operation, operation == kUartOpSet ? t[1] : NULL,
                     operation == kUartOpSet ? t[2] : NULL, now_ms);
      if (error == kUartOk) {
        Reply(out, length, "OK PENDING %" PRIu32, s->active.id);
        return;
      }
    }
  } else if (strcmp(t[0], "OP") == 0) {
    uint32_t id = 0;
    if (n != 2) {
      error = kUartSyntax;
    } else if ((error = Number(t[1], &id)) == kUartOk) {
      const UartOperation* operation = FindOperation(s, id);
      if (operation == NULL) {
        error = kUartNotFound;
      } else {
        static const char* const kPhases[] = {"PENDING", "DONE", "FAILED"};
        Reply(out, length, "OK OP %" PRIu32 " %s %s %" PRIu32, id,
              kPhases[operation->phase], UartResultName(operation->error),
              operation->result);
        return;
      }
    }
  } else if (strcmp(t[0], "OBJ") == 0) {
    uint32_t catalog = 0, count = 0, revision = 0, index = 0;
    if (!s->stopped) {
      error = kUartState;
    } else if (s->writer_claimed || ParamJournalLocked(s->journal)) {
      error = kUartBusy;
    } else if (n == 2 && strcmp(t[1], "COUNT") == 0) {
      error = s->storage.catalog(s->storage.context, &catalog, &count);
      if (error == kUartOk && (catalog == 0 || count < 2)) {
        error = kUartInternal;
      }
      if (error == kUartOk) {
        Reply(out, length, "OK OBJ COUNT %" PRIu32 " %" PRIu32, catalog, count);
        return;
      }
    } else if (n == 4 && strcmp(t[1], "INFO") == 0) {
      error = Number(t[2], &revision);
      if (error == kUartOk) {
        error = Number(t[3], &index);
      }
      if (error == kUartOk) {
        error = s->storage.catalog(s->storage.context, &catalog, &count);
      }
      if (error == kUartOk && revision != catalog) {
        error = kUartExpired;
      }
      if (error == kUartOk && index >= count) {
        error = kUartNotFound;
      }
      UartObject object;
      if (error == kUartOk) {
        error = s->storage.info(s->storage.context, revision, index, &object);
      }
      if (error == kUartOk &&
          (!ObjectValid(&object) || (index < 2 && object.id != index + 1U) ||
           (index >= 2 && object.id < 3))) {
        error = kUartInternal;
      }
      if (error == kUartOk) {
        Reply(out, length,
              "OK OBJ %" PRIu32 " %" PRIu32 " %" PRIu32 " %" PRIu32
              " %s %" PRIu32 " %" PRIu32 " %08" PRIX32,
              catalog, index, object.id, object.generation, object.format,
              object.version, object.size, object.crc);
        return;
      }
    } else {
      error = kUartSyntax;
    }
  } else if (strcmp(t[0], "READ") == 0 || strcmp(t[0], "CANCEL") == 0) {
    const bool cancel = strcmp(t[0], "CANCEL") == 0;
    uint32_t a = 0, b = 0, c = 0;
    if (!cancel && !s->stopped) {
      error = kUartState;
    } else if (!cancel &&
               (s->writer_claimed || ParamJournalLocked(s->journal))) {
      error = kUartBusy;
    } else if (!cancel && n == 4 && strcmp(t[1], "BEGIN") == 0) {
      error = Number(t[2], &a);
      if (error == kUartOk) {
        error = Number(t[3], &b);
      }
      if (error == kUartOk && s->handle != 0) {
        error = kUartBusy;
      }
      if (error == kUartOk && s->allocated_handles == UINT32_MAX) {
        error = kUartSize;
      }
      if (error == kUartOk) {
        error = s->storage.open(s->storage.context, a, b, &s->object);
      }
      if (error == kUartOk && (!ObjectValid(&s->object) || s->object.id != a ||
                               s->object.generation != b)) {
        s->storage.close(s->storage.context);
        error = kUartInternal;
      }
      if (error == kUartOk) {
        s->handle = ++s->allocated_handles;
        Reply(out, length,
              "OK READ %" PRIu32 " %" PRIu32 " %08" PRIX32 " %s %" PRIu32,
              s->handle, s->object.size, s->object.crc, s->object.format,
              s->object.version);
        return;
      }
    } else if ((cancel && n == 2) ||
               (!cancel && n == 3 && strcmp(t[1], "END") == 0)) {
      error = Number(t[cancel ? 1 : 2], &a);
      if (error == kUartOk && (a == 0 || a != s->handle)) {
        error = kUartExpired;
      }
      if (error == kUartOk) {
        if (cancel) {
          Reply(out, length, "OK CANCEL %" PRIu32, a);
        } else {
          Reply(out, length, "OK READ END %" PRIu32 " %" PRIu32 " %08" PRIX32,
                a, s->object.size, s->object.crc);
        }
        s->storage.close(s->storage.context);
        s->handle = 0;
        return;
      }
    } else if (!cancel && n == 4) {
      error = Number(t[1], &a);
      if (error == kUartOk) {
        error = Number(t[2], &b);
      }
      if (error == kUartOk) {
        error = Number(t[3], &c);
      }
      if (error == kUartOk && (a == 0 || a != s->handle)) {
        error = kUartExpired;
      }
      if (error == kUartOk && (c == 0 || c > 480)) {
        error = kUartSize;
      }
      if (error == kUartOk && (b > s->object.size || c > s->object.size - b)) {
        error = kUartOffset;
      }
      const bool route = strcmp(s->object.format, "route_v1") == 0;
      const size_t head = route ? 24U : 16U;
      if (error == kUartOk) {
        error =
            s->storage.read(s->storage.context, &s->object, b, out + head, c);
      }
      if (error == kUartOk) {
        Write32(out, a);
        Write32(out + 4, b);
        out[8] = (uint8_t)c;
        out[9] = (uint8_t)(c >> 8);
        out[10] = out[11] = 0;
        Write32(out + 12, Crc32(out + head, c));
        if (route) {
          Write32(out + 16, s->object.generation);
          Write32(out + 20, s->object.crc);
        }
        *length = head + c;
        *kind = kUartReadData;
        return;
      }
    } else {
      error = kUartSyntax;
    }
  } else {
    error = kUartUnsupported;
  }
  Error(out, length, error);
}
bool UartServiceProcess(UartService* s, const UartFrame* request,
                        uint32_t now_ms, UartRunState run_state, bool stopped,
                        uint8_t* wire, size_t capacity, size_t* length) {
  if (length != NULL) {
    *length = 0;
  }
  if (s == NULL || !s->initialized || (unsigned)run_state > kUartFault) {
    return false;
  }
  s->run_state = run_state;
  s->stopped = stopped;
  UartSessionExpire(&s->session, now_ms);
  Epoch(s);
  const bool response = UartSessionProcess(&s->session, request, now_ms,
                                           Dispatch, s, wire, capacity, length);
  Epoch(s);
  return response;
}
void UartServiceStep(UartService* s, uint32_t now_ms, UartRunState run_state,
                     bool stopped) {
  if (s == NULL || !s->initialized || (unsigned)run_state > kUartFault) {
    return;
  }
  s->run_state = run_state;
  s->stopped = stopped;
  UartSessionExpire(&s->session, now_ms);
  Epoch(s);
  if (s->active.id != 0 && now_ms - s->active.started_ms >= Timeout(s)) {
    Finished(s, kUartTimeout, 0);
  }
  if (s->active.id != 0 && !s->await_boundary) {
    const ParamError result = ParamJournalStep(s->journal, now_ms, stopped);
    if (s->journal->phase == kParamJournalFailed) {
      Finished(s, ParamResult(result), 0);
    } else if (s->journal->phase == kParamJournalDone) {
      if (s->active.kind == kUartOpSave) {
        if (s->storage.saved != NULL) {
          s->storage.saved(s->storage.context, &s->snapshot);
        }
        const ParamError saved =
            ParamRegistryMarkSaved(s->parameters, s->saved_ram_generation);
        Finished(s, ParamResult(saved), s->parameters->saved_generation);
      } else {
        ParamError loaded = ParamJournalSnapshot(s->journal, &s->snapshot);
        if (loaded == kParamOk && s->storage.decode != NULL) {
          loaded = s->storage.decode(s->storage.context, &s->snapshot);
        }
        if (loaded == kParamOk) {
          loaded = ParamRegistryPrepareLoad(s->parameters, &s->snapshot,
                                            s->active.id, now_ms, stopped);
        }
        if (loaded != kParamOk) {
          Finished(s, ParamResult(loaded), 0);
        } else {
          s->await_boundary = true;
        }
      }
    }
  } else if (s->active.id == 0 && ParamJournalLocked(s->journal)) {
    (void)ParamJournalStep(s->journal, now_ms, stopped);
  } else if (!s->writer_claimed && s->storage.step != NULL) {
    s->storage.step(s->storage.context);
  }
  Release(s);
}
UartResult UartServiceBoundary(UartService* s, uint32_t now_ms, bool stopped) {
  if (s == NULL || !s->initialized || s->active.id == 0 || !s->await_boundary) {
    return kUartState;
  }
  if (now_ms - s->active.started_ms >= Timeout(s)) {
    Finished(s, kUartTimeout, 0);
    return kUartTimeout;
  }
  const UartResult result = ParamResult(
      ParamRegistryCommit(s->parameters, s->active.id, now_ms, stopped));
  Finished(s, result, s->parameters->ram_generation);
  return result;
}
bool UartServiceRunBlocked(const UartService* s) {
  return s != NULL && (s->active.id != 0 || s->handle != 0 ||
                       s->writer_claimed || ParamJournalLocked(s->journal));
}
bool UartServiceSessionActive(const UartService* s) {
  return s != NULL && s->session.active;
}
