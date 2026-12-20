#pragma once
#include <errno.h>
#include <stdio.h>
#include <stdlib.h>

#include "recorder.h"
struct Control {
  bool (*extension)(Control&, const char*) = nullptr;
  const uint32_t* uartBaud = nullptr;
  char line[96]{};
  size_t used = 0;
  const char* rejection = nullptr;
  uint8_t output[1600]{};
  size_t sent = 0, length = 0;
  bool pending() const { return sent < length; }
  void clear() {
    used = sent = length = 0;
    rejection = nullptr;
  }
  void info(const Recorder& r, const char* boot) {
    length = snprintf(
        reinterpret_cast<char*>(output), sizeof(output),
        "{\"available\":%s,\"boot_id\":\"%s\",\"generation\":%llu,\"capacity\":"
        "%u,\"retained_bytes\":%u,\"total_bytes\":%llu,\"overwritten_bytes\":%"
        "llu,\"skipped_bytes\":%llu,\"recording\":%s,\"uart_errors\":%lu,"
        "\"gaps\":%lu,\"first_ms\":%lu,\"last_ms\":%lu,"
        "\"fifo_overruns\":%lu,\"rx_buffer_full\":%lu,"
        "\"frame_errors\":%lu,\"parity_errors\":%lu,"
        "\"bridge_overflows\":%lu,\"socket_errors\":%lu,"
        "\"event_queue_full\":%lu,\"uart_baud\":%lu}\n",
        r.available() ? "true" : "false", boot,
        static_cast<unsigned long long>(r.generation),
        static_cast<unsigned>(r.capacity()),
        static_cast<unsigned>(r.retained()),
        static_cast<unsigned long long>(r.total),
        static_cast<unsigned long long>(r.overwritten),
        static_cast<unsigned long long>(r.skipped),
        r.recording ? "true" : "false", static_cast<unsigned long>(r.errors),
        static_cast<unsigned long>(r.gaps),
        static_cast<unsigned long>(r.firstMs),
        static_cast<unsigned long>(r.lastMs),
        static_cast<unsigned long>(r.fifoOverruns),
        static_cast<unsigned long>(r.bufferFull),
        static_cast<unsigned long>(r.frameErrors),
        static_cast<unsigned long>(r.parityErrors),
        static_cast<unsigned long>(r.bridgeOverflows),
        static_cast<unsigned long>(r.socketErrors),
        static_cast<unsigned long>(r.eventQueueFull),
        static_cast<unsigned long>(uartBaud ? *uartBaud : 0));
    sent = 0;
  }
  void error(const char* message) {
    length = snprintf(reinterpret_cast<char*>(output), sizeof(output),
                      "{\"error\":\"%s\"}\n", message);
    sent = 0;
  }
  void execute(Recorder& r, const char* boot) {
    line[used] = 0;
    if (extension && extension(*this, line)) {
      used = 0;
      return;
    }
    if (strcmp(line, "INFO") == 0)
      info(r, boot);
    else if (strcmp(line, "STOP") == 0) {
      r.recording = false;
      info(r, boot);
    } else if (strcmp(line, "START") == 0) {
      if (r.start())
        info(r, boot);
      else
        error("unavailable");
    } else if (strncmp(line, "READ ", 5) == 0) {
      const char* p = line + 5;
      uint64_t values[3]{};
      bool valid = true;
      for (int i = 0; i < 3 && valid; ++i) {
        if (*p < '0' || *p > '9') {
          valid = false;
          break;
        }
        char* end = nullptr;
        errno = 0;
        values[i] = strtoull(p, &end, 10);
        if (errno || end == p || (i < 2 ? *end != ' ' : *end != 0))
          valid = false;
        p = end + (i < 2 ? 1 : 0);
      }
      uint8_t bytes[1024];
      if (!valid || values[1] > SIZE_MAX || values[2] < 1 || values[2] > 1024 ||
          !r.read(values[0], static_cast<size_t>(values[1]),
                  static_cast<size_t>(values[2]), bytes))
        error("invalid_read");
      else {
        length = snprintf(
            reinterpret_cast<char*>(output), sizeof(output),
            "{\"offset\":%llu,\"length\":%llu,\"crc32\":\"%08lx\"}\n",
            static_cast<unsigned long long>(values[1]),
            static_cast<unsigned long long>(values[2]),
            static_cast<unsigned long>(captureCrc32(bytes, values[2])));
        memcpy(output + length, bytes, values[2]);
        length += values[2];
        sent = 0;
      }
    } else
      error("unsupported");
    used = 0;
  }
  void feed(uint8_t byte, Recorder& r, const char* boot) {
    if (byte == '\n') {
      if (rejection) {
        error(rejection);
        rejection = nullptr;
        used = 0;
      } else
        execute(r, boot);
    } else if (!rejection) {
      if (byte < 0x20 || byte > 0x7e)
        rejection = "invalid_character";
      else if (used >= sizeof(line) - 1)
        rejection = "line_too_long";
      else
        line[used++] = static_cast<char>(byte);
    }
  }
};
