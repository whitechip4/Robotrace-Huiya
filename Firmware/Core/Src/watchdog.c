#include "watchdog.h"

#include <stddef.h>

#include "crc32.h"

void WatchdogInit(Watchdog* s, uint32_t now, uint32_t deadline,
                  uint32_t required) {
  *s = (Watchdog){.checked = now,
                  .clock_cycles = now,
                  .deadline = deadline,
                  .required = required};
  for (unsigned i = 0; i < kWatchdogTasks; ++i) {
    s->progressed[i] = now;
  }
  if (!deadline || deadline >= UINT32_C(0x80000000) || !required ||
      (required >> kWatchdogTasks)) {
    s->expired = UINT32_MAX;
  }
}

void WatchdogFocDemand(Watchdog* s, uint32_t now, uint32_t mask,
                       const uint32_t completed[kWatchdogTasks]) {
  const uint32_t foc = (1U << kWatchdogFocLeft) | (1U << kWatchdogFocRight);
  const uint32_t wanted = (mask & 3U) << kWatchdogFocLeft;
  for (unsigned i = kWatchdogFocLeft; i <= kWatchdogFocRight; ++i) {
    if (!(s->required & (1U << i))) {
      s->progressed[i] = now;
      s->seen[i] = completed[i];
    }
  }
  s->required = (s->required & ~foc) | wanted;
}

bool WatchdogClockStep(Watchdog* s, uint32_t cycles, uint32_t tick,
                       bool enabled) {
  if (!enabled ||
      (tick - s->clock_tick >= 20U && cycles - s->clock_cycles < 280000U)) {
    s->expired = UINT32_MAX;
  }
  if (tick - s->clock_tick >= 20U) {
    s->clock_tick = tick;
    s->clock_cycles = cycles;
  }
  return !s->expired;
}

enum { kRecordVersion = 2 };

void WatchdogRecordSeal(WatchdogResetRecord* r) {
  r->magic = UINT32_C(0x48574431);
  r->version = kRecordVersion;
  r->crc = Crc32((const uint8_t*)r, offsetof(WatchdogResetRecord, crc));
}

bool WatchdogRecordValid(const WatchdogResetRecord* r) {
  return r->magic == UINT32_C(0x48574431) && r->version == kRecordVersion &&
         r->crc == Crc32((const uint8_t*)r, offsetof(WatchdogResetRecord, crc));
}

uint32_t WatchdogBootAdvance(WatchdogBootCount* c) {
  uint32_t next = 1U;
  if ((c->value ^ c->inverse) == UINT32_MAX) {
    next = c->value + 1U;
    if (next == 0U) {
      next = 1U;
    }
  }
  c->value = next;
  c->inverse = ~next;
  return next;
}

bool WatchdogStep(Watchdog* s, uint32_t now,
                  const uint32_t completed[kWatchdogTasks]) {
  if (s->expired) {
    return false;
  }
  if (now - s->checked >= s->deadline) {
    s->expired = UINT32_MAX;
    s->late = now - s->checked;
  }
  s->checked = now;
  for (unsigned i = 0; i < kWatchdogTasks; ++i) {
    if (!(s->required & (1U << i))) {
      continue;
    }
    // Check the old deadline before accepting a late completion.
    const uint32_t age = now - s->progressed[i];
    if (age >= s->deadline) {
      s->expired |= 1U << i;
      if (age > s->late) {
        s->late = age;
      }
    }
    if (completed[i] != s->seen[i]) {
      s->seen[i] = completed[i];
      s->progressed[i] = now;
    }
  }
  return !s->expired;
}
