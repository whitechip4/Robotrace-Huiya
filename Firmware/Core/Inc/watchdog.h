#ifndef HUIYA_WATCHDOG_H_
#define HUIYA_WATCHDOG_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kWatchdogControl,
  kWatchdogSensor,
  kWatchdogBackground,
  kWatchdogUart,
  kWatchdogDoctor,
  kWatchdogFocLeft,
  kWatchdogFocRight,
  kWatchdogTasks
} WatchdogTask;

// One owner samples completed-service counters. All times are wrapping DWT
// cycles; the fixed deadline must be less than half the clock's range.
typedef struct {
  uint32_t seen[kWatchdogTasks], progressed[kWatchdogTasks];
  uint32_t checked, deadline, required, expired;
  uint32_t clock_tick, clock_cycles;
  // Cycles from the last accepted progress (or the last check, for the
  // monitor itself) to the verdict. Largest over the expired items; 0 when
  // the clock check failed (a stopped DWT makes every age meaningless).
  // Measured on the target, not by the PC.
  uint32_t late;
} Watchdog;

void WatchdogInit(Watchdog* state, uint32_t now, uint32_t deadline,
                  uint32_t required);
// Expiry is permanent, including a late observer or a returning producer.
bool WatchdogStep(Watchdog* state, uint32_t now,
                  const uint32_t completed[kWatchdogTasks]);
// Dynamic FOC demand: new activation starts a fresh bounded lease; idle does
// not require ADC interrupts. Call before Step, with the same IRQ snapshot.
void WatchdogFocDemand(Watchdog* state, uint32_t now, uint32_t mask,
                       const uint32_t completed[kWatchdogTasks]);
// Only the forward comparison is used: a stopped RTOS tick during Flash must
// not invalidate a running DWT. tick is 1 kHz, DWT is 280 MHz.
bool WatchdogClockStep(Watchdog* state, uint32_t cycles, uint32_t tick,
                       bool enabled);

// Version 2: late_cycles (Watchdog.late) and the boot number of the expiry.
typedef struct {
  uint32_t magic, version, expired, cycles, tick, run_state, tune_state;
  uint32_t ui_state, reset_flags, motor_mask, late_cycles, boot, crc;
} WatchdogResetRecord;
void WatchdogRecordSeal(WatchdogResetRecord* record);
bool WatchdogRecordValid(const WatchdogResetRecord* record);

// Survives every reset in .noinit. A lost or random pair (power-on) restarts
// at 1; never 0, so a reader can tell "not yet initialized" from a boot.
typedef struct {
  uint32_t value, inverse;
} WatchdogBootCount;
uint32_t WatchdogBootAdvance(WatchdogBootCount* count);

#endif
