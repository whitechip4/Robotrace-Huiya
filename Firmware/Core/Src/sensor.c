#include "sensor.h"

#include <stddef.h>
#include <string.h>
/* the
   hardware takes a whole OFF+ON set by itself once started, so this machine
   only notices a set held on the board's flag, polls it to its end,
   publishes it or counts why not, reads the battery with the flag when due,
   and returns the flag. Nothing here stops a run: an invalid set, a refused
   start, a failed battery read or a failed release is counted and the next
   set goes on. */
static bool Elapsed(uint32_t now, uint32_t then, uint32_t span) {
  return (uint32_t)(now - then) >= span;
}
static bool Reached(uint32_t now, uint32_t at) {
  return (int32_t)(now - at) >= 0;
}
static uint32_t Until(uint32_t now, uint32_t at) {
  return Reached(now, at) ? 0U : at - now;
}
static uint32_t Min(uint32_t a, uint32_t b) { return a < b ? a : b; }
static uint32_t Clock(const Sensor* s, uint32_t now) {
  return s->io.now ? s->io.now(s->io.context) : now;
}
static bool IsSet(uint32_t held) {
  return held != 0U && held != kSensorHeldTaken;
}
/* A set held on the flag, started by this task or another: polled from its
   start. */
static void Notice(Sensor* s, uint32_t held, uint32_t now) {
  s->generation = held;
  uint32_t start = 0U;
  s->mark_us = s->io.held_start && s->io.held_start(s->io.context, &start)
                   ? start
                   : Clock(s, now);
  s->done_looked = false;
  s->discard = false;
  s->set_failed = false;
  s->phase = kSensorAcquiring;
}
static void Publish(Sensor* s, const SensorSet* set, uint32_t now);
/* Returns the flag. Busy: called again every pass (Stopping); the board
   forces the LED off itself once its cap has passed. Done: Idle, and the
   polled set, if any, published now. Error: SPI4 did not read back idle; a fault,
   retried below. The fault sets the board's permit to 0
   (the board does so itself first, before it frees the flag), so only
   sensorTask's retry takes the flag; the first Done gives the
   permit back. */
static void Release(Sensor* s, uint32_t now) {
  const SensorStatus result = s->io.release(s->io.context, s->set_failed);
  if (result == kSensorBusy) {
    if (s->phase != kSensorStopping) {
      s->mark_us = Clock(s, now);
      s->phase = kSensorStopping;
    }
    return;
  }
  s->set_failed = false;
  s->discard = false;
  const bool held = s->candidate_held;
  s->candidate_held = false;
  if (result == kSensorDone) {
    if (s->stop_retried) {
      s->stop_retried = false;
      s->io.set_permit(s->io.context, s->permit);
    }
    s->phase = kSensorIdle;
    if (held) {
      // The permit may have changed while the release was busy.
      if (s->permit != 0U && s->candidate.permit == s->permit) {
        Publish(s, &s->candidate, now);
      } else {
        ++s->aborted;
      }
    }
    return;
  }
  s->unreleased += held ? 1U : 0U;
  ++s->stop_errors;
  ++s->failed;
  s->mark_us = Clock(s, now);
  s->phase = kSensorFault;
  s->io.set_permit(s->io.context, 0U);
}
// A battery conversion with the flag held (a polled set's, or taken).
static void BatteryBegin(Sensor* s, uint32_t now) {
  s->battery_requested = false;
  if (!s->io.battery_start(s->io.context)) {
    ++s->battery_refused;
    ++s->failed;
    Release(s, now);
    return;
  }
  s->mark_us = Clock(s, now);
  s->phase = kSensorBattery;
}
static void PollBattery(Sensor* s, uint32_t now) {
  if (Elapsed(now, s->mark_us, s->config.battery_timeout_us)) {
    ++s->battery_timeouts;
    ++s->failed;
    Release(s, now);
    return;
  }
  uint16_t code = 0;
  const SensorStatus result = s->io.battery_poll(s->io.context, &code);
  if (result == kSensorBusy) {
    return;
  }
  if (result == kSensorDone && (code == 0U || code >= kSensorBatteryCodeTop)) {
    // a conversion at either end of the
    // 12-bit range is no pack voltage. It is a missing reading: the last
    // code stays and is not fresh again, so the runtime's 300 ms age decides
    // as for any missing read.
    ++s->battery_dropped;
  } else if (result == kSensorDone) {
    s->battery_code = code;
    s->battery_fresh = true;
  } else {
    ++s->battery_errors;
    ++s->failed;
  }
  Release(s, now);
}
static void Publish(Sensor* s, const SensorSet* set, uint32_t now) {
  s->pair.generation = set->number;
  s->pair.completed_us = Clock(s, now);
  memcpy(s->pair.off, set->off, sizeof(s->pair.off));
  memcpy(s->pair.on, set->on, sizeof(s->pair.on));
  s->pair_cycles = set->time_cycles;
  s->length_cycles = set->length_cycles;
  s->fresh = true;
  ++s->completed;
}
/* A set at its end: kept to publish only if valid, not aborted, and of the
   current permit (a set started for an older demand never reaches a
   consumer); an invalid set is counted once in cut and once per cause.
   Then the battery, if due, with the flag still held, and the release,
   whose Done publishes the kept set. */
static void PollSet(Sensor* s, uint32_t now) {
  // the time this poll begins, not ends.
  const bool at_end = !s->config.done_us ||
                      Reached(Clock(s, now), s->mark_us + s->config.done_us);
  SensorSet set;
  const SensorStatus result = s->io.set_poll(s->io.context, &set);
  s->done_looked = s->done_looked || at_end;
  if (result == kSensorBusy) {
    return;
  }
  if (result == kSensorDone && set.valid) {
    if (!s->discard && s->permit != 0U && set.permit == s->permit) {
      s->candidate = set;
      s->candidate_held = true;
    } else {
      ++s->aborted;
    }
  } else {
    ++s->cut;
    ++s->failed;
    for (unsigned i = 0; i < kSensorCauses; ++i) {
      s->causes[i] += (set.cause >> i) & 1U;
    }
    s->set_failed = true;
  }
  if (s->battery_requested) {
    BatteryBegin(s, now);
  } else {
    Release(s, now);
  }
}
// The fault's first retry comes when the next set is due, so one failed
// release costs one set; a retry that fails again waits fault_retry_us.
static bool EarlyRetry(const Sensor* s) {
  return s->config.fault_retry_us != 0U && !s->stop_retried;
}
static bool RetryDue(const Sensor* s, uint32_t now) {
  return (EarlyRetry(s) && Elapsed(now, s->mark_us, s->config.period_us)) ||
         (s->config.fault_retry_us != 0U &&
          Elapsed(now, s->mark_us, s->config.fault_retry_us));
}
static bool TimingValid(uint32_t period_us, uint32_t pulse_max_us) {
  return period_us && period_us <= 0x7fffffffU && pulse_max_us > 100U &&
         pulse_max_us < period_us;
}
bool SensorSetTiming(Sensor* s, uint32_t period_us, uint32_t pulse_max_us) {
  if (!s || s->phase != kSensorIdle || !TimingValid(period_us, pulse_max_us)) {
    return false;
  }
  s->config.period_us = period_us;
  s->config.pulse_max_us = pulse_max_us;
  return true;
}
bool SensorInit(Sensor* s, const SensorConfig* c, const SensorIo* io) {
  if (!s || !c || !io || !io->start || !io->take || !io->set_permit ||
      !io->held || !io->set_poll || !io->release || !io->battery_start ||
      !io->battery_poll || !TimingValid(c->period_us, c->pulse_max_us) ||
      !c->set_us || c->set_us > 0x7fffffffU || c->done_us >= c->set_us ||
      !c->battery_timeout_us || c->battery_timeout_us > 0x7fffffffU) {
    return false;
  }
  memset(s, 0, sizeof(*s));
  s->io = *io;
  s->config = *c;
  s->phase = kSensorIdle;
  s->io.set_permit(s->io.context, 0U);
  return true;
}
void SensorSetPermit(Sensor* s, uint32_t permit) {
  if (!s) {
    return;
  }
  s->permit = permit;
  // In a fault (and its retry) the board's permit stays 0 until a release
  // is done; that release gives it this permit.
  if (s->phase != kSensorFault && !s->stop_retried) {
    s->io.set_permit(s->io.context, permit);
  }
}
bool SensorRequest(Sensor* s, uint32_t now) {
  if (!s) {
    return false;
  }
  if (s->phase != kSensorIdle || s->permit == 0U ||
      s->io.held(s->io.context) != 0U) {
    ++s->skipped;
    return false;
  }
  if (!s->io.start(s->io.context, s->permit)) {
    ++s->scan_refused;
    return false;
  }
  Notice(s, s->io.held(s->io.context), now);
  return true;
}
void SensorAbort(Sensor* s, uint32_t now) {
  if (!s) {
    return;
  }
  s->fresh = false;
  if (s->candidate_held) {  // Polled, its release not done yet.
    s->candidate_held = false;
    ++s->aborted;
  }
  if (s->phase == kSensorIdle) {
    const uint32_t held = s->io.held(s->io.context);
    if (IsSet(held)) {
      Notice(s, held, now);
    }
  }
  if (s->phase == kSensorAcquiring) {
    s->discard = true;
  }
}
bool SensorQuiesce(Sensor* s, uint32_t now) {
  if (!s || s->phase == kSensorFault) {
    return false;
  }
  SensorSetPermit(s, 0U);
  SensorAbort(s, now);
  return true;
}
void SensorPoll(Sensor* s, uint32_t now) {
  if (!s) {
    return;
  }
  void* p = s->io.context;
  switch (s->phase) {
    case kSensorIdle: {
      const uint32_t held = s->io.held(p);
      if (IsSet(held)) {
        Notice(s, held, now);
        PollSet(s, now);  // It may be complete already (woken by its EOT).
      } else if (held == 0U && s->battery_requested &&
                 (s->permit == 0U || Elapsed(now, s->battery_requested_us,
                                             kSensorBatteryAloneUs))) {
        // No set came to share the flag: take it alone. A start that took
        // it first is noticed on the next pass.
        if (s->io.take(p)) {
          BatteryBegin(s, now);
        }
      }
      break;
    }
    case kSensorAcquiring:
      PollSet(s, now);
      break;
    case kSensorStopping:
      Release(s, now);
      break;
    case kSensorBattery:
      PollBattery(s, now);
      break;
    case kSensorFault:
      // A battery read takes the flag, and its release is a retry too.
      if (s->battery_requested || RetryDue(s, now)) {
        if (!s->io.take(p)) {
          break;
        }
        ++s->stop_retries;
        s->stop_retried = true;
        if (s->battery_requested) {
          BatteryBegin(s, now);
        } else {
          Release(s, now);
        }
      }
      break;
    default:
      break;
  }
}
uint32_t SensorNextWakeUs(const Sensor* s, uint32_t now) {
  if (!s) {
    return UINT32_MAX;
  }
  uint32_t next;
  switch (s->phase) {
    case kSensorIdle:
      if (!s->battery_requested) {
        return UINT32_MAX;
      }
      return s->permit == 0U
                 ? 0U
                 : Until(now, s->battery_requested_us + kSensorBatteryAloneUs);
    case kSensorAcquiring:
      // At the earliest end first, then at the overdue time.
      next =
          s->config.done_us ? Until(now, s->mark_us + s->config.done_us) : 0U;
      if (next) {
        return next;
      }
      /* a poll begun before the earliest end that
         ended past it (Busy) did not look at the end: once more at the
         shortest wake, then the overdue time. Without an earliest end
         (done_us 0) only the overdue time. */
      if (s->config.done_us && !s->done_looked) {
        return 0U;
      }
      next = Until(now, s->mark_us + s->config.set_us);
      return next ? next : kSensorSlowRepollUs;
    case kSensorStopping:
      return kSensorSlowRepollUs;
    case kSensorBattery:
      return Min(kSensorSlowRepollUs,
                 Until(now, s->mark_us + s->config.battery_timeout_us));
    case kSensorFault:
      if (s->battery_requested) {
        return 0U;
      }
      next = UINT32_MAX;
      if (EarlyRetry(s)) {
        next = Until(now, s->mark_us + s->config.period_us);
      }
      return s->config.fault_retry_us
                 ? Min(next, Until(now, s->mark_us + s->config.fault_retry_us))
                 : next;
    default:
      return UINT32_MAX;
  }
}
bool SensorTake(Sensor* s, SensorPair* out) {
  if (!s || !out || !s->fresh) {
    return false;
  }
  *out = s->pair;
  s->fresh = false;
  return true;
}
void SensorRequestBattery(Sensor* s, uint32_t now_us) {
  if (s && !s->battery_requested) {
    s->battery_requested = true;
    s->battery_requested_us = now_us;
  }
}
bool SensorTakeBattery(Sensor* s, uint16_t* out) {
  if (!s || !out || !s->battery_fresh) {
    return false;
  }
  *out = s->battery_code;
  s->battery_fresh = false;
  return true;
}
