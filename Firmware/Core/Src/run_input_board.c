#include "run_input_board.h"

#include <math.h>
#include <stddef.h>

static uint64_t MinU64(uint64_t a, uint64_t b) { return a < b ? a : b; }
static float ClampWeight(float w) { return w > 1.f ? 1.f : w < 0.f ? 0.f : w; }
// The time [from, to) under one sample (have: a usable one, received at
// received_us): first down for the part before it turns kRunInputImuStaleUs
// old, then up for the rest (rise: false gives no up).
static float ApplyWeight(float w, uint64_t from, uint64_t to, bool have,
                         uint64_t received_us, bool rise) {
  if (to <= from) {
    return w;
  }
  const uint64_t stale_us = received_us + (uint64_t)kRunInputImuStaleUs;
  const uint64_t down =
      have && from < stale_us ? MinU64(to, stale_us) - from : 0U;
  const uint64_t up = rise ? to - from - down : 0U;
  w = ClampWeight(w - (float)down / (float)kRunInputImuWeightRampUs);
  return ClampWeight(w + (float)up / (float)kRunInputImuWeightRampUs);
}
float RunInputImuWeightStep(RunInputImuHandover* state, uint64_t now_us,
                            uint64_t age_us) {
  const bool have = age_us != UINT64_MAX;
  const uint64_t received_us = now_us > age_us ? now_us - age_us : 0U;
  float w = state->weight;
  if (state->weight_us != 0U && now_us > state->weight_us) {
    const uint64_t from = state->weight_us;
    // the earlier sample until this one's
    // receipt, then this one, each down then up in time order. An earlier
    // sample still younger than 5 ms at the last step and replaced by now
    // does not raise w: no step saw it stale.
    const uint64_t cut = have && received_us > from ? received_us : from;
    const bool was_stale =
        !state->have_sample || from - MinU64(from, state->received_us) >=
                                   (uint64_t)kRunInputImuStaleUs;
    w = ApplyWeight(w, from, cut, state->have_sample, state->received_us,
                    was_stale);
    w = ApplyWeight(w, cut, now_us, have, received_us, true);
  }
  state->weight_us = now_us;
  state->have_sample = have;
  state->received_us = received_us;
  state->weight = w;
  return w;
}
float RunInputImuYaw(float weight, float gyro_rad_s, float wheel_yaw_rad_s) {
  return weight > 0.f && isfinite(wheel_yaw_rad_s)
             ? (1.f - weight) * gyro_rad_s + weight * wheel_yaw_rad_s
             : gyro_rad_s;
}
uint64_t RunInputImuShownTime(RunInputImuHandover* state, uint64_t now_us,
                              uint64_t shown_us, uint32_t generation,
                              bool same_time_moves, bool* moved) {
  *moved = false;
  if (state->last_gyro_us != 0U &&
      (shown_us < state->last_gyro_us ||
       (shown_us == state->last_gyro_us && same_time_moves &&
        generation != state->last_generation))) {
    shown_us = state->last_gyro_us + 1U;
    *moved = true;
  }
  if (shown_us > now_us) {
    shown_us = now_us;
  }
  state->last_gyro_us = shown_us;
  state->last_generation = generation;
  return shown_us;
}

// The optics session of the run that reads the pairs; 0 none. One word: the
// sensor task reads it whole.
static volatile uint32_t optics_session;
static uint32_t optics_sessions;  // Background task only.
uint32_t RunInputOpticsBegin(void) {
  if (++optics_sessions == 0U) {
    optics_sessions = 1U;
  }
  optics_session = optics_sessions;
  return optics_sessions;
}
void RunInputOpticsEnd(uint32_t session) {
  // The owner ends its run from the control task, which the background task
  // cannot preempt between the compare and the store.
  if (session != 0U && optics_session == session) {
    optics_session = 0U;
  }
}
uint32_t RunInputOpticsSession(void) { return optics_session; }
bool RunInputFastOptics(void) { return optics_session != 0U; }

static volatile uint32_t imu_sequence;
static volatile RunInputImu imu_sample;
void RunInputImuPublish(const RunInputImu* sample) {
  if (sample == NULL) {
    return;
  }
  ++imu_sequence;
  imu_sample.generation = sample->generation;
  imu_sample.stamp_cycles = sample->stamp_cycles;
  imu_sample.gyro_cycles = sample->gyro_cycles;
  imu_sample.accel_generation = sample->accel_generation;
  imu_sample.accel_cycles = sample->accel_cycles;
  for (unsigned i = 0; i < 3U; ++i) {
    imu_sample.gyro_rad_s[i] = sample->gyro_rad_s[i];
    imu_sample.accel_m_s2[i] = sample->accel_m_s2[i];
    imu_sample.stationary_gravity_m_s2[i] = sample->stationary_gravity_m_s2[i];
  }
  imu_sample.ready = sample->ready;
  imu_sample.accel_valid = sample->accel_valid;
  imu_sample.no_sample = sample->no_sample;
  ++imu_sequence;
}
bool RunInputCaptureCycles(uint32_t now_cycles, uint64_t now_us, uint64_t at_us,
                           uint32_t cycles_per_us, uint32_t* cycles) {
  if (cycles == NULL || cycles_per_us == 0U || at_us > now_us ||
      now_us - at_us > kRunInputCaptureMaxAgeUs) {
    return false;
  }
  *cycles = now_cycles - (uint32_t)(now_us - at_us) * cycles_per_us;
  return true;
}
bool RunInputImuRead(RunInputImu* sample) {
  // Single core: the higher-priority reader cannot be interrupted by the
  // writer, so an even sequence means every field below belongs together.
  if (sample == NULL || (imu_sequence & 1U) != 0U) {
    return false;
  }
  sample->generation = imu_sample.generation;
  sample->stamp_cycles = imu_sample.stamp_cycles;
  sample->gyro_cycles = imu_sample.gyro_cycles;
  sample->accel_generation = imu_sample.accel_generation;
  sample->accel_cycles = imu_sample.accel_cycles;
  for (unsigned i = 0; i < 3U; ++i) {
    sample->gyro_rad_s[i] = imu_sample.gyro_rad_s[i];
    sample->accel_m_s2[i] = imu_sample.accel_m_s2[i];
    sample->stationary_gravity_m_s2[i] = imu_sample.stationary_gravity_m_s2[i];
  }
  sample->ready = imu_sample.ready;
  sample->accel_valid = imu_sample.accel_valid;
  sample->no_sample = imu_sample.no_sample;
  return true;
}

RunInputMotorSensors RunInputMotorSensorsClassify(bool optics_ok,
                                                  bool imu_stall_ok,
                                                  const DeviceSnapshot* device,
                                                  uint64_t now_us) {
  if (!optics_ok || device == NULL || device->imu.gyro.generation == 0U) {
    return kRunInputMotorLost;
  }
  if (device->imu_status == kLsm6dsv16xReady &&
      device->imu_fault == kLsm6dsv16xNoFault) {
    const uint64_t received_us = device->imu.gyro.received_us;
    return now_us >= received_us &&
                   now_us - received_us < (uint64_t)kRunInputImuStaleUs
               ? kRunInputMotorReady
               : kRunInputMotorImuStale;
  }
  return device->imu_no_sample_only || (imu_stall_ok && device->imu_stalled)
             ? kRunInputMotorImuStale
             : kRunInputMotorLost;
}

void RunInputImuPrepare(const DeviceSnapshot* device,
                        const GyroCal* calibration, uint32_t now_cycles,
                        uint64_t now_us, uint32_t cycles_per_us,
                        RunInputImu* sample) {
  if (device == NULL || sample == NULL) {
    return;
  }
  *sample = (RunInputImu){.generation = device->imu.gyro.generation,
                          .stamp_cycles = now_cycles,
                          .accel_generation = device->imu.accel.generation};
  const bool captured =
      RunInputCaptureCycles(now_cycles, now_us, device->imu.gyro.received_us,
                            cycles_per_us, &sample->gyro_cycles);
  sample->ready =
      device->imu_status == kLsm6dsv16xReady &&
      device->imu_fault == kLsm6dsv16xNoFault &&
      device->calibration == kGyroCalReady && sample->generation != 0U &&
      captured &&
      GyroCalCorrect(calibration, device->imu.gyro.value, sample->gyro_rad_s);
  // As the classifier's ImuStale: samples stopped (faulted or restarting on
  // SampleTimeout only), or a healthy driver whose receipt is too old to stamp
  // (a restart back to Ready with no new sample yet).
  const bool healthy = device->imu_status == kLsm6dsv16xReady &&
                       device->imu_fault == kLsm6dsv16xNoFault;
  sample->no_sample = !sample->ready &&
                      (device->imu_no_sample_only || (healthy && !captured)) &&
                      device->calibration == kGyroCalReady &&
                      sample->generation != 0U;
  sample->accel_valid =
      device->imu.accel.valid &&
      RunInputCaptureCycles(now_cycles, now_us, device->imu.accel.received_us,
                            cycles_per_us, &sample->accel_cycles);
  for (unsigned i = 0; i < 3U; ++i) {
    sample->accel_m_s2[i] = device->imu.accel.value[i];
    if (sample->ready) {
      sample->stationary_gravity_m_s2[i] = calibration->accel_mean_m_s2[i];
    }
  }
}

static volatile uint32_t stats_request, stats_start_cycles, stats_sequence;
static uint32_t stats_requests;  // Control task only.
static volatile RunInputImuStats stats_sample;
uint32_t RunInputImuStatsBegin(uint32_t start_cycles) {
  if (++stats_requests == 0U) {
    stats_requests = 1U;
  }
  // The start before the number: a reader that sees the number again after
  // reading the start has the start of that number.
  stats_start_cycles = start_cycles;
  stats_request = stats_requests;
  return stats_requests;
}
static bool SameCounters(const RunInputImuCounters* a,
                         const RunInputImuCounters* b) {
  return a->floating_reads == b->floating_reads &&
         a->dropped_reads == b->dropped_reads &&
         a->imu_restarts == b->imu_restarts &&
         a->wake_wait_timeouts == b->wake_wait_timeouts;
}
static void CopyCounters(volatile RunInputImuCounters* to,
                         const RunInputImuCounters* from) {
  to->floating_reads = from->floating_reads;
  to->dropped_reads = from->dropped_reads;
  to->imu_restarts = from->imu_restarts;
  to->wake_wait_timeouts = from->wake_wait_timeouts;
}
static void ReadCounters(RunInputImuCounters* to,
                         const volatile RunInputImuCounters* from) {
  to->floating_reads = from->floating_reads;
  to->dropped_reads = from->dropped_reads;
  to->imu_restarts = from->imu_restarts;
  to->wake_wait_timeouts = from->wake_wait_timeouts;
}
static void Widen(uint32_t* max_us, uint64_t gap_us) {
  if (gap_us > *max_us) {
    *max_us = gap_us > UINT32_MAX ? UINT32_MAX : (uint32_t)gap_us;
  }
}
void RunInputImuStatsUpdate(uint32_t generation, uint64_t received_us,
                            uint64_t now_us, uint32_t now_cycles,
                            uint32_t cycles_per_us,
                            const RunInputImuCounters* counters) {
  // Sensor task state: the window it serves and its start on this clock, the
  // last receipt it saw, and the counters of its previous service.
  static uint32_t window, max_us, last_generation;
  static uint64_t last_us, start_us;
  static bool have_last, have_previous, baseline_valid;
  static RunInputImuCounters previous, baseline;
  if (counters == NULL || cycles_per_us == 0U) {
    return;
  }
  uint32_t request, start_cycles;
  do {  // The control task may open a window between the two reads.
    request = stats_request;
    start_cycles = stats_start_cycles;
  } while (request != stats_request);
  if (request != window) {
    window = request;
    max_us = 0U;
    // A start after this service's now (the window opened while it ran) is
    // ahead of now_us; within a step of it, so the 32-bit difference holds.
    const int32_t ahead = (int32_t)(start_cycles - now_cycles);
    const uint64_t shift_us =
        (ahead >= 0 ? (uint32_t)ahead : (uint32_t)(-(int64_t)ahead)) /
        cycles_per_us;
    start_us = ahead >= 0           ? now_us + shift_us
               : now_us >= shift_us ? now_us - shift_us
                                    : 0U;
    // The counters up to the start are those of the previous service only
    // if this one, which straddles the start, changed none of them.
    baseline_valid = have_previous && SameCounters(&previous, counters);
    baseline = *counters;
  }
  if (generation != 0U && generation != last_generation) {
    // A gap closed by a receipt before the start is not the run's; one that
    // straddles the start counts whole.
    if (have_last && received_us >= last_us && received_us >= start_us) {
      Widen(&max_us, received_us - last_us);
    }
    last_generation = generation;
    last_us = received_us;
    have_last = true;
  }
  if (have_last && now_us >= last_us && now_us >= start_us) {
    Widen(&max_us, now_us - last_us);  // The gap still open.
  }
  previous = *counters;
  have_previous = true;
  ++stats_sequence;
  stats_sample.window = window;
  stats_sample.max_interval_us = max_us;
  CopyCounters(&stats_sample.counters, counters);
  CopyCounters(&stats_sample.baseline, &baseline);
  stats_sample.baseline_valid = baseline_valid;
  ++stats_sequence;
}
bool RunInputImuStatsRead(RunInputImuStats* stats) {
  // Single core, as RunInputImuRead: an even sequence is a whole sample.
  if (stats == NULL || stats_sequence == 0U || (stats_sequence & 1U) != 0U) {
    return false;
  }
  stats->window = stats_sample.window;
  stats->max_interval_us = stats_sample.max_interval_us;
  ReadCounters(&stats->counters, &stats_sample.counters);
  ReadCounters(&stats->baseline, &stats_sample.baseline);
  stats->baseline_valid = stats_sample.baseline_valid;
  return true;
}

static volatile uint32_t line_sequence, line_count, line_generation, line_stamp;
static volatile uint16_t line_off[kRunInputLineChannels],
    line_on[kRunInputLineChannels];
void RunInputLinePublish(uint32_t generation, const uint16_t* off,
                         const uint16_t* on, uint32_t stamp_cycles) {
  if (off == NULL || on == NULL) {
    return;
  }
  ++line_sequence;
  ++line_count;
  line_generation = generation;
  line_stamp = stamp_cycles;
  for (unsigned i = 0; i < kRunInputLineChannels; ++i) {
    line_off[i] = off[i];
    line_on[i] = on[i];
  }
  ++line_sequence;
}
void RunInputLineReset(void) {
  ++line_sequence;
  ++line_count;
  line_generation = 0U;
  ++line_sequence;
}
uint32_t RunInputLineCount(void) { return line_count; }
bool RunInputLineRead(RunInputLinePair* pair) {
  // As the IMU sample: an even sequence means a whole pair.
  if (pair == NULL || (line_sequence & 1U) != 0U) {
    return false;
  }
  pair->count = line_count;
  pair->generation = line_generation;
  pair->stamp_cycles = line_stamp;
  for (unsigned i = 0; i < kRunInputLineChannels; ++i) {
    pair->off[i] = line_off[i];
    pair->on[i] = line_on[i];
  }
  return true;
}
void RunInputLineHandoverStart(RunInputLineHandover* h, uint32_t now_cycles) {
  if (h != NULL) {
    *h = (RunInputLineHandover){
        .floor = line_count, .seen = line_count, .last_cycles = now_cycles};
  }
}
uint64_t RunInputClockNow(RunInputClock* c, uint32_t cycles,
                          uint32_t cycles_per_us) {
  if (c == NULL || cycles_per_us == 0U) {
    return 0U;
  }
  const uint32_t delta = cycles - c->cycles;
  c->cycles = cycles;
  c->us += delta / cycles_per_us;
  const uint32_t remainder = c->remainder + delta % cycles_per_us;
  c->us += remainder / cycles_per_us;
  c->remainder = remainder % cycles_per_us;
  return c->us;
}
uint64_t RunInputClockAgo(const RunInputClock* c, uint64_t age_cycles,
                          uint32_t cycles_per_us) {
  if (c == NULL || cycles_per_us == 0U) {
    return 0U;
  }
  if (age_cycles <= c->remainder) {
    return c->us;
  }
  return c->us -
         (age_cycles - c->remainder + cycles_per_us - 1U) / cycles_per_us;
}
static int32_t AgeUs(uint64_t age_cycles, uint32_t cycles_per_us) {
  const uint64_t us = age_cycles / cycles_per_us;
  return us > (uint64_t)INT32_MAX ? INT32_MAX : (int32_t)us;
}
void RunInputLineHandoverStep(RunInputLineHandover* h, uint32_t now_cycles,
                              uint32_t cycles_per_us) {
  if (h == NULL || cycles_per_us == 0U) {
    return;
  }
  // Steps come every millisecond: their gap does not wrap. A pair stamped in
  // the future (age -1) is never usable and does not age.
  if (h->held && h->age_us >= 0) {
    const uint32_t gap = now_cycles - h->last_cycles;
    h->age_cycles =
        gap > UINT64_MAX - h->age_cycles ? UINT64_MAX : h->age_cycles + gap;
    h->age_us = AgeUs(h->age_cycles, cycles_per_us);
  }
  h->last_cycles = now_cycles;
  RunInputLinePair read;
  if (!RunInputLineRead(&read) || read.count == h->seen ||
      (int32_t)(read.count - h->floor) <= 0) {
    return;  // A write in progress, nothing new, or older than the run.
  }
  h->seen = read.count;
  h->held = read.generation != 0U;
  if (h->held) {
    h->pair = read;
    const int32_t age_cycles = (int32_t)(now_cycles - read.stamp_cycles);
    h->age_cycles = age_cycles < 0 ? 0U : (uint64_t)age_cycles;
    h->age_us = age_cycles < 0 ? -1 : AgeUs(h->age_cycles, cycles_per_us);
  }
}
uint64_t RunInputLineHandoverCapturedUs(const RunInputLineHandover* h,
                                        const RunInputClock* c,
                                        uint32_t cycles_per_us) {
  if (h == NULL) {
    return 0U;
  }
  return RunInputClockAgo(c, h->age_cycles, cycles_per_us);
}

bool RunInputMarkerReflection(const LineCal* cal, bool black_line,
                              float on_threshold, const RunInputLinePair* pair,
                              RunInputMarkerHold* hold, float reflection[4]) {
  if (reflection == NULL) {
    return false;
  }
  // No value: the last ones taken, never a black reading.
  for (unsigned i = 0; i < 4U; ++i) {
    reflection[i] = hold != NULL ? hold->value[i] : 0.0f;
  }
  if (pair == NULL) {
    return false;
  }
  SensorPair raw = {.generation = pair->generation};
  for (unsigned i = 0; i < kRunInputLineChannels; ++i) {
    raw.off[i] = pair->off[i];
    raw.on[i] = pair->on[i];
  }
  float strength[4];
  if (!LineCalMarkerStrength(cal, &raw, black_line, on_threshold, strength)) {
    return false;
  }
  for (unsigned i = 0; i < 4U; ++i) {
    reflection[i] = strength[i];
    if (hold != NULL) {
      hold->value[i] = strength[i];
    }
  }
  return true;
}

void RunInputMotionReset(RunInputMotion* m) {
  if (m != NULL) {
    *m = (RunInputMotion){0};
  }
}
static unsigned Back(const RunInputMotion* m, unsigned n) {
  return (m->next + kRunInputMotionSteps - n) % kRunInputMotionSteps;
}
void RunInputMotionPush(RunInputMotion* m, uint64_t now_us, double distance_m,
                        float gyro_rad_s) {
  if (m == NULL) {
    return;
  }
  unsigned slot = m->next;
  if (m->count != 0U && m->step[Back(m, 1U)].us >= now_us) {
    slot = Back(m, 1U);  // The same step again.
  } else {
    m->next = (m->next + 1U) % kRunInputMotionSteps;
    m->count += m->count < kRunInputMotionSteps ? 1U : 0U;
  }
  m->step[slot].us = now_us;
  m->step[slot].distance_m = distance_m;
  m->step[slot].gyro_rad_s = gyro_rad_s;
}
bool RunInputMotionAt(const RunInputMotion* m, uint64_t captured_us,
                      double* distance_m, float* gyro_rad_s) {
  if (m == NULL || m->count == 0U || distance_m == NULL || gyro_rad_s == NULL) {
    return false;
  }
  const uint64_t newest_us = m->step[Back(m, 1U)].us;
  double distance = m->step[Back(m, 1U)].distance_m;
  float gyro = m->step[Back(m, 1U)].gyro_rad_s;
  for (unsigned n = 1; captured_us < newest_us && n <= m->count; ++n) {
    const unsigned at = Back(m, n);
    distance = m->step[at].distance_m;
    gyro = m->step[at].gyro_rad_s;
    if (m->step[at].us <= captured_us) {
      if (n > 1U && m->step[at].us < captured_us) {
        const unsigned later = (at + 1U) % kRunInputMotionSteps;
        const double f = (double)(captured_us - m->step[at].us) /
                         (double)(m->step[later].us - m->step[at].us);
        distance += f * (m->step[later].distance_m - distance);
        gyro += (float)f * (m->step[later].gyro_rad_s - gyro);
      }
      break;
    }
  }
  *distance_m = distance;
  *gyro_rad_s = gyro;
  return true;
}
