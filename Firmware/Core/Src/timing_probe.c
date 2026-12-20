#include "timing_probe.h"

#include <stddef.h>

volatile TimingProbe gTimingProbe;

void TimingWindowBegin(void) {
  gTimingProbe.open = 0U;
  gTimingProbe.generation = gTimingProbe.generation + 1U;
  gTimingProbe.open = 1U;
}

void TimingWindowEnd(void) { gTimingProbe.open = 0U; }

void TimingRead(bool window, TimingCounts* output, uint32_t* generation) {
  const uint32_t current = gTimingProbe.generation;
  if (generation != NULL) {
    *generation = current;
  }
  if (!window) {
    *output = gTimingProbe.boot;
    return;
  }
  // A writer that has not written in this window still holds the last one.
  // Its first write may clear the block between the copy and the check, so a
  // block is kept only if it was this window's both before and after the copy
  // (and the window did not change meanwhile).
  uint32_t before[kTimingWriters];
  for (unsigned i = 0; i < kTimingWriters; ++i) {
    before[i] = gTimingProbe.seen[i];
  }
  *output = gTimingProbe.window;
  const uint32_t after_generation = gTimingProbe.generation;
  bool kept[kTimingWriters];
  for (unsigned i = 0; i < kTimingWriters; ++i) {
    kept[i] = after_generation == current &&
              TimingBlockKept(before[i], gTimingProbe.seen[i], current);
  }
  if (!kept[kTimingWriterImu]) {
    output->imu = (TimingImuCounts){0};
  }
  if (!kept[kTimingWriterSensor]) {
    output->sensor = (TimingSensorCounts){0};
  }
  if (!kept[kTimingWriterControl]) {
    output->control = (TimingControlCounts){0};
  }
  if (!kept[kTimingWriterDoctor]) {
    output->doctor = (TimingDoctorCounts){0};
  }
}

bool TimingBlockKept(uint32_t seen_before, uint32_t seen_after,
                     uint32_t current) {
  return seen_before == current && seen_after == current;
}

// The writer's window block, cleared on its first write in a new window;
// NULL while no window is open (the boot copy still counts).
static volatile uint32_t* Window(unsigned writer, volatile void* block,
                                 size_t size) {
  if (gTimingProbe.open == 0U) {
    return NULL;
  }
  volatile uint32_t* words = (volatile uint32_t*)block;
  const uint32_t generation = gTimingProbe.generation;
  if (gTimingProbe.seen[writer] != generation) {
    for (size_t i = 0; i < size / sizeof(uint32_t); ++i) {
      words[i] = 0U;
    }
    gTimingProbe.seen[writer] = generation;
  }
  return words;
}

static void Max(volatile uint32_t* maximum, uint32_t value) {
  if (value > *maximum) {
    *maximum = value;
  }
}

static unsigned Bin(uint32_t value, uint32_t edge0, uint32_t edge1,
                    uint32_t edge2) {
  return value <= edge0 ? 0U : value <= edge1 ? 1U : value <= edge2 ? 2U : 3U;
}

static void ImuNotReadyIn(volatile TimingImuCounts* c, uint32_t run) {
  if (run == 2U) {
    ++c->not_ready_twice;
  } else if (run == 3U) {
    ++c->not_ready_thrice;
  }
}

void TimingImuNotReady(uint32_t run) {
  volatile TimingImuCounts* w = (volatile TimingImuCounts*)Window(
      kTimingWriterImu, &gTimingProbe.window.imu, sizeof(TimingImuCounts));
  ImuNotReadyIn(&gTimingProbe.boot.imu, run);
  if (w != NULL) {
    ImuNotReadyIn(w, run);
  }
}

static void ImuGapIn(volatile TimingImuCounts* c, uint32_t gap_us) {
  ++c->gap[Bin(gap_us, kTimingImuGapEdge0Us, kTimingImuGapEdge1Us,
               kTimingImuGapEdge2Us)];
  Max(&c->gap_max_us, gap_us);
}

void TimingImuGap(uint32_t gap_us) {
  volatile TimingImuCounts* w = (volatile TimingImuCounts*)Window(
      kTimingWriterImu, &gTimingProbe.window.imu, sizeof(TimingImuCounts));
  ImuGapIn(&gTimingProbe.boot.imu, gap_us);
  if (w != NULL) {
    ImuGapIn(w, gap_us);
  }
}

static void WakeIn(volatile TimingSensorCounts* c, uint32_t delay_us) {
  ++c->wakes;
  Max(&c->wake_max_us, delay_us);
  if (delay_us > kTimingWakeLateUs) {
    ++c->wake_late;
  }
}

uint32_t TimingWakeDelayUs(uint32_t started_cycles, uint32_t stamp_cycles,
                           uint32_t cycles_per_us) {
  const uint32_t delay = started_cycles - stamp_cycles;
  if ((int32_t)delay < 0 || cycles_per_us == 0U) {
    return 0U;  // Stamped after the start: no wait before this pass.
  }
  return delay / cycles_per_us;
}

void TimingSensorWake(uint32_t delay_us) {
  volatile TimingSensorCounts* w = (volatile TimingSensorCounts*)Window(
      kTimingWriterSensor, &gTimingProbe.window.sensor,
      sizeof(TimingSensorCounts));
  WakeIn(&gTimingProbe.boot.sensor, delay_us);
  if (w != NULL) {
    WakeIn(w, delay_us);
  }
}

static void HoldIn(volatile TimingSensorCounts* c, uint32_t hold_us) {
  ++c->spi3_locks;
  Max(&c->spi3_hold_max_us, hold_us);
}

void TimingSpi3Hold(uint32_t hold_us) {
  volatile TimingSensorCounts* w = (volatile TimingSensorCounts*)Window(
      kTimingWriterSensor, &gTimingProbe.window.sensor,
      sizeof(TimingSensorCounts));
  HoldIn(&gTimingProbe.boot.sensor, hold_us);
  if (w != NULL) {
    HoldIn(w, hold_us);
  }
}

static void AgesIn(volatile TimingControlCounts* c, bool imu_ready,
                   uint32_t imu_age_us, uint32_t wheel_age_us) {
  if (imu_ready) {
    ++c->periods;
    ++c->imu_age[Bin(imu_age_us, kTimingImuAgeEdge0Us, kTimingImuAgeEdge1Us,
                     kTimingImuAgeEdge2Us)];
    Max(&c->imu_age_max_us, imu_age_us);
  }
  Max(&c->wheel_age_max_us, wheel_age_us);
}

void TimingControlAges(bool imu_ready, uint32_t imu_age_us,
                       uint32_t wheel_age_us) {
  volatile TimingControlCounts* w = (volatile TimingControlCounts*)Window(
      kTimingWriterControl, &gTimingProbe.window.control,
      sizeof(TimingControlCounts));
  AgesIn(&gTimingProbe.boot.control, imu_ready, imu_age_us, wheel_age_us);
  if (w != NULL) {
    AgesIn(w, imu_ready, imu_age_us, wheel_age_us);
  }
}

static void BatteryIn(volatile TimingDoctorCounts* c, uint32_t age_us) {
  ++c->battery_judged;
  Max(&c->battery_age_max_us, age_us);
}

void TimingDoctorBattery(uint32_t age_us) {
  volatile TimingDoctorCounts* w = (volatile TimingDoctorCounts*)Window(
      kTimingWriterDoctor, &gTimingProbe.window.doctor,
      sizeof(TimingDoctorCounts));
  BatteryIn(&gTimingProbe.boot.doctor, age_us);
  if (w != NULL) {
    BatteryIn(w, age_us);
  }
}
