#include "load_probe.h"

#include <stdatomic.h>

volatile LoadProbeControl gLoadProbeControl;
volatile LoadProbeRun gLoadProbeRun;
volatile LoadProbeFoc gLoadProbeFoc[2];
volatile LoadProbeBackground gLoadProbeBackground;
volatile LoadProbeBoard gLoadProbeBoard;
uint32_t gLoadProbeReleaseCycles;
_Atomic uint32_t gLoadProbeIrqCycles;
uint32_t LoadProbeReleaseDelay(uint32_t timer, uint32_t release_tick,
                               uint32_t cycles_per_tick) {
  return timer - release_tick * cycles_per_tick;
}
void LoadProbeControlEnd(uint32_t wall, uint32_t own, uint32_t release_start,
                         uint32_t gap, bool have_gap, bool late) {
  LoadProbeBegin(&gLoadProbeControl.sequence);
  ++gLoadProbeControl.steps;
  LoadProbeMax(&gLoadProbeControl.wall_max, wall);
  LoadProbeMax(&gLoadProbeControl.own_max, own);
  LoadProbeMax(&gLoadProbeControl.release_end_max, release_start + wall);
  LoadProbeMax(&gLoadProbeControl.release_start_max, release_start);
  if (have_gap) {
    LoadProbeMax(&gLoadProbeControl.gap_max, gap);
  }
  gLoadProbeControl.gaps_late += late ? 1U : 0U;
  LoadProbeEnd(&gLoadProbeControl.sequence);
}
void LoadProbePublished(uint32_t release_elapsed, bool accepted) {
  LoadProbeBegin(&gLoadProbeControl.sequence);
  if (accepted) {
    ++gLoadProbeControl.publications;
    LoadProbeMax(&gLoadProbeControl.release_publish_max, release_elapsed);
  } else {
    ++gLoadProbeControl.publish_refused;
  }
  LoadProbeEnd(&gLoadProbeControl.sequence);
}
