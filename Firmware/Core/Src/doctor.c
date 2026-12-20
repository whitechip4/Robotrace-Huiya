#include "doctor.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

void DoctorInit(Doctor* doctor, const DoctorConfig* config) {
  if (doctor == NULL || config == NULL) {
    return;
  }
  memset(doctor, 0, sizeof(*doctor));
  doctor->config = *config;
}

uint32_t DoctorOpticalAge(DoctorOpticalClock* clock, bool enabled,
                          uint32_t demands, uint32_t completed,
                          uint32_t now_ms) {
  if (clock == NULL) {
    return 0U;
  }
  if (!enabled || !clock->enabled || demands != clock->demands ||
      completed != clock->completed) {
    clock->since_ms = now_ms;
  }
  clock->enabled = enabled;
  clock->demands = demands;
  clock->completed = completed;
  return enabled ? now_ms - clock->since_ms : 0U;
}

static void UpdateItem(Doctor* d, DoctorItem item, bool healthy, uint32_t now) {
  DoctorItemStatus* out = &d->status.item[item];
  const uint32_t bit = 1U << (unsigned)item;
  if (healthy) {
    d->armed[item] = true;
    if (d->failing[item]) {
      d->failing[item] = false;
      d->fatal[item] = false;
      d->status.failing_mask &= ~bit;
      ++out->recoveries;
    }
    return;
  }
  if (!d->armed[item]) {
    // Still starting up, unless that alone outlasts the recovery time.
    if (now - d->start_ms >= d->config.fatal_after_ms &&
        (d->status.fatal_mask & bit) == 0U) {
      d->status.fatal_mask |= bit;
      ++out->would_fatal;
    }
    return;
  }
  if (!d->failing[item]) {
    d->failing[item] = true;
    d->since_ms[item] = now;
    d->status.failing_mask |= bit;
    ++out->fail_events;
  }
  const uint32_t duration = now - d->since_ms[item];
  if (duration > out->fail_ms_max) {
    out->fail_ms_max = duration;
  }
  if (!d->fatal[item] && duration >= d->config.fatal_after_ms) {
    d->fatal[item] = true;
    d->status.fatal_mask |= bit;
    ++out->would_fatal;
  }
}

static void EndRun(Doctor* d, DoctorStopClass stop_class) {
  ++d->status.runs;
  if (d->abort_this_run) {
    ++d->status.would_abort;
  }
  switch (stop_class) {
    case kDoctorStopFoc:
      ++d->status.foc_stops;
      break;
    case kDoctorStopSupervised:
      if (d->abort_this_run) {
        ++d->status.agree;
      } else if (d->failing_this_run) {
        ++d->status.policy_differs;
      } else {
        ++d->status.existing_only;
      }
      break;
    case kDoctorStopNormal:
    case kDoctorStopOther:
    default:
      if (d->abort_this_run) {
        ++d->status.doctor_only;
      }
      break;
  }
  d->abort_this_run = false;
  d->failing_this_run = false;
}

void DoctorStep(Doctor* d, const DoctorInput* in) {
  if (d == NULL || in == NULL) {
    return;
  }
  ++d->status.steps;
  const DoctorConfig* c = &d->config;
  if (!d->started) {
    d->started = true;
    d->start_ms = in->now_ms;
  }
  // A pause is no failure: the clocks restart when the pause ends.
  if (in->acquisition_paused) {
    for (unsigned i = 0; i < (unsigned)kDoctorItemCount; ++i) {
      d->failing[i] = false;
      d->fatal[i] = false;
    }
    d->status.failing_mask = 0;
    d->start_ms = in->now_ms;
  } else {
    UpdateItem(d, kDoctorItemImu,
               in->imu_ready && in->imu_age_ms <= c->imu_max_age_ms, in->now_ms);
    UpdateItem(d, kDoctorItemOptical,
               !in->optical_enabled || in->optical_age_ms <= c->optical_max_age_ms,
               in->now_ms);
    UpdateItem(d, kDoctorItemOled, in->oled_ready, in->now_ms);
  }
  // The record's return expiry is latched by its owner: fatal at once, and a
  // pause does not clear it.
  if (in->record_fatal) {
    const uint32_t bit = 1U << (unsigned)kDoctorItemRecord;
    if ((d->status.fatal_mask & bit) == 0U) {
      ++d->status.item[kDoctorItemRecord].would_fatal;
    }
    d->armed[kDoctorItemRecord] = true;
    d->failing[kDoctorItemRecord] = true;
    d->fatal[kDoctorItemRecord] = true;
    d->status.failing_mask |= bit;
    d->status.fatal_mask |= bit;
  }
  // The status of a stop can arrive together with the failure that caused it,
  // so the step that sees driving fall still counts as part of the run.
  const bool run_window = in->driving || d->was_driving;
  // The short limit and the range apply to runs with fast battery sampling. In
  // the others the battery is sampled slowly and the motor service judges it.
  const bool battery_fresh =
      in->battery_valid &&
      in->battery_age_ms <
          (in->battery_judged ? c->battery_max_age_ms : c->battery_idle_age_ms);
  const bool battery_in_range =
      in->battery_v >= c->min_bus_v && in->battery_v <= c->max_bus_v;
  // A driving floor run does not judge the range, but a
  // reading that is not a positive, finite voltage is a broken one.
  const bool battery_reading = isfinite(in->battery_v) && in->battery_v > 0.0f;
  const bool battery_healthy =
      battery_fresh && (!in->battery_judged ||
                        (in->floor_run && battery_reading) || battery_in_range);
  if (!in->acquisition_paused) {
    UpdateItem(d, kDoctorItemBattery, battery_healthy, in->now_ms);
  }
  if (run_window) {
    // Battery limits have no recovery time: they mirror the existing stop.
    // Sensors would recover for up to fatal_after_ms instead of stopping.
    if (d->armed[kDoctorItemBattery] && !battery_healthy) {
      d->abort_this_run = true;
    }
    for (unsigned i = 0; i < (unsigned)kDoctorItemCount; ++i) {
      if (d->fatal[i]) {
        d->abort_this_run = true;
      }
      if (d->failing[i]) {
        d->failing_this_run = true;
      }
    }
  }
  d->verdict = kDoctorVerdictNone;
  if (in->run_active) {
    if (in->run_elapsed_us >= in->run_limit_us) {
      d->verdict = kDoctorVerdictRunTime;
    } else if (in->ground_stale) {
      d->verdict = kDoctorVerdictGround;
    } else if (in->battery_judged) {
      // a floor run that drives carries the
      // motor side's last good reading at any age.
      const bool trusted = in->run_battery_valid &&
                           (in->floor_run || in->run_battery_age_us / 1000U <
                                                 c->battery_max_age_ms) &&
                           isfinite(in->run_battery_v);
      // A floor run drives on outside the range:
      // only an untrusted reading, or one that is not a positive voltage,
      // stops it.
      if (!trusted) {
        d->verdict = kDoctorVerdictBattery;
      } else if (in->floor_run) {
        // Recorded in the run trace (bus_min_v, bus_max_v).: a reading
        // read but not a positive finite voltage, carried over by the motor
        // side, stops the run too (by braking, doctor_board.c).
        if (in->run_battery_invalid || !(in->run_battery_v > 0.0f)) {
          d->verdict = kDoctorVerdictBattery;
        }
      } else if (!(in->run_battery_v <= c->max_bus_v)) {
        d->verdict = kDoctorVerdictBattery;
      } else if (in->run_battery_v < c->min_bus_v) {
        d->verdict = kDoctorVerdictBatteryLow;
      }
    }
  }
  ++d->status.verdicts[d->verdict];
  // The run's end compares the stop with this.
  if (run_window && (d->verdict == kDoctorVerdictBattery ||
                     d->verdict == kDoctorVerdictBatteryLow)) {
    d->abort_this_run = true;
  }
  const bool stopped = in->stop_class != kDoctorStopNormal;
  if (!in->driving && d->was_driving) {
    EndRun(d, in->stop_class);
  } else if (!run_window && stopped && !d->stop_seen) {
    // Too short to be seen, or stopped before its run phase.
    ++d->status.unobserved_stops;
  }
  d->stop_seen = stopped;
  d->was_driving = in->driving;
}
