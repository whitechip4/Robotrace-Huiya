#include "uart_runtime.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "device_board.h"
#include "fast_code.h"
#include "firmware_id.h"
#include "load_probe.h"
#include "main.h"
#include "motor_board.h"
#include "param_envelope.h"
#include "param_flash_board.h"
#include "route_store_board.h"
#include "rtos_status.h"
#include "runtime_board.h"
#include "sensor_board.h"
#include "timing_probe.h"
#include "tuning.h"
#include "uart_board.h"
#include "uart_raw_storage.h"
#include "ui_board.h"
#include "watchdog_board.h"
#if HUIYA_RUNLOG_ENABLED
#include "run_log.h"
#endif
#if HUIYA_TUNING_ENABLED
#include "pwm_window.h"
#include "tune_board.h"
#else
#include "record_flash_board.h"
#include "run_board.h"
#endif
// Background owner only; no service object or text formatting in FOC ISR.
static ParamSnapshot boot_snapshot HUIYA_SLOW_BSS;
static volatile bool storage_changed;
void UartRuntimeStorageChanged(void) {
  storage_changed = true;
  __DMB();
}
static struct {
  UartRawStorage raw;  // First member: callback context is also this object.
  UartService service;
  ParamRegistry registry;
  UartReceiver receiver;
  ParamBoard* board;
  uint8_t input[kUartWireCapacity], output[kUartWireCapacity];
  MotorBenchConfig cached;
  uint64_t boot;
  uint32_t rng_started;
  unsigned rng_words;
  bool initialized, gate, flash, rng_enabled, rng_ready, failed, cached_ready;
} state HUIYA_SLOW_BSS;
static bool UiStopped(void) {
  const OperationState s = gUiBoardStatus.operation.state;
#if HUIYA_TUNING_ENABLED
  // Armed and running tuning states stay out: SET/SAVE/LOAD/READ are refused
  // there, and a pending start keeps the sensor owner's nonce check as well.
  if (s == kOperationTuningMenu || s == kOperationTuningResult) {
    return !gUiBoardStatus.fan_running;
  }
#endif
  return !gUiBoardStatus.fan_running &&
         (s == kOperationMenu || s == kOperationSettingsMenu ||
          s == kOperationRunResult);
}
static size_t ResetStatus(void* context, char* text, size_t capacity) {
  (void)context;
  WatchdogResetRecord record;
  uint32_t flags;
  const bool valid = WatchdogBoardPrevious(&record, &flags);
  const int n = snprintf(
      text, capacity, "OK STATUS RESET %lu %u %lu %lu %lu %lu %lu %lu %lu %lu",
      (unsigned long)flags, valid ? 1U : 0U, (unsigned long)record.expired,
      (unsigned long)record.cycles, (unsigned long)record.tick,
      (unsigned long)record.run_state, (unsigned long)record.tune_state,
      (unsigned long)record.ui_state, (unsigned long)record.reset_flags,
      (unsigned long)record.motor_mask);
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}
// Background IMU reads since power-on; the eighth field restarts
// with the stream. Order: periods, frames, new samples, not ready, skipped
// (SPI3 busy), overruns, failed reads, longest gap between new samples (us),
// gaps over kDeviceBoardImuLongGapUs; then, record only: failed
// starts, bus errors, timeouts, reads finished by the timer, STATUS gyro only,
// STATUS accel only, frames made new by a changed output, frames with a new
// gyro sample (each sample once: the ODR).
static size_t ImuStatus(void* context, char* text, size_t capacity) {
  (void)context;
  const DeviceBoardImuStreamStats s = gDeviceBoardImuStream;
  const int n = snprintf(
      text, capacity,
      "OK STATUS IMU %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu "
      "%lu %lu %lu",
      (unsigned long)s.ticks, (unsigned long)s.frames,
      (unsigned long)s.new_samples, (unsigned long)s.not_ready,
      (unsigned long)s.skipped_busy, (unsigned long)s.overruns,
      (unsigned long)s.errors, (unsigned long)s.max_gap_us,
      (unsigned long)s.long_gaps, (unsigned long)s.start_errors,
      (unsigned long)s.transfer_errors, (unsigned long)s.timeouts,
      (unsigned long)s.timer_finished, (unsigned long)s.status_gyro_only,
      (unsigned long)s.status_accel_only, (unsigned long)s.new_by_change,
      (unsigned long)s.new_gyro);
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}
// Current records of the last run, record
// only; its own line so STATUS TIMING RUN keeps its fields. Order: the run's
// FocRunKind, floor run (0/1), the Iq limit the run started with, then per wheel, left then right: run samples,
// elapsed (us), the largest |Iq|, phase |I| and |ia + ib + ic| (mA), samples
// with a phase above the former 1.2 A trip, samples with the Iq command
// clamped at motor.iq_limit and the longest such run, saturated samples, and
// the battery's lowest and highest reading in the run trace (mV).
static int32_t Milli(float value) {
  if (!(value > -2e6f && value < 2e6f)) {
    return value > 0 ? INT32_MAX : INT32_MIN;
  }
  return (int32_t)(value * 1000.0f + (value >= 0 ? .5f : -.5f));
}
static size_t CurrentStatus(void* context, char* text, size_t capacity) {
  (void)context;
  MotorBoardCurrentView v;
  MotorBoardCurrentRead(&v);
  int n = snprintf(text, capacity, "OK STATUS CURRENT %lu %u %ld",
                   (unsigned long)v.kind, v.floor_run ? 1U : 0U,
                   (long)Milli(v.iq_limit_a));
  if (n <= 0 || (size_t)n >= capacity) {
    return 0U;
  }
  size_t used = (size_t)n;
  for (unsigned i = 0; i < 2; ++i) {
    const FocRunStats* s = &v.stats[i];
    n = snprintf(
        text + used, capacity - used,
        " %lu %lu %ld %ld %ld %lu %lu %lu %lu %ld %ld",
        (unsigned long)v.frames[i], (unsigned long)v.elapsed_us[i],
        (long)Milli(s->iq_abs_max_a), (long)Milli(s->phase_abs_max_a),
        (long)Milli(s->sum_abs_max_a), (unsigned long)s->over_record_samples,
        (unsigned long)s->clamp_samples, (unsigned long)s->clamp_run_max,
        (unsigned long)s->saturated_samples, (long)Milli(v.bus_min_v[i]),
        (long)Milli(v.bus_max_v[i]));
    if (n <= 0 || (size_t)n >= capacity - used) {
      return 0U;
    }
    used += (size_t)n;
  }
  // after both wheels so older readers keep their
  // fields: per wheel, left then right, the samples carried over a count
  // jump, a three-phase sum and a speed millisecond, and the conversions
  // dropped outside their window.
  for (unsigned i = 0; i < 2; ++i) {
    const FocRunStats* s = &v.stats[i];
    n = snprintf(text + used, capacity - used, " %lu %lu %lu %lu",
                 (unsigned long)s->count_jumps_held,
                 (unsigned long)s->sums_held, (unsigned long)s->speeds_held,
                 (unsigned long)v.window_held[i]);
    if (n <= 0 || (size_t)n >= capacity - used) {
      return 0U;
    }
    used += (size_t)n;
  }
  return used;
}
// STATUS CURRENT TWOPHASE, its own command so STATUS CURRENT keeps
// the form older readers check by count: version 1, the last run's mode
// (0/1), then per wheel, left then right, the run samples with U, V and W
// computed and the longest run of computed ones. Record only.
static size_t CurrentTwoPhaseStatus(void* context, char* text,
                                    size_t capacity) {
  (void)context;
  MotorBoardCurrentView v;
  MotorBoardCurrentRead(&v);
  int n = snprintf(text, capacity, "OK STATUS CURRENT TWOPHASE 1 %u",
                   v.two_phase ? 1U : 0U);
  if (n <= 0 || (size_t)n >= capacity) {
    return 0U;
  }
  size_t used = (size_t)n;
  for (unsigned i = 0; i < 2; ++i) {
    const FocRunStats* s = &v.stats[i];
    n = snprintf(text + used, capacity - used, " %lu %lu %lu %lu",
                 (unsigned long)s->computed_samples[0],
                 (unsigned long)s->computed_samples[1],
                 (unsigned long)s->computed_samples[2],
                 (unsigned long)s->computed_run_max);
    if (n <= 0 || (size_t)n >= capacity - used) {
      return 0U;
    }
    used += (size_t)n;
  }
  return used;
}
// Timing counts, record only. which 0: since
// power-on, 1: the last run's window, 2: the existing load counters.
// 0 and 1 share the counts (timing_probe.h, in order): IMU not-ready runs of
// 2 and 3, new-sample gaps <=750/<=1250/<=1750/>1750 us and the largest;
// sensor wakes, the largest wake delay (us), wakes over 100 us, SPI3 locks
// and the longest hold (us); run periods with an IMU sample, its age at use
// <=600/<=1100/<=2000/>2000 us and the largest, the wheels' largest age (us);
// supervisor battery steps and the largest age (us).
// RUN starts with the window's generation and whether it is open, and the
// normal image (not the run-log one) adds the run's periods, late periods,
// longest period (us), longest control step (us), IMU read misses and the line
// pair's largest age, then the basic second run's plan:
// its state (RunBoardPlanState: 0 idle, 1 building, 2 ready, 3 in use,
// 4 no record, 5 values missing, 6 refused), the build time (us, the
// passes' wall time with preemption, the waits between passes not counted), the
// background passes it took (10 ms apart) and RoutePlanStep's work units. LOAD
// (DWT cycles, 280 per us): the sensor service's longest pass, long passes,
// missed wakes, wait timeouts, and in the normal image the load probe's control
// (steps, wall, own, release->start, release->publish, release->end, gap:
// maxima in cycles; late gaps, refused publications), the FOC per side
// (samples, age+exit max in cycles, late, aborted), the run step's longest
// total (cycles) and the interrupts' total cycles; then in every image the RTOS
// failures absorbed instead of stopping: control late,
// background late, sensor notify failures (TIM7, SPI3 and TIM12 summed), wait
// errors.
static size_t TimingStatus(void* context, unsigned which, char* text,
                           size_t capacity) {
  (void)context;
  if (which == 4U) {
    // the longest background pass of a Flash op
    // (us), the longest masked Bank 2 window (us), the longest save Begin
    // (us), the whole last save, load and startup check (ms); then the last
    // save apart from any check after it (count, RouteStoreReason, the
    // record id it was for) and the last load (count, reason). All 0 in the
    // tuning and run-log images, which keep no first-run record in Flash.
    struct {
      uint32_t pass_max_us, masked_max_us, begin_max_us, save_ms, load_ms,
          inspect_ms;
    } t = {0};
    struct {
      uint32_t save_ended, save_record_id, load_ended;
      unsigned save_reason, load_reason;
      uint32_t firmware_id, calibration_id, ram_calibration_id;
    } flash = {0};
#if !HUIYA_TUNING_ENABLED && !HUIYA_RUNLOG_ENABLED
    const RecordFlashBoardStats stats = RecordFlashBoardReadStats();
    t.pass_max_us = stats.pass_max_us;
    t.masked_max_us = stats.masked_max_us;
    t.begin_max_us = stats.begin_max_us;
    t.save_ms = stats.save_ms;
    t.load_ms = stats.load_ms;
    t.inspect_ms = stats.inspect_ms;
    RunBoardRecordFlashView f;
    RunBoardRecordFlashRead(&f);
    flash.save_ended = f.flash.save_ended;
    flash.save_reason = (unsigned)f.flash.save_reason;
    flash.save_record_id = f.flash.save_record_id;
    flash.load_ended = f.flash.load_ended;
    flash.load_reason = (unsigned)f.flash.load_reason;
    if (f.flash.content == kRecordFlashValid) {
      flash.firmware_id = f.flash.summary.firmware_id;
      flash.calibration_id = f.flash.summary.line.calibration_id;
    }
    flash.ram_calibration_id = f.ram_calibration_id;
#endif
    // Run-log IO, every image: the UART catalog's failed
    // Flash scans (count, object 1/2, offset of the last), then the Flash
    // driver's failures, its last status (hex), the stale read errors cleared
    // and their last status (hex). Then the identities: this image's firmware id, the Flash record's
    // firmware id and line calibration id, the RAM record's calibration id.
    const ParamFlashBoardStatus p = gParamFlashBoardStatus;
    const int size = snprintf(
        text, capacity,
        "OK STATUS TIMING FLASH %lu %lu %lu %lu %lu %lu %lu %u %08lX %lu %u"
        " %lu %lu %lu %lu %08lX %lu %08lX %08lX %08lX %08lX %08lX",
        (unsigned long)t.pass_max_us, (unsigned long)t.masked_max_us,
        (unsigned long)t.begin_max_us, (unsigned long)t.save_ms,
        (unsigned long)t.load_ms, (unsigned long)t.inspect_ms,
        (unsigned long)flash.save_ended, flash.save_reason,
        (unsigned long)flash.save_record_id, (unsigned long)flash.load_ended,
        flash.load_reason, (unsigned long)state.raw.prepare_failures,
        (unsigned long)state.raw.failed_object,
        (unsigned long)state.raw.failed_offset, (unsigned long)p.failures,
        (unsigned long)p.last_status, (unsigned long)p.stale_read_clears,
        (unsigned long)p.stale_read_status, (unsigned long)kFirmwareId,
        (unsigned long)flash.firmware_id, (unsigned long)flash.calibration_id,
        (unsigned long)flash.ram_calibration_id);
    return size > 0 && (size_t)size < capacity ? (size_t)size : 0U;
  }
  if (which == 3U) {
    SensorBoardFirstSpiError first = {0};
    if (gSensorBoardFaults.first_spi_error.valid) {
      __DMB();
      first = gSensorBoardFaults.first_spi_error;
    }
    const int size =
        snprintf(text, capacity,
                 "OK STATUS TIMING OPTICS %lu %lu %lu %lu %lu %lu %lu %lu",
                 (unsigned long)gRuntimeBoardLed.cut,
                 (unsigned long)gSensorBoardFaults.recoveries,
                 (unsigned long)gSensorBoardFaults.recovery_failures,
                 (unsigned long)first.valid, (unsigned long)first.spi_sr,
                 (unsigned long)first.dma_lisr, (unsigned long)first.time_us,
                 (unsigned long)first.previous_stop_flags);
    return size > 0 && (size_t)size < capacity ? (size_t)size : 0U;
  }
  int n = -1;
  if (which <= 1U) {
    TimingCounts c;
    uint32_t generation = 0U;
    TimingRead(which == 1U, &c, &generation);
    n = which == 1U ? snprintf(text, capacity, "OK STATUS TIMING RUN %lu %lu",
                               (unsigned long)generation,
                               (unsigned long)gTimingProbe.open)
                    : snprintf(text, capacity, "OK STATUS TIMING BOOT");
    if (n <= 0 || (size_t)n >= capacity) {
      return 0U;
    }
    size_t used = (size_t)n;
    n = snprintf(
        text + used, capacity - used,
        " %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu"
        " %lu %lu %lu %lu %lu",
        (unsigned long)c.imu.not_ready_twice,
        (unsigned long)c.imu.not_ready_thrice, (unsigned long)c.imu.gap[0],
        (unsigned long)c.imu.gap[1], (unsigned long)c.imu.gap[2],
        (unsigned long)c.imu.gap[3], (unsigned long)c.imu.gap_max_us,
        (unsigned long)c.sensor.wakes, (unsigned long)c.sensor.wake_max_us,
        (unsigned long)c.sensor.wake_late, (unsigned long)c.sensor.spi3_locks,
        (unsigned long)c.sensor.spi3_hold_max_us,
        (unsigned long)c.control.periods, (unsigned long)c.control.imu_age[0],
        (unsigned long)c.control.imu_age[1],
        (unsigned long)c.control.imu_age[2],
        (unsigned long)c.control.imu_age[3],
        (unsigned long)c.control.imu_age_max_us,
        (unsigned long)c.control.wheel_age_max_us,
        (unsigned long)c.doctor.battery_judged,
        (unsigned long)c.doctor.battery_age_max_us);
    if (n <= 0 || (size_t)n >= capacity - used) {
      return 0U;
    }
    used += (size_t)n;
#if !HUIYA_TUNING_ENABLED  // The run log image too.
    if (which == 1U) {
      RunBoardView v;
      RunBoardRead(&v);
      n = snprintf(
          text + used, capacity - used,
          " %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu", (unsigned long)v.periods,
          (unsigned long)v.late_periods, (unsigned long)v.period_max_us,
          (unsigned long)v.control_max_us, (unsigned long)v.imu_read_misses,
          (unsigned long)v.pair_age_max_us,
          // appended: dropped pairs, held periods, then
          // 's weighted periods and largest weight (n/1000).
          (unsigned long)v.line_dropped_frames,
          (unsigned long)v.velocity_held_steps,
          (unsigned long)v.imu_weight_periods,
          (unsigned long)v.imu_weight_max_permille);
      if (n <= 0 || (size_t)n >= capacity - used) {
        return 0U;
      }
      used += (size_t)n;
      // appended for: the basic second run's plan (state,
      // build CPU time, background passes of 10 ms, work units).
      RunBoardPlanView plan;
      RunBoardPlanRead(&plan);
      n = snprintf(text + used, capacity - used, " %lu %lu %lu %lu",
                   (unsigned long)plan.state, (unsigned long)plan.build_us,
                   (unsigned long)plan.passes, (unsigned long)plan.work);
      if (n <= 0 || (size_t)n >= capacity - used) {
        return 0U;
      }
      used += (size_t)n;
      // Plan and run kind: 0 = basic (or primary for a run), 1 = coordinate,
      // 2 = advanced. The remaining fields are path diagnostics.
      // Path-following periods, returns to line following,
      // Start aligned (0/1) and its progress in mm (0 if none), and the
      // periods counted after the Start mark and before braking (the
      // path-following share's denominator; valid periods count in it only).
      // appended: the coordinate pose's fault kind (latched, else
      // the last skipped sample's; 0 = none) and its skipped samples.
      // appended after the planner step: the plan's
      // slot and the last run's slot (1..5; 0 = none or a first run).
      n = snprintf(text + used, capacity - used,
                   " %u %lu %lu %u %lu %lu %u %lu %lu %lu %lu %lu %u %u",
                   plan.advanced ? 2U
                   : plan.path   ? 1U
                                 : 0U,
                   (unsigned long)plan.fail, (unsigned long)plan.path_points,
                   v.second_advanced ? 2U
                   : v.second_path   ? 1U
                                     : 0U,
                   (unsigned long)v.path_valid_periods,
                   (unsigned long)v.path_fallbacks, v.start_aligned ? 1U : 0U,
                   (unsigned long)v.start_aligned_mm,
                   (unsigned long)v.path_counted_periods,
                   (unsigned long)v.path_pose_fault,
                   (unsigned long)v.path_pose_skips, (unsigned long)plan.phase,
                   (unsigned)plan.slot, (unsigned)v.second_slot);
      if (n <= 0 || (size_t)n >= capacity - used) {
        return 0U;
      }
      used += (size_t)n;
      // appended, record only: periods carried instead
      // of stopping on a wheel count step above the rate, and second-run
      // periods carried on a wheel distance going back over 1 mm.
      n = snprintf(text + used, capacity - used, " %lu %lu",
                   (unsigned long)v.count_jumps_held,
                   (unsigned long)v.route_backs_held);
      if (n <= 0 || (size_t)n >= capacity - used) {
        return 0U;
      }
      used += (size_t)n;
    }
#endif
    return used;
  }
  if (which != 2U) {
    return 0U;
  }
  const RuntimeBoardStatus r = gRuntimeBoardStatus;
  n = snprintf(
      text, capacity, "OK STATUS TIMING LOAD %lu %lu %lu %lu",
      (unsigned long)r.max_service_cycles, (unsigned long)r.long_service_count,
      (unsigned long)r.missed_wakes, (unsigned long)r.wake_wait_timeouts);
  if (n <= 0 || (size_t)n >= capacity) {
    return 0U;
  }
  size_t used = (size_t)n;
#if HUIYA_LOAD_PROBE
  const LoadProbeControl lc = gLoadProbeControl;
  const LoadProbeFoc fl = gLoadProbeFoc[0], fr = gLoadProbeFoc[1];
  n = snprintf(text + used, capacity - used,
               " %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu"
               " %lu %lu %lu %lu",
               (unsigned long)lc.steps, (unsigned long)lc.wall_max,
               (unsigned long)lc.own_max, (unsigned long)lc.release_start_max,
               (unsigned long)lc.release_publish_max,
               (unsigned long)lc.release_end_max, (unsigned long)lc.gap_max,
               (unsigned long)lc.gaps_late, (unsigned long)lc.publish_refused,
               (unsigned long)fl.samples, (unsigned long)fl.age_exit_max,
               (unsigned long)fl.late, (unsigned long)fl.aborted,
               (unsigned long)fr.samples, (unsigned long)fr.age_exit_max,
               (unsigned long)fr.late, (unsigned long)fr.aborted,
               (unsigned long)gLoadProbeRun.total_max,
               (unsigned long)atomic_load_explicit(&gLoadProbeIrqCycles,
                                                   memory_order_relaxed));
  if (n <= 0 || (size_t)n >= capacity - used) {
    return 0U;
  }
  used += (size_t)n;
#endif
  // RTOS failures absorbed instead of stopping, record only, last 4.
  RtosStatus rtos;
  RtosStatusRead(&rtos);
  n = snprintf(text + used, capacity - used, " %lu %lu %lu %lu",
               (unsigned long)rtos.control_late,
               (unsigned long)rtos.background_late,
               (unsigned long)rtos.sensor_notify_failures,
               (unsigned long)rtos.wait_errors);
  if (n <= 0 || (size_t)n >= capacity - used) {
    return 0U;
  }
  used += (size_t)n;
  return used;
}
static UartResult Claim(void* context) {
  (void)context;
  if (!state.gate) {
    return kUartBusy;
  }
  state.flash = true;
  MotorBoardUartFlash(true);
  return kUartOk;
}
static void Release(void* context) {
  (void)context;
  state.flash = false;
  ParamFlashBoardSetMaintenance(false);
  MotorBoardUartFlash(false);
}
// While the route store holds Bank 2 (save, startup check, load) the raw
// catalog waits: BUSY, not an IO error, and object 2 is never read.
static UartResult Ready(void* context) {
  (void)context;
  return state.gate && MotorBoardUartFlashReady() && !RouteStoreBoardHeld()
             ? kUartOk
             : kUartBusy;
}
static bool Read(void* context, uint32_t id, uint32_t offset, uint8_t* data,
                 size_t n) {
  (void)context;
  return state.gate && MotorBoardUartFlashReady() && !RouteStoreBoardHeld() &&
         ParamFlashBoardReadRaw(id, offset, data, n);
}
static uint32_t CatalogCycles(void* context) {
  (void)context;
  return DWT->CYCCNT;
}
static bool FlashBusy(void* context) {
  (void)context;
  return RouteStoreBoardHeld();
}
static ParamEnvelopeLayout Layout(void) {
  return (ParamEnvelopeLayout){.identity = kTuningLayoutVersion,
                               .accepts = TuningLayoutAccepts,
                               .decode = TuningLayoutDecode,
                               .context = &state.registry};
}
static ParamError Encode(void* context, ParamSnapshot* snapshot) {
  (void)context;
  const ParamEnvelopeLayout layout = Layout();
  const ParamError entries = TuningLayoutEncode(&state.registry, snapshot);
  return entries != kParamOk
             ? entries
             : ParamEnvelopeEncodeLayout(state.board, &layout, snapshot);
}
static ParamError Decode(void* context, ParamSnapshot* snapshot) {
  (void)context;
  const ParamEnvelopeLayout layout = Layout();
  return ParamEnvelopeDecodeLayout(&layout, snapshot);
}
static void Saved(void* context, const ParamSnapshot* snapshot) {
  (void)context;
  ParamEnvelopeSaved(state.board, snapshot);
}
#if HUIYA_TUNING_ENABLED || HUIYA_RUNLOG_ENABLED
static bool TuneLogInfo(void* context, uint32_t* generation, uint32_t* size,
                        uint32_t* crc) {
  (void)context;
#if HUIYA_RUNLOG_ENABLED
  return RunLogInfo(generation, size, crc);
#else
  return TuneBoardLogInfo(generation, size, crc);
#endif
}
static bool TuneLogHoldObject(void* context, uint32_t generation) {
  (void)context;
#if HUIYA_RUNLOG_ENABLED
  return RunLogHold(generation);
#else
  return TuneBoardLogHold(generation);
#endif
}
static void TuneLogReleaseObject(void* context) {
  (void)context;
#if HUIYA_RUNLOG_ENABLED
  RunLogRelease();
#else
  TuneBoardLogRelease();
#endif
}
static const uint8_t* TuneLogData(void* context) {
  (void)context;
#if HUIYA_RUNLOG_ENABLED
  return RunLogData();
#else
  return TuneBoardLogData();
#endif
}
#else
static bool RecordInfo(void* context, uint32_t* generation, uint32_t* size,
                       uint32_t* crc) {
  (void)context;
  return RunBoardRecordInfo(generation, size, crc);
}
static bool RecordHold(void* context, uint32_t generation) {
  (void)context;
  return RunBoardRecordHold(generation);
}
static void RecordRelease(void* context) {
  (void)context;
  RunBoardRecordRelease();
}
static bool RecordRead(void* context, uint32_t offset, uint8_t* data,
                       size_t size) {
  (void)context;
  return RunBoardRecordData(offset, data, size);
}
static void RecordStatus(void* context, char* text, size_t size) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  const RunRecordStateView* r = &v.record;
  const char* status =
      r->return_expired ? "UNREADABLE"
      : !r->returned && (r->phase == kRecordSealed || r->phase == kRecordFailed)
          ? "WAIT_RETURN"
      : r->phase == kRecordDiscarded ? "DISCARDED"
      : r->readable                  ? "SEALED"
      : r->phase == kRecordFailed    ? "FAILED"
                                     : "NONE";
  snprintf(text, size, "%lu %s %u %u %u %08lX %lu %lu %u",
           (unsigned long)r->generation, status, (unsigned)r->phase,
           (unsigned)r->fail, (unsigned)r->returned,
           (unsigned long)(r->readable ? v.readable_record_id : 0U),
           (unsigned long)(v.heat_max[0] * 1000.0f),
           (unsigned long)(v.heat_max[1] * 1000.0f), (unsigned)v.heat_warning);
  const size_t used = strlen(text);
  if (used < size) {
    snprintf(text + used, size - used,
             " %u %u %u %lu %lu %lu %lu %lu %u %u %lu %lu %lu %lu %u %u %u %u"
             " %lu",
             (unsigned)v.request_reason, (unsigned)v.fault_reason,
             (unsigned)v.off_reason, (unsigned long)v.step_fault.code,
             (unsigned long)v.points, (unsigned long)v.events,
             (unsigned long)v.intervals, (unsigned long)v.record_fault,
             (unsigned)v.record_complete, (unsigned)v.exclusions_complete,
             (unsigned long)v.pair_repeats, (unsigned long)v.pair_skips,
             (unsigned long)v.queue_high, (unsigned long)v.control_max_us,
             (unsigned)v.normal, (unsigned)v.state, (unsigned)v.record_arm,
             (unsigned)v.record_started,
             (unsigned long)v.imu_read_misses); // appended.
  }
  // appended after the 30th: the marker evidence (tokens 31-46).
  const size_t marker_at = strlen(text);
  if (marker_at < size) {
    const float w = v.marker_last_width_m;
    const unsigned long width_mm =
        w > 0.0f && w < 1000.0f ? (unsigned long)(w * 1000.0f + .5f) : 0UL;
    snprintf(
        text + marker_at, size - marker_at,
        " %lu %lu %lu %u %u %u %lu %u %u %u %u %u %u %u %u %u",
        (unsigned long)v.marker_rejected, (unsigned long)v.marker_crosses,
        (unsigned long)v.marker_corners, (unsigned)v.marker_last_sides,
        (unsigned)v.marker_last_left_pairs, (unsigned)v.marker_last_right_pairs,
        width_mm, (unsigned)v.marker_last_lost_line,
        (unsigned)v.marker_last_post_straight, (unsigned)v.marker_last_wide,
        (unsigned)v.marker_last_pre_straight, (unsigned)v.peak_marker[0],
        (unsigned)v.peak_marker[1], (unsigned)v.peak_marker[2],
        (unsigned)v.peak_marker[3], (unsigned)v.peak_gi_go_both);
  }
  // tokens 47-54: why a seen marker made no event.
  const size_t watch_at = strlen(text);
  if (watch_at < size) {
    snprintf(
        text + watch_at, size - watch_at, " %lu %lu %lu %ld %ld %ld %u %ld",
        (unsigned long)v.marker_context_discards,
        (unsigned long)v.marker_dropped_pending,
        (unsigned long)v.marker_block_entries, (long)v.marker_first_frame_mm,
        (long)v.marker_first_unblock_mm, (long)v.marker_peak_both_mm,
        (unsigned)v.marker_peak_both_state, (long)v.marker_end_mm);
  }
  // tokens 55-64: the line pairs' timing (display only).
  const size_t pairs_at = strlen(text);
  if (pairs_at < size) {
    snprintf(
        text + pairs_at, size - pairs_at,
        " %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu",
        (unsigned long)v.line_discard_disordered,
        (unsigned long)v.line_discard_same_id,
        (unsigned long)v.line_discard_gap, (unsigned long)v.line_discard_first,
        (unsigned long)v.pair_gap_le_1100, (unsigned long)v.pair_gap_le_2000,
        (unsigned long)v.pair_gap_le_4000, (unsigned long)v.pair_gap_over_4000,
        (unsigned long)v.pair_gap_max_us, (unsigned long)v.pair_age_max_us);
  }
  // token 65: this run arms without a record or with one.
  const size_t no_record_at = strlen(text);
  if (no_record_at < size) {
    snprintf(text + no_record_at, size - no_record_at, " %u",
             (unsigned)v.no_record);
  }
  // tokens 66-74: the record in Flash (record_flash.h). What Flash holds
  // (0 unknown, 1 none, 2 valid), why none (RouteStoreReason), its record id,
  // the last op (0 none, 1 check, 2 save, 3 load), busy, that op's reason,
  // the sector while busy, the RAM record is the one in Flash, a save waits.
  // The widest reply must fit the 505-byte payload: the content and the op
  // are one digit (9 = out of range) and the sector is 0-31 (32 = out).
  const size_t flash_at = strlen(text);
  if (flash_at < size) {
    RunBoardRecordFlashView f;
    RunBoardRecordFlashRead(&f);
    const bool valid = f.flash.content == kRecordFlashValid;
    unsigned content = (unsigned)f.flash.content;
    unsigned op = (unsigned)f.flash.op;
    unsigned sector = (unsigned)kRouteStoreSectors;
    content = content < 9U ? content : 9U;
    op = op < 9U ? op : 9U;
    if (f.flash.sector < (uint32_t)kRouteStoreSectors) {
      sector = (unsigned)f.flash.sector;
    }
    snprintf(text + flash_at, size - flash_at, " %u %u %08lX %u %u %u %u %u %u",
             content, (unsigned)f.flash.content_reason,
             (unsigned long)(valid ? f.flash.summary.record_id : 0U), op,
             (unsigned)f.flash.busy, (unsigned)f.flash.reason, sector,
             (unsigned)f.ram_in_flash, (unsigned)f.save_pending);
  }
}

#endif
#if !HUIYA_TUNING_ENABLED
// STATUS START (display only, normal and run-log images): the record's
// length Start to Goal in mm (0 = no complete record; at most 999999) and the
// candidates of a crossing's shape rejected before Start, so a missed Start
// can be noticed. The RAM reply has no room left (500 of 505 bytes).
// Then, what that first run drove without a marker observation: the
// gaps, their distance together and the longest one in mm (at most 999999).
static unsigned long StatusMm(float m) {
  const float mm = m * 1000.0f;
  if (mm >= 999999.0f) {
    return 999999UL;
  }
  return mm > 0.0f ? (unsigned long)(mm + 0.5f) : 0UL;
}
static size_t StartStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  const int n = snprintf(text, capacity, "OK STATUS START %lu %lu %lu %lu %lu",
                         StatusMm(v.record_start_goal_m),
                         (unsigned long)v.marker_crosses_before_start,
                         (unsigned long)v.record_gaps, StatusMm(v.record_gap_m),
                         StatusMm(v.record_gap_max_m));
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}
// STATUS START ALIGN (record only): the last run's Start alignment when
// it was a finished coordinate second run. Aligned, the turn and the record's
// heading in urad, the heading's source (1 = line over Start +-80 mm, 0 = one
// segment) and its residual in um, the observations used (over 6 = the long
// line) and their residual in um.
static size_t StartAlignStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  const bool was_done = v.state == kRunBoardDone;
  RunBoardRead(&v);
  int n;
  if (!was_done || v.last_arm != kRunBoardArmOk || v.state != kRunBoardDone ||
      !(v.second_path || v.second_advanced) || !v.record_started) {
    n = snprintf(text, capacity, "OK STATUS START ALIGN NONE");
  } else {
    const RunStartAlignRecord* a = &v.start_align;
    n = snprintf(
        text, capacity, "OK STATUS START ALIGN %u %ld %ld %u %ld %u %ld",
        (unsigned)v.start_aligned, lroundf(a->angle_rad * 1e6f),
        lroundf(a->reference_heading_rad * 1e6f), (unsigned)a->reference_fitted,
        lroundf(a->reference_residual_m * 1e6f), (unsigned)a->fitted,
        lroundf(a->observation_residual_m * 1e6f));
  }
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}
#endif
#if !HUIYA_TUNING_ENABLED
// STATUS ANCHOR (record only): on, corrections at a
// Corner and at a crossing, all corrections, their |sum| and |max| in mm,
// the crossings seen and those whose four pulses fit, the 14 route-match
// reasons (RouteMatchReason order), the 8 marker reasons (MarkerReason
// order), then n and the last n corrections in mm, oldest first (n <= 16),
// then the Corners and crossings chosen for the run, and last the
// detections not used because two or more fell in one chosen marker's range.
// The corrections, the 14 reasons and the
// last count are of the same observations: Corner and CrossAnchor while
// marker_anchor is on.
static size_t AnchorStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardAnchorView a;
  RunBoardReadAnchor(&a);
  int n = snprintf(
      text, capacity, "OK STATUS ANCHOR %u %lu %lu %lu %ld %ld %lu %lu",
      (unsigned)a.on, (unsigned long)a.log.corner, (unsigned long)a.log.cross,
      (unsigned long)a.log.count, (long)lroundf(a.log.sum_abs_m * 1000.0f),
      (long)lroundf(a.log.max_abs_m * 1000.0f), (unsigned long)a.crosses,
      (unsigned long)a.cross_anchors);
  size_t used = n > 0 ? (size_t)n : capacity;
  for (unsigned i = 0;
       i < (unsigned)kRouteMatchExtraDetection && used < capacity; ++i) {
    n = snprintf(text + used, capacity - used, " %lu",
                 (unsigned long)a.log.rejected_by_reason[i]);
    used = n > 0 ? used + (size_t)n : capacity;
  }
  for (unsigned i = 0; i < (unsigned)kMarkerReasonCount && used < capacity;
       ++i) {
    n = snprintf(text + used, capacity - used, " %u",
                 (unsigned)a.marker_rejected_by_reason[i]);
    used = n > 0 ? used + (size_t)n : capacity;
  }
  const uint32_t shown = a.log.history == NULL ? 0U
                         : a.accepted < kRouteMatchAnchorHistory
                             ? a.accepted
                             : kRouteMatchAnchorHistory;
  if (used < capacity) {
    n = snprintf(text + used, capacity - used, " %lu", (unsigned long)shown);
    used = n > 0 ? used + (size_t)n : capacity;
  }
  for (uint32_t i = 0; i < shown && used < capacity; ++i) {
    const uint32_t at = (a.accepted - shown + i) % kRouteMatchAnchorHistory;
    n = snprintf(text + used, capacity - used, " %d",
                 (int)a.log.history->correction_mm[at]);
    used = n > 0 ? used + (size_t)n : capacity;
  }
  if (used < capacity) {
    // Last, the speed table's half-width in mm.
    n = snprintf(text + used, capacity - used, " %u %u %u %ld",
                 (unsigned)a.log.chosen_corner, (unsigned)a.log.chosen_cross,
                 (unsigned)a.log.rejected_by_reason[kRouteMatchExtraDetection],
                 (long)lroundf(a.speed_window_m * 1000.0f));
    used = n > 0 ? used + (size_t)n : capacity;
  }
  if (used < capacity) {
    // The coordinate corrections: moved, not moved, the last amount and
    // the sum in mm along the path, and why the last one was not moved.
    n = snprintf(text + used, capacity - used, " %lu %lu %ld %ld %u",
                 (unsigned long)a.pose.applied, (unsigned long)a.pose.skipped,
                 (long)lroundf(a.pose.last_m * 1000.0f),
                 (long)lroundf(a.pose.sum_m * 1000.0f),
                 (unsigned)a.pose.last_skip);
    used = n > 0 ? used + (size_t)n : capacity;
  }
  return used < capacity ? used : 0U;
}

static size_t CornerStatus(void* context, bool advanced, uint32_t index,
                           char* text, size_t capacity) {
  (void)context;
  RunBoardCornerView v;
  const char* mode = advanced ? "X" : "NC";
  int length;
  if (!RunBoardReadCorners(advanced, index, &v)) {
    length = snprintf(text, capacity, "OK STATUS ANCHOR SELECT %s NONE", mode);
  } else {
    length = snprintf(
        text, capacity,
        "OK STATUS ANCHOR SELECT %s %u %u %u %u %u %u 0 0 %lu %u %ld", mode,
        (unsigned)v.chosen, (unsigned)v.skipped[kRouteCornerGap],
        (unsigned)v.skipped[kRouteCornerExcluded],
        (unsigned)v.skipped[kRouteCornerBend],
        (unsigned)v.skipped[kRouteCornerPath],
        (unsigned)v.skipped[kRouteCornerAfterBend], (unsigned long)index,
        (unsigned)v.have_position, lroundf(v.position_m * 1000.0f));
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}

static size_t CorrectionStatus(void* context, uint32_t index, char* text,
                               size_t capacity) {
  (void)context;
  RunBoardCorrectionView v;
  int n;
  if (!RunBoardReadCorrection(index, &v)) {
    n = snprintf(text, capacity, "OK STATUS CORRECTION NONE");
  } else {
    const RouteCrossMatch* entry = &v.entry;
    n = snprintf(text, capacity,
                 "OK STATUS CORRECTION %c %lu %lu %lu %lu %lu %ld %ld %lu %u",
                 v.mode, (unsigned long)v.run_us, (unsigned long)v.accepted,
                 (unsigned long)v.accepted_cross, (unsigned long)v.count,
                 (unsigned long)v.omitted, lroundf(v.target_m * 1000.0f),
                 lroundf(v.applied_m * 1000.0f), (unsigned long)index,
                 (unsigned)v.have_entry);
    if (v.have_entry && n > 0 && (size_t)n < capacity) {
      const int more = snprintf(
          text + n, capacity - (size_t)n, " %c %u %lu %ld %ld %ld",
          v.kind == kRouteCrossAnchor ? 'X' : 'C', (unsigned)entry->reason,
          (unsigned long)entry->primary_id, lroundf(entry->primary_m * 1000.0f),
          lroundf(entry->observed_m * 1000.0f),
          lroundf(entry->residual_m * 1000.0f));
      n = more > 0 ? n + more : -1;
    }
  }
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}

// bit 0..3 = CI, CO, GI, GO not used, bit 4..7 = the
// same points read with the other points' span.
static unsigned LowPoints(const LineCalSummary* cal) {
  return cal->missing_mask | ((unsigned)cal->typical_mask << 4U);
}
static size_t OpticsCalStatus(void* context, char* text, size_t capacity) {
  (void)context;
  LineCalSummary live = {0}, recorded = {0}, second = {0};
  const bool ready = UiBoardCalibrationSummary(&live);
  const uint32_t generation = RunBoardRecordCalibration(&recorded);
  if (generation == 0U) {
    recorded = (LineCalSummary){0};
  }
  const bool second_ready = RunBoardReadSecondCalibration(&second);
  if (!second_ready) {
    second = (LineCalSummary){0};
  }
  const int n = snprintf(
      text, capacity,
      "OK STATUS OPTICS CAL %u %lu %lu %lu %lu %lu"
      " %lu %lu %lu %lu %lu %lu"
      " %u %lu %lu %lu %lu %lu %u %u %u",
      (unsigned)ready, (unsigned long)live.marker_span[0],
      (unsigned long)live.marker_span[1], (unsigned long)live.marker_span[2],
      (unsigned long)live.marker_span[3], (unsigned long)live.line_median_x2,
      (unsigned long)generation, (unsigned long)recorded.marker_span[0],
      (unsigned long)recorded.marker_span[1],
      (unsigned long)recorded.marker_span[2],
      (unsigned long)recorded.marker_span[3],
      (unsigned long)recorded.line_median_x2, (unsigned)second_ready,
      (unsigned long)second.marker_span[0],
      (unsigned long)second.marker_span[1],
      (unsigned long)second.marker_span[2],
      (unsigned long)second.marker_span[3],
      (unsigned long)second.line_median_x2, LowPoints(&live),
      LowPoints(&recorded), LowPoints(&second));
  return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
}

static int AppendCounts(char* text, size_t capacity, int length,
                        const uint32_t* counts, size_t count) {
  for (size_t i = 0; i < count && length > 0 && (size_t)length < capacity;
       ++i) {
    const int more = snprintf(text + length, capacity - (size_t)length, " %lu",
                              (unsigned long)counts[i]);
    length = more > 0 ? length + more : -1;
  }
  return length;
}

static size_t AnchorFitStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardReasonView view = {0};
  int length;
  if (!RunBoardReadReasons(&view) ||
      (!view.have_primary && !view.have_second)) {
    length = snprintf(text, capacity, "OK STATUS ANCHOR FIT NONE");
  } else {
    length = snprintf(text, capacity, "OK STATUS ANCHOR FIT %u %u",
                      (unsigned)view.have_primary, (unsigned)view.have_second);
    length =
        AppendCounts(text, capacity, length, view.primary_fit, kAnchorFitCount);
    length =
        AppendCounts(text, capacity, length, view.second_fit, kAnchorFitCount);
  }
  if (length > 0 && (size_t)length < capacity &&
      (view.have_primary || view.have_second)) {
    const int more = snprintf(text + length, capacity - (size_t)length,
                              " %u %u", (unsigned)view.primary_speed_source,
                              (unsigned)view.second_speed_source);
    length = more > 0 ? length + more : -1;
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}

static size_t SlowStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardReasonView view;
  int length;
  if (!RunBoardReadReasons(&view) || !view.have_second) {
    length = snprintf(text, capacity, "OK STATUS SLOW NONE");
  } else {
    const char kind = view.second_kind == kRunBasic  ? 'N'
                      : view.second_kind == kRunPath ? 'C'
                                                     : 'X';
    length = snprintf(text, capacity, "OK STATUS SLOW %c", kind);
    length =
        AppendCounts(text, capacity, length, view.slow_periods, kSlowCount);
    length =
        AppendCounts(text, capacity, length, view.slow_hold, kRunSlowHoldCount);
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}
#endif
#if !HUIYA_TUNING_ENABLED && !HUIYA_RUNLOG_ENABLED
static size_t LapStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardLapView laps;
  if (!RunBoardReadLaps(&laps)) {
    const int n = snprintf(text, capacity, "OK STATUS LAPS NONE");
    return n > 0 && (size_t)n < capacity ? (size_t)n : 0U;
  }
  const int n =
      snprintf(text, capacity, "OK STATUS LAPS %lu %08lX %u %ld %u %ld %u %lu",
               (unsigned long)laps.generation, (unsigned long)laps.record_id,
               (unsigned)laps.have_start, (long)lroundf(laps.start_m * 1000.0f),
               (unsigned)laps.have_goal, (long)lroundf(laps.goal_m * 1000.0f),
               (unsigned)laps.overflow, (unsigned long)laps.count);
  if (n < 0 || (size_t)n >= capacity) {
    return 0U;
  }
  size_t used = (size_t)n;
  for (uint32_t i = 0; i < laps.count; ++i) {
    const int field = snprintf(text + used, capacity - used, " %ld",
                               (long)lroundf(laps.passed_m[i] * 1000.0f));
    if (field < 0 || (size_t)field >= capacity - used) {
      return 0U;
    }
    used += (size_t)field;
  }
  return used;
}

static size_t GateStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  // Done can be newer than the view from the same read. Once Done has
  // been observed, read the result that Finish published before it.
  const bool was_done = v.state == kRunBoardDone;
  RunBoardRead(&v);
  int length;
  if (!was_done || v.last_arm != kRunBoardArmOk || v.state != kRunBoardDone ||
      !v.second || !v.record_started) {
    length = snprintf(text, capacity, "OK STATUS GATES NONE");
  } else {
    const RunGateDistances* d = &v.second_gate_distances;
    length =
        snprintf(text, capacity, "OK STATUS GATES %lu %08lX %lu %ld %ld",
                 (unsigned long)v.record.generation,
                 (unsigned long)(v.record.readable ? v.readable_record_id : 0U),
                 (unsigned long)d->gates, (long)d->start_mm, (long)d->goal_mm);
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}

#endif
#if !HUIYA_TUNING_ENABLED
static size_t LineSatStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  int n = snprintf(text, capacity, "OK STATUS LINE SAT %lu",
                   (unsigned long)v.line_saturated_pairs);
  if (n <= 0 || (size_t)n >= capacity) {
    return 0U;
  }
  size_t used = (size_t)n;
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    n = snprintf(text + used, capacity - used, " %lu %u",
                 (unsigned long)v.line_saturated[i],
                 (unsigned)v.line_on_max[i]);
    if (n <= 0 || (size_t)n >= capacity - used) {
      return 0U;
    }
    used += (size_t)n;
  }
  return used;
}

static size_t FusionStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardFusionView v;
  int length;
  if (!RunBoardReadFusion(&v)) {
    length = snprintf(text, capacity, "OK STATUS FUSION NONE");
  } else {
    length = snprintf(
        text, capacity,
        "OK STATUS FUSION %lu %u %lu %lu %u %lu %ld %u %ld %lu %ld %u %ld %lu "
        "%ld %lu %lu %lu %lu %ld %ld",
        (unsigned long)v.generation, (unsigned)v.second_slot,
        (unsigned long)v.samples, (unsigned long)v.kalman.accel_samples,
        (unsigned)v.goal_seen, (unsigned long)v.kalman.unavailable,
        (long)Milli(v.kalman.max_abs_delta_m), (unsigned)v.kalman.goal_valid,
        (long)Milli(v.kalman.goal_delta_m), (unsigned long)v.fixed.unavailable,
        (long)Milli(v.fixed.max_abs_delta_m), (unsigned)v.fixed.goal_valid,
        (long)Milli(v.fixed.goal_delta_m), (unsigned long)v.yaw_samples,
        (long)Milli(v.peak_yaw_delta_rad_s),
        (unsigned long)v.fixed.accel_samples,
        (unsigned long)v.kalman.goal_wait_periods,
        (unsigned long)v.fixed.goal_wait_periods,
        (unsigned long)v.wheel_reference_samples,
        (long)Milli(v.peak_wheel_delta_m_s[0]),
        (long)Milli(v.peak_wheel_delta_m_s[1]));
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}

static long MeanFusionSpeedDelta(const RunBoardFusionEstimate* estimate) {
  return estimate->speed_delta_samples
             ? (long)Milli((float)(estimate->speed_delta_sum_m_s /
                                   estimate->speed_delta_samples))
             : 0L;
}

static size_t FusionDetailStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardFusionView v;
  int length;
  if (!RunBoardReadFusion(&v)) {
    length = snprintf(text, capacity, "OK STATUS FUSION_DETAIL NONE");
  } else {
    length = snprintf(
        text, capacity,
        "OK STATUS FUSION_DETAIL %lu %lu %u %ld %ld %ld %lu %lu %lu "
        "%lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %ld %lu %lu %lu %ld "
        "%u %u %u %lu",
        (unsigned long)v.generation, (unsigned long)v.samples,
        (unsigned)v.calibration, (long)Milli(v.initial_accel_m_s2[0]),
        (long)Milli(v.initial_accel_m_s2[1]),
        (long)Milli(v.initial_accel_m_s2[2]),
        (unsigned long)v.accel_samples_seen, (unsigned long)v.accel_max_gap_us,
        (unsigned long)v.accel_after_wake,
        (unsigned long)v.accel_diagnostic[kAccelForwardGood],
        (unsigned long)v.accel_diagnostic[kAccelForwardMissingAccel],
        (unsigned long)v.accel_diagnostic[kAccelForwardMissingGyro],
        (unsigned long)v.accel_diagnostic[kAccelForwardMisaligned],
        (unsigned long)v.accel_diagnostic[kAccelForwardMotionRejected],
        (unsigned long)v.accel_diagnostic[kAccelForwardNeedsCalibration],
        (unsigned long)v.accel_diagnostic[kAccelForwardHeldGyro],
        (unsigned long)v.accel_step_failed, (unsigned long)v.kalman.step_failed,
        (unsigned long)v.kalman.wheel_rejected,
        (unsigned long)v.kalman.speed_delta_samples,
        MeanFusionSpeedDelta(&v.kalman), (unsigned long)v.fixed.step_failed,
        (unsigned long)v.fixed.wheel_rejected,
        (unsigned long)v.fixed.speed_delta_samples,
        MeanFusionSpeedDelta(&v.fixed), (unsigned)v.configured_source,
        (unsigned)(v.fallback_period != 0U), (unsigned)v.fallback_reason,
        (unsigned long)v.fallback_period);
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}

#endif
#if !HUIYA_TUNING_ENABLED && !HUIYA_RUNLOG_ENABLED
static long MeanLineOffsetMm(const RunLineOffsetStats* stats) {
  return stats->samples ? Milli(stats->sum_y_m / (float)stats->samples) : 0;
}

// Last finished coordinate second run. Optical positions use mm, and the
// yaw references use mrad/s with the period spacing in us. appends the
// switches to the line (count, reason, distance mm, time ms) only to STATUS
// STEERING FALLBACK (F6): STATUS STEERING keeps its 26 fields.
static size_t SteeringText(char* text, size_t capacity, bool fallback) {
  RunBoardView v;
  RunBoardRead(&v);
  const bool was_done = v.state == kRunBoardDone;
  RunBoardRead(&v);
  int length;
  if (!was_done || v.last_arm != kRunBoardArmOk || v.state != kRunBoardDone ||
      !v.second_path || v.second_advanced || !v.record_started) {
    length = snprintf(text, capacity, "OK STATUS STEERING NONE");
  } else {
    const RunSteeringRecord* r = &v.steering_record;
    const RunLineOffsetPeak* p = r->line;
    const RunLineOffsetStats* straight = &r->lap_line[kRunSteeringNearStraight];
    const RunLineOffsetStats* curve = &r->lap_line[kRunSteeringCurve];
    length = snprintf(
        text, capacity,
        "OK STATUS STEERING %lu %ld %ld %lu %ld %ld %lu %ld %ld"
        " %u %u %ld %ld %lu %lu %ld %lu %ld %ld %lu %ld %ld %lu",
        (unsigned long)p[0].samples, (long)Milli(p[0].peak_y_m),
        (long)Milli(p[0].peak_distance_m), (unsigned long)p[1].samples,
        (long)Milli(p[1].peak_y_m), (long)Milli(p[1].peak_distance_m),
        (unsigned long)p[2].samples, (long)Milli(p[2].peak_y_m),
        (long)Milli(p[2].peak_distance_m), r->goal_seen ? 1U : 0U,
        r->goal_pair_valid ? 1U : 0U, (long)Milli(r->before_goal_rad_s),
        (long)Milli(r->at_goal_rad_s), (unsigned long)r->goal_gap_us,
        (unsigned long)r->goal_deltas, (long)Milli(r->max_goal_delta_rad_s),
        (unsigned long)straight->samples, (long)Milli(straight->peak_y_m),
        MeanLineOffsetMm(straight), (unsigned long)curve->samples,
        (long)Milli(curve->peak_y_m), MeanLineOffsetMm(curve),
        (unsigned long)r->lap_without_curvature);
    if (fallback && length > 0 && (size_t)length < capacity) {
      // switches to the line, the first one's reason, its run
      // distance (mm) and its time after the Start alignment (ms).
      const int more = snprintf(
          text + length, capacity - (size_t)length, " %lu %lu %ld %lu",
          (unsigned long)r->fallbacks, (unsigned long)r->fallback_reason,
          (long)Milli(r->fallback_distance_m),
          (unsigned long)(r->fallback_after_start_us / 1000U));
      length = more > 0 ? length + more : -1;
    }
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}
static size_t SteeringStatus(void* context, char* text, size_t capacity) {
  (void)context;
  return SteeringText(text, capacity, false);
}
static size_t SteeringFallbackStatus(void* context, char* text,
                                     size_t capacity) {
  (void)context;
  return SteeringText(text, capacity, true);
}
// the last finished coordinate second run's path output
// periods after the Start alignment, valid first and then one count per
// RouteFollowFail reason, then the periods with the line recovering.
static size_t SteeringPathStatus(void* context, char* text, size_t capacity) {
  (void)context;
  RunBoardView v;
  RunBoardRead(&v);
  const bool was_done = v.state == kRunBoardDone;
  RunBoardRead(&v);
  int length;
  if (!was_done || v.last_arm != kRunBoardArmOk || v.state != kRunBoardDone ||
      !v.second_path || v.second_advanced || !v.record_started) {
    length = snprintf(text, capacity, "OK STATUS STEERING PATH NONE");
  } else {
    const RunSteeringRecord* r = &v.steering_record;
    length = snprintf(text, capacity, "OK STATUS STEERING PATH");
    for (unsigned i = 0;
         i < kRouteFollowFailCount && length > 0 && (size_t)length < capacity;
         ++i) {
      const int more = snprintf(text + length, capacity - (size_t)length,
                                " %lu", (unsigned long)r->path_periods[i]);
      length = more > 0 ? length + more : -1;
    }
    if (length > 0 && (size_t)length < capacity) {
      const int more =
          snprintf(text + length, capacity - (size_t)length, " %lu",
                   (unsigned long)r->line_recovering_periods);
      length = more > 0 ? length + more : -1;
    }
  }
  return length > 0 && (size_t)length < capacity ? (size_t)length : 0U;
}
#endif
static void FailedStep(uint32_t now) {
  // Cancel logical work first. A journal I/O already accepted by hardware keeps
  // its exclusion until polling confirms quiescence; no erase/program starts.
  if (state.service.initialized) {
    if (state.service.active.id) {
      (void)ParamRegistryCancel(&state.registry, state.service.active.id);
    }
    state.service.active = (UartOperation){0};
    state.service.await_boundary = false;
    if (state.service.handle) {
      state.service.storage.close(state.service.storage.context);
      state.service.handle = 0;
    }
  }
  UartRawStorageCancelPreparation(&state.raw);
  if (state.board && ParamJournalLocked(&state.board->journal)) {
    (void)ParamJournalStep(&state.board->journal, now, false);
    if (ParamJournalLocked(&state.board->journal)) {
      return;
    }
  }
  if (state.service.writer_claimed) {
    state.service.storage.release(state.service.storage.context);
    state.service.writer_claimed = false;
  }
  if (state.gate) {
    Release(NULL);
    MotorBoardUartWriteWindow(false);
    MotorBoardUartRelease();
    state.gate = false;
  }
}
static void Fail(uint32_t now) {
  state.failed = true;
  FailedStep(now);
}
static bool Boot(uint32_t now) {
  if (!state.rng_enabled) {
    state.rng_enabled = true;
    state.rng_started = now;
    RCC->CR |= RCC_CR_HSI48ON;
    return false;
  }
  if (now - state.rng_started >= 1000U) {
    Fail(now);
    return false;
  }
  if (!(RCC->CR & RCC_CR_HSI48RDY)) {
    return false;
  }
  if (!(RCC->AHB2ENR & RCC_AHB2ENR_RNGEN)) {
    RCC->CDCCIP2R &= ~RCC_CDCCIP2R_RNGSEL;  // HSI48 per device RCC header.
    RCC->AHB2ENR |= RCC_AHB2ENR_RNGEN;
    __DSB();
    RNG->CR |= RNG_CR_RNGEN;
    return false;
  }
  const uint32_t status = RNG->SR;
  if (status & (RNG_SR_CECS | RNG_SR_SECS | RNG_SR_CEIS | RNG_SR_SEIS)) {
    Fail(now);
    return false;
  }
  if (!(status & RNG_SR_DRDY)) {
    return false;
  }
  const uint32_t word = RNG->DR;
  state.boot = (state.boot << 32) | word;
  if (++state.rng_words < 2) {
    return false;
  }
  if (!state.boot) {
    Fail(now);
    return false;
  }
  state.rng_ready = true;
  return true;
}
static size_t UartStatus(void* context, char* text, size_t capacity) {
  (void)context;
  const UartBoardStatus status = gUartBoardStatus;
  const int length = snprintf(
      text, capacity,
      "OK STATUS UART %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu %lu",
      (unsigned long)status.line_overruns, (unsigned long)status.line_framing,
      (unsigned long)status.line_noise, (unsigned long)status.line_parity,
      (unsigned long)status.rx_dma_faults, (unsigned long)status.rx_backlogs,
      (unsigned long)status.rx_errors, (unsigned long)status.tx_errors,
      (unsigned long)status.tx_timeouts, (unsigned long)status.rx_drops,
      (unsigned long)status.tx_drops);
  return length > 0 ? (size_t)length : 0;
}
bool UartRuntimeUiBlocked(void) { return state.gate; }
uint8_t UartRuntimeGoalSkip(bool consume) {
  size_t index;
  if (!state.initialized ||
      ParamRegistryFind(&state.registry, "run.goal_skip", &index) != kParamOk) {
    return 0;
  }
  const uint8_t count = (uint8_t)state.registry.values[index].u32;
  if (consume) {
    ParamRegistryResetTransient(&state.registry, "run.goal_skip");
  }
  return count;
}
bool UartRuntimeBodySatHold(void) {
  size_t index;
  return state.initialized &&
         ParamRegistryFind(&state.registry, "run.sat_hold", &index) ==
             kParamOk &&
         state.registry.values[index].u32 != 0U;
}

bool UartRuntimeCrossFitRelaxed(void) {
  size_t index;
  return !state.initialized ||
         ParamRegistryFind(&state.registry, "marker.cross_fit", &index) !=
             kParamOk ||
         state.registry.values[index].u32 != 0U;
}
bool UartRuntimeMarkerMirror(void) {
  size_t index;
  if (!state.initialized ||
      ParamRegistryFind(&state.registry, "marker.mirror", &index) != kParamOk) {
    return false;
  }
  return state.registry.values[index].u32 != 0U;
}
bool UartRuntimeGoalBrakeNow(void) {
  size_t index;
  return state.initialized &&
         ParamRegistryFind(&state.registry, "goal.brake_now", &index) ==
             kParamOk &&
         state.registry.values[index].u32 != 0U;
}
bool UartRuntimeSetMarkerMirror(bool mirror, uint32_t now_ms) {
  // Prepared and committed in this one call, so the token never meets a
  // UART transaction; a pending one refuses the prepare (kParamBusy).
  static const uint32_t kMenuToken = UINT32_C(0xFFFFFFF0);
  if (!state.initialized || !UiStopped()) {
    return false;
  }
  if (ParamRegistryPrepareSet(&state.registry, "marker.mirror",
                              mirror ? "1" : "0", kMenuToken, now_ms,
                              true) != kParamOk) {
    return false;
  }
  return ParamRegistryCommit(&state.registry, kMenuToken, now_ms, true) ==
         kParamOk;
}
uint8_t UartRuntimeSpeedSource(void) {
  size_t index;
  if (!state.initialized ||
      ParamRegistryFind(&state.registry, "speed.source", &index) != kParamOk) {
    return 0U;
  }
  return (uint8_t)state.registry.values[index].u32;
}

bool UartRuntimeParamF32(const char* name, float* out) {
  ParamValue value;
  uint32_t generation;
  size_t index;
  if (!state.initialized || name == NULL || out == NULL ||
      ParamRegistryFind(&state.registry, name, &index) != kParamOk ||
      state.registry.definitions[index].type != kParamF32 ||
      ParamRegistryGet(&state.registry, name, &value, &generation) !=
          kParamOk) {
    return false;
  }
  *out = value.f32;
  return true;
}
bool UartRuntimeSecondSlot(unsigned slot, TuningSecondSlot* out) {
  return state.initialized &&
         TuningCaptureSecond(&state.registry, slot, out) == kParamOk;
}
static uint8_t SlotMask(const char* name) {
  size_t index;
  if (!state.initialized ||
      ParamRegistryFind(&state.registry, name, &index) != kParamOk) {
    return 0U;
  }
  return (uint8_t)(state.registry.values[index].u32 & 0x1FU);
}
void UartRuntimeSecondMethods(uint8_t* path_slots, uint8_t* advanced_slots) {
  *path_slots = SlotMask("second.path_slots");
  *advanced_slots = SlotMask("second.advanced_slots");
}
#if HUIYA_TUNING_ENABLED
bool UartRuntimeTuneParams(TuneParams* params) {
  return state.initialized && params != NULL &&
         TuningCaptureRun(&state.registry, params) == kParamOk;
}
static uint32_t TuneMillimetres(const char* name) {
  ParamValue value;
  uint32_t generation;
  if (!state.initialized || ParamRegistryGet(&state.registry, name, &value,
                                             &generation) != kParamOk) {
    return 0;
  }
  return (uint32_t)(value.f32 * 1000.0f + .5f);
}
uint32_t UartRuntimeTuneDistanceMm(void) {
  return TuneMillimetres("tune.distance");
}
uint32_t UartRuntimeTuneLineDistanceMm(void) {
  return TuneMillimetres("tune.line_distance");
}
bool UartRuntimeTuneParamText(unsigned index, char* name, size_t name_size,
                              char* value, size_t value_size) {
  if (!state.initialized || name == NULL || value == NULL) {
    return false;
  }
  unsigned seen = 0;
  for (size_t i = 0; i < state.registry.count; ++i) {
    const char* candidate = state.registry.definitions[i].name;
    if (strncmp(candidate, "body.", 5) != 0 &&
        strncmp(candidate, "tune.", 5) != 0) {
      continue;
    }
    if (seen++ == index) {
      char text[kParamValueTextBytes];
      if (ParamFormatValue(state.registry.definitions[i].type,
                           state.registry.values[i], text,
                           sizeof(text)) != kParamOk) {
        return false;
      }
      snprintf(name, name_size, "%s", candidate);
      snprintf(value, value_size, "%s", text);  // Cut to the display width.
      return true;
    }
  }
  return false;
}
#endif
void UartRuntimeMotorConfig(MotorBenchConfig* config) {
  // Sensor owner can only accept a start after UART releases its gate.
  if (config && state.cached_ready) {
    config->foc.kp_v_per_a = state.cached.foc.kp_v_per_a;
    config->foc.ki_v_per_as = state.cached.foc.ki_v_per_as;
    config->foc.current_limit_a = state.cached.foc.current_limit_a;
    config->iq_limit_a = state.cached.iq_limit_a;
    config->speed_kp = state.cached.speed_kp;
    config->speed_ki = state.cached.speed_ki;
    config->ff_resistance_ohm = state.cached.ff_resistance_ohm;
    config->ff_bemf_v_s_per_rad = state.cached.ff_bemf_v_s_per_rad;
    config->run_two_phase = state.cached.run_two_phase;
  }
}
static void Publish(void) {
  const TuningBoundary boundary = {.outputs_disabled = true};
  if (TuningApplyMotor(&state.registry, &boundary, &state.cached) == kParamOk) {
    __DMB();
    state.cached_ready = true;
  }
}
void UartRuntimeStep(uint32_t now) {
  if (state.failed) {
    FailedStep(now);
    return;
  }
  if (storage_changed && state.initialized) {
    UartRawStorageCancelPreparation(&state.raw);
    if (!UartRawStorageInvalidate(&state.raw)) {
      Fail(now);
      return;
    }
    storage_changed = false;
  }
  if (!state.rng_ready && !Boot(now)) {
    return;
  }
  if (!state.gate && UiStopped()) {
    state.gate = MotorBoardUartAcquire();
  }
  if (!state.initialized) {
    if (!state.gate) {
      return;
    }
    state.board = MotorBoardUartParameters();
    if (!state.board || TuningInit(&state.registry) != kParamOk) {
      Fail(now);
      return;
    }
    boot_snapshot = state.board->snapshot;
    if (Decode(NULL, &boot_snapshot) == kParamOk) {
      (void)ParamRegistryBootLoad(&state.registry, &boot_snapshot);
    }
    UartRawIo io = {.claim = Claim,
                    .release = Release,
                    .read = Read,
                    .ready = Ready,
                    .flash_busy = FlashBusy,
                    .cycles = CatalogCycles,
                    .prepare_cycles = SystemCoreClock / 500U};
#if HUIYA_TUNING_ENABLED || HUIYA_RUNLOG_ENABLED
    // 封印したログはobject3（RAM）。通常像には口もバッファも入れない。
    io.ram_info = TuneLogInfo;
    io.ram_hold = TuneLogHoldObject;
    io.ram_release = TuneLogReleaseObject;
    io.ram_data = TuneLogData;
#if HUIYA_FUSION_LOG_ENABLED
    io.ram_format = "fusion_log";
#else
    io.ram_format = "tlog";
#endif
#else
    io.ram_info = RecordInfo;
    io.ram_hold = RecordHold;
    io.ram_release = RecordRelease;
    io.ram_read = RecordRead;
    io.ram_format = "route_v1";
#endif
    if (!UartRawStorageInit(&state.raw, &io)) {
      Fail(now);
      return;
    }
    UartStorageIo storage = UartRawStorageCallbacks(&state.raw);
    storage.reset_status = ResetStatus;
    storage.imu_status = ImuStatus;
    storage.current_status = CurrentStatus;
    storage.current_two_phase_status = CurrentTwoPhaseStatus;
    storage.uart_status = UartStatus;
    storage.timing_status = TimingStatus;
    storage.journal_schema = kParamBoardSchema;
    storage.encode = Encode;
    storage.decode = Decode;
    storage.saved = Saved;
#if HUIYA_TUNING_ENABLED && HUIYA_TRIGGER_SWEEP
    // A trigger-sweep measurement image names its shift and run ceiling,
    // e.g. "trig280_max5040".
    storage.capabilities = "read_pipe,tlog," PWM_SWEEP_CAPABILITY;
#elif HUIYA_FUSION_LOG_ENABLED
    storage.capabilities =
        "read_pipe,run_correction,run_fusion,run_fusion_log,run_fusion_v2,"
        "run_optics_cal,run_reasons";
    storage.start_status = StartStatus;
#elif HUIYA_RUNLOG_ENABLED
    storage.capabilities =
        "read_pipe,run_correction,run_fusion,run_fusion_v2,run_optics_cal,"
        "run_reasons,runlog,runlog_goal_line,tlog";
    storage.start_status = StartStatus;
#elif HUIYA_TUNING_ENABLED
    storage.capabilities = "read_pipe,tlog";
#else
    storage.capabilities =
        "read_pipe,route,run_correction,run_fallback,run_fusion,run_fusion_v2,"
        "run_gates,run_optics_cal,run_path,run_reasons,run_steering";
    storage.ram_status = RecordStatus;
    storage.lap_status = LapStatus;
    storage.start_status = StartStatus;
    storage.gate_status = GateStatus;
    storage.steering_status = SteeringStatus;
    storage.steering_fallback_status = SteeringFallbackStatus;
    storage.steering_path_status = SteeringPathStatus;
#endif
#if !HUIYA_TUNING_ENABLED
    storage.fusion_status = FusionStatus;
    storage.fusion_detail_status = FusionDetailStatus;
    storage.line_sat_status = LineSatStatus;
    storage.start_align_status = StartAlignStatus;
    storage.anchor_status = AnchorStatus;
    storage.corner_status = CornerStatus;
    storage.correction_status = CorrectionStatus;
    storage.optics_cal_status = OpticsCalStatus;
    storage.anchor_fit_status = AnchorFitStatus;
    storage.slow_status = SlowStatus;
#endif
    if (!UartServiceInit(&state.service, state.boot, &state.registry,
                         &state.board->journal, &storage)) {
      Fail(now);
      return;
    }
    (void)UartReceiverInit(&state.receiver, 1U << kUartCommand);
    Publish();
    state.initialized = true;
  }
  UartSessionExpire(&state.service.session, now);
#if !HUIYA_TUNING_ENABLED && !HUIYA_RUNLOG_ENABLED
  if (state.service.handle && state.service.object.id == 3U &&
      !RunBoardRecordReading()) {
    state.service.storage.close(state.service.storage.context);
    state.service.handle = 0;
    // A cached READ reply belongs to the expired lease as well.
    state.service.session.active = false;
  }
#endif
  if (!UartServiceSessionActive(&state.service)) {
    if (state.service.handle) {
      state.service.storage.close(state.service.storage.context);
      state.service.handle = 0;
    }
    UartRawStorageCancelPreparation(&state.raw);
  }
  // Deadlines continue while a sensor/DMA quiescence ACK is missing. The
  // journal's stopped=false path cancels unstarted writes; any accepted I/O
  // remains owned until its bounded poll confirms physical quiescence.
  if (state.service.writer_claimed && !MotorBoardUartFlashReady() &&
      ((state.service.active.id &&
        now - state.service.active.started_ms >= 30000U) ||
       !state.service.active.id)) {
    UartServiceStep(&state.service, now, kUartStopped, false);
  }
  const bool stopped = state.gate;
  static bool write_window;
  // Resume transport between journal jobs so accepted operations remain
  // observable. Ownership/run exclusion remains held through the transaction.
  const bool writer = state.service.writer_claimed;
  if ((!state.flash || MotorBoardUartFlashReady()) &&
      (!writer || (write_window && gUartBoardStatus.paused))) {
    ParamFlashBoardSetMaintenance(state.flash && MotorBoardUartFlashReady());
    UartServiceStep(&state.service, now, stopped ? kUartStopped : kUartRunning,
                    stopped);
    if (write_window) {
      MotorBoardUartWriteWindow(false);
      write_window = false;
    }
    if (!UartServiceSessionActive(&state.service)) {
      UartRawStorageCancelPreparation(&state.raw);
    }
    if (state.service.await_boundary && stopped) {
      (void)UartServiceBoundary(&state.service, now, true);
      Publish();
    }
  }
  // One complete transport packet per background pass. Reserve response buffer
  // across queue-full retries before accepting the next request.
  static size_t pending;
  if (pending) {
    if (!UartBoardTryEnqueue(state.output, pending)) {
      // Response queue pressure must not extend stopped ownership after work
      // and hardware have completed (session/deadline handling ran above).
      if (state.gate && !state.flash &&
          !UartServiceRunBlocked(&state.service)) {
        MotorBoardUartRelease();
        state.gate = false;
      }
      return;
    }
    pending = 0;
  }
  size_t n = 0;
  if (!gUartBoardStatus.paused &&
      UartBoardTryReceive(state.input, sizeof(state.input), &n)) {
    UartFrame frame;
    // The transport consumes its initial synchronization delimiter and hands
    // over complete delimiter-ended packets. Mark that known packet boundary
    // explicitly so the first command needs no extra wire delimiter/retry.
    (void)UartReceiverByte(&state.receiver, 0, now * 1000U, &frame);
    for (size_t i = 0; i < n; i++) {
      if (UartReceiverByte(&state.receiver, state.input[i], now * 1000U,
                           &frame)) {
        (void)UartServiceProcess(&state.service, &frame, now,
                                 stopped ? kUartStopped : kUartRunning, stopped,
                                 state.output, sizeof(state.output), &pending);
      }
    }
    if (pending && UartBoardTryEnqueue(state.output, pending)) {
      pending = 0;
    }
  }
  if (state.service.writer_claimed && !write_window &&
      !gUartBoardStatus.paused) {
    MotorBoardUartWriteWindow(true);
    write_window = true;
  }
  if (state.gate && !state.flash && !UartServiceRunBlocked(&state.service)) {
    MotorBoardUartRelease();
    state.gate = false;
  }
}
