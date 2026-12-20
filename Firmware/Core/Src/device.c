#include "device.h"

#include <string.h>

#include "panel_view.h"

enum {
  kResetLow,
  kResetHigh,
  kProbe,
  kSetup,
  kDisplayOn,
  kIdle,
  kWindow,
  kPixels
};
static const uint8_t kSetupBytes[] = {
    0x00, 0xae, 0xd5, 0x80, 0xa8, 0x0f, 0xd3, 0x00, 0x40, 0x8d, 0x14,
    0xa1, 0xc8, 0xda, 0x02, 0x81, 0xaf, 0xd9, 0xf1, 0xdb, 0x20, 0xa4,
    0xa6, 0x20, 0x00, 0x21, 0,    95,   0x22, 0,    1};

bool DeviceRuntimeInit(DeviceRuntime* d, const DeviceConfig* c,
                       const DeviceIo* io, uint64_t now) {
  if (!d || !c || !io || !io->imu_submit || !io->imu_take || !io->imu_cancel ||
      !io->oled_reset || !io->oled_submit || !io->oled_take ||
      !io->oled_cancel || !c->max_imu_age_us || !c->oled_timeout_us ||
      (c->imu.stream_frames && (!io->imu_stream || !io->imu_frame))) {
    return false;
  }
  DeviceRuntime next = {0};
  // The gyro is calibrated only on a run's start request
  // (DeviceRuntimeRestartGyro); right after power-on the robot is often still
  // moving, so the calibration waits in Idle.
  if (!Lsm6dsv16xInit(&next.imu, &c->imu) ||
      !GyroCalInit(&next.calibration, &c->calibration) ||
      !Lsm6dsv16xStart(&next.imu, now)) {
    return false;
  }
  next.snapshot.calibration = next.calibration.state;
  next.io = *io;
  next.config = *c;
  next.now_us = next.oled_since_us = now;
  next.oled_address = 0x3c;
  next.initialized = true;
  *d = next;
  io->oled_reset(io->context, false);
  return true;
}

bool DeviceRuntimeSetImuPaused(DeviceRuntime* d, bool paused, uint64_t now) {
  if (!d || !d->initialized || now < d->now_us) {
    return false;
  }
  if (paused) {
    if (d->imu_paused) {
      return true;
    }
    if (!d->imu_pause_requested &&
        (d->imu.status != kLsm6dsv16xReady ||
         d->imu.fault != kLsm6dsv16xNoFault ||
         d->snapshot.imu_status != kLsm6dsv16xReady ||
         d->snapshot.imu_fault != kLsm6dsv16xNoFault ||
         !d->snapshot.imu.accel.valid || !d->snapshot.imu.gyro.valid ||
         now < d->snapshot.imu.accel.received_us ||
         now < d->snapshot.imu.gyro.received_us ||
         now - d->snapshot.imu.accel.received_us > d->config.max_imu_age_us ||
         now - d->snapshot.imu.gyro.received_us > d->config.max_imu_age_us)) {
      return false;
    }
    d->imu_pause_requested = true;
    d->snapshot.imu.accel.valid = d->snapshot.imu.gyro.valid = false;
    d->snapshot.corrected_valid = false;
    memset(d->snapshot.corrected_gyro_rad_s, 0,
           sizeof(d->snapshot.corrected_gyro_rad_s));
    PanelAttitudeReset(&d->attitude);
    d->snapshot.attitude = PanelAttitudeSnapshot(&d->attitude);
    if (!d->io.imu_cancel(d->io.context)) {
      return false;
    }
    d->imu_queued = false;
    d->imu_streaming = false;  // The cancel stopped the background reads.
    d->imu_paused = true;
    return true;
  }
  if (!d->imu_paused && !d->imu_pause_requested) {
    return true;
  }
  if (!d->imu_paused && !d->io.imu_cancel(d->io.context)) {
    return false;
  }
  Lsm6dsv16x imu;
  GyroCal calibration;
  if (!Lsm6dsv16xInit(&imu, &d->config.imu) || !Lsm6dsv16xStart(&imu, now) ||
      !GyroCalInit(&calibration, &d->config.calibration)) {
    return false;
  }
  d->imu = imu;
  d->calibration = calibration;
  d->imu_paused = d->imu_pause_requested = d->imu_queued = false;
  d->imu_streaming = false;
  d->snapshot.imu = (ImuSnapshot){0};
  d->snapshot.imu_status = d->imu.status;
  d->snapshot.imu_fault = d->imu.fault;
  d->snapshot.imu_no_sample_only = Lsm6dsv16xNoSampleOnly(&d->imu);
  d->snapshot.imu_stalled = Lsm6dsv16xStalled(&d->imu);
  d->snapshot.calibration = d->calibration.state;
  d->snapshot.corrected_valid = false;
  memset(d->snapshot.corrected_gyro_rad_s, 0,
         sizeof(d->snapshot.corrected_gyro_rad_s));
  PanelAttitudeReset(&d->attitude);
  d->snapshot.attitude = PanelAttitudeSnapshot(&d->attitude);
  d->attitude_generation = 0;
  d->now_us = now;
  return true;
}

// Idle (no run has asked for a calibration yet) shows Init, not the
// "keep still" screen of a calibration in progress; the attitude pages need
// Ready.
static void CalibrationView(GyroCalState state, PanelViewData* view) {
  view->mode = state == kGyroCalReady    ? kPanelViewRunning
               : state == kGyroCalFailed ? kPanelViewError
               : state == kGyroCalIdle   ? kPanelViewInit
                                         : kPanelViewCalibrating;
  view->error =
      state == kGyroCalFailed ? kPanelErrorCalibration : kPanelErrorNone;
}

// From reset, with the first frame sent in full.
static void OledBegin(DeviceRuntime* d, uint64_t now) {
  d->oled_pending = false;
  d->oled_phase = kResetLow;
  d->oled_address = 0x3c;
  d->oled_since_us = d->frame_since_us = now;
  d->frame_offset = 0;
  d->text_dirty = true;
  d->oled_fault_seen = false;
  d->snapshot.oled_status = kDeviceOledStarting;
  d->snapshot.oled_updated_us = 0;
  d->io.oled_reset(d->io.context, false);
}

bool DeviceRuntimeSetMaintenancePaused(DeviceRuntime* d, bool paused,
                                       uint64_t now) {
  if (!d || !d->initialized || now < d->now_us) {
    return false;
  }
  if (paused) {
    if (d->maintenance_paused) {
      return true;
    }
    if (!d->maintenance_pause_requested &&
        d->snapshot.oled_status != kDeviceOledReady) {
      return false;
    }
    const bool imu_done = DeviceRuntimeSetImuPaused(d, true, now);
    if (!d->imu_pause_requested && !d->imu_paused) {
      return false;
    }
    d->maintenance_pause_requested = true;
    const bool oled_done = d->io.oled_cancel(d->io.context);
    if (oled_done) {
      d->oled_pending = false;
    }
    if (!imu_done || !oled_done) {
      return false;
    }
    d->maintenance_paused = true;
    return true;
  }
  if (!d->maintenance_pause_requested && !d->maintenance_paused) {
    return true;
  }
  if (!d->maintenance_paused && !d->io.oled_cancel(d->io.context)) {
    return false;
  }
  if (!DeviceRuntimeSetImuPaused(d, false, now)) {
    return false;
  }
  OledBegin(d, now);
  d->maintenance_pause_requested = d->maintenance_paused = false;
  d->now_us = now;
  return true;
}

enum { kOledPageBytes = 96, kOledFullRefreshUs = 5000000 };

static void OledComplete(DeviceRuntime* d, bool ok, uint64_t now) {
  d->oled_since_us = now;
  if (!ok) {
    if (d->oled_phase == kProbe && d->oled_address == 0x3c) {
      d->oled_address = 0x3d;
      return;
    }
    d->snapshot.oled_status = kDeviceOledFault;
    return;
  }
  if (d->oled_phase == kProbe) {
    d->oled_phase = kSetup;
  } else if (d->oled_phase == kSetup) {
    d->oled_phase = kDisplayOn;
  } else if (d->oled_phase == kDisplayOn) {
    d->snapshot.oled_status = kDeviceOledReady;
    d->oled_phase = kIdle;
    d->frame_valid = false;
    d->frame_since_us = now >= 200000 ? now - 200000 : 0;
  } else if (d->oled_phase == kWindow) {
    d->oled_phase = kPixels;
  } else if (d->oled_phase == kPixels) {
    d->frame_offset = (uint16_t)(d->frame_offset + 24U);
    if (d->frame_offset == d->frame_end) {
      ++d->snapshot.oled_generation;
      d->snapshot.oled_updated_us = now;
      d->oled_phase = kIdle;
    }
  }
}

static void OledStep(DeviceRuntime* d, uint64_t now) {
  uint64_t token;
  bool ok;
  if (d->io.oled_take(d->io.context, &token, &ok) && d->oled_pending &&
      token == d->oled_token) {
    d->oled_pending = false;
    if (now - d->oled_issued_us >= d->config.oled_timeout_us) {
      ok = false;
    }
    OledComplete(d, ok, now);
  }
  if (d->oled_pending && now - d->oled_issued_us >= d->config.oled_timeout_us) {
    d->snapshot.oled_status = kDeviceOledFault;
    if (d->io.oled_cancel(d->io.context)) {
      d->oled_pending = false;
    }
  }
  if (d->snapshot.oled_status == kDeviceOledFault && !d->oled_pending &&
      d->config.oled_restart_delay_us != 0) {
    if (!d->oled_fault_seen) {
      d->oled_fault_seen = true;
      d->oled_fault_us = now;
    } else if (now - d->oled_fault_us >= d->config.oled_restart_delay_us) {
      OledBegin(d, now);
      ++d->snapshot.oled_restarts;
    }
  }
  if (d->snapshot.oled_status == kDeviceOledFault || d->oled_pending) {
    return;
  }
  if (d->oled_phase == kResetLow && now - d->oled_since_us >= 2000) {
    d->io.oled_reset(d->io.context, true);
    d->oled_since_us = now;
    d->oled_phase = kResetHigh;
  }
  if (d->oled_phase == kResetHigh && now - d->oled_since_us >= 2000) {
    d->oled_phase = kProbe;
    d->oled_since_us = now;
  }
  if (d->oled_phase == kIdle &&
      (d->text_dirty || now - d->frame_since_us >= 200000)) {
    uint8_t next[sizeof(d->frame)];
    if (d->external_panel) {
      if (!d->panel_pending) {
        return;
      }
      memcpy(next, d->panel_frame.pixels, sizeof(next));
      d->panel_pending = false;
      d->text_dirty = false;
    } else {
      PanelViewData view = {0};
      CalibrationView(d->snapshot.calibration, &view);
      if (d->snapshot.imu_status == kLsm6dsv16xFaulted) {
        view.mode = kPanelViewError;
        switch (d->snapshot.imu_fault) {
          case kLsm6dsv16xIdentityFault:
            view.error = kPanelErrorImuId;
            break;
          case kLsm6dsv16xReadbackFault:
            view.error = kPanelErrorImuConfig;
            break;
          case kLsm6dsv16xTransferTimeout:
          case kLsm6dsv16xStartupTimeout:
          case kLsm6dsv16xSampleTimeout:
            view.error = kPanelErrorImuTimeout;
            break;
          default:
            view.error = kPanelErrorImuTransfer;
            break;
        }
      }
      d->snapshot.panel_mode = view.mode;
      d->snapshot.panel_error = view.error;
      view.page = (uint8_t)((now / 2000000U) % kPanelPageCount);
      for (size_t i = 0; i < 3; ++i) {
        view.accel_g[i] = d->snapshot.imu.accel.value[i] / 9.80665f;
        view.gyro_dps[i] = d->snapshot.corrected_gyro_rad_s[i] * 57.2957795f;
      }
      view.roll_deg = d->snapshot.attitude.roll_deg;
      view.pitch_deg = d->snapshot.attitude.pitch_deg;
      view.yaw_deg = d->snapshot.attitude.yaw_deg;
      view.attitude_valid = d->snapshot.attitude.valid;
      char rows[2][kPanelRowBytes];
      PanelViewText(&view, rows);
      if (d->text_override) {
        memcpy(rows, d->text_rows, sizeof(rows));
      }
      d->text_dirty = false;
      const char* text[2] = {rows[0], rows[1]};
      (void)PanelViewRender(text, next, sizeof(next));
    }
    const bool full =
        !d->frame_valid || now - d->frame_full_us >= kOledFullRefreshUs;
    const bool top = full || memcmp(next, d->frame, kOledPageBytes) != 0;
    const bool bottom = full || memcmp(next + kOledPageBytes,
                                       d->frame + kOledPageBytes,
                                       kOledPageBytes) != 0;
    memcpy(d->frame, next, sizeof(d->frame));
    d->frame_since_us = now;
    if (full) {
      d->frame_valid = true;
      d->frame_full_us = now;
    }
    if (!top && !bottom) {
      // The panel already shows this frame: nothing goes on the bus.
      ++d->snapshot.oled_generation;
      d->snapshot.oled_updated_us = now;
      return;
    }
    d->frame_offset = top ? 0U : kOledPageBytes;
    d->frame_end = bottom ? 2U * kOledPageBytes : kOledPageBytes;
    d->oled_since_us = now;
    d->oled_phase = kWindow;
  }
  const uint8_t window[] = {0,    0x21,
                            0,    95,
                            0x22, (uint8_t)(d->frame_offset / kOledPageBytes),
                            (uint8_t)(d->frame_end / kOledPageBytes - 1U)};
  const uint8_t on[] = {0, 0xaf};
  uint8_t pixels[25] = {0x40};
  const uint8_t* bytes = NULL;
  size_t size = 0;
  if (d->oled_phase == kSetup) {
    bytes = kSetupBytes;
    size = sizeof(kSetupBytes);
  } else if (d->oled_phase == kDisplayOn) {
    bytes = on;
    size = sizeof(on);
  } else if (d->oled_phase == kWindow) {
    bytes = window;
    size = sizeof(window);
  } else if (d->oled_phase == kPixels) {
    memcpy(pixels + 1, d->frame + d->frame_offset, 24);
    bytes = pixels;
    size = sizeof(pixels);
  } else if (d->oled_phase != kProbe) {
    return;
  }
  if (d->oled_token == UINT64_MAX) {
    d->snapshot.oled_status = kDeviceOledFault;
    return;
  }
  if (now - d->oled_since_us >= d->config.oled_timeout_us) {
    d->snapshot.oled_status = kDeviceOledFault;
    return;
  }
  if (d->io.oled_submit(d->io.context, d->oled_token + 1, d->oled_address,
                        d->oled_phase == kProbe, bytes, size)) {
    ++d->oled_token;
    d->oled_issued_us = now;
    d->oled_pending = true;
  }
}

enum { kImuViewRefreshUs = 500, kOledBusyWakeUs = 200 };

static void RuntimeStep(DeviceRuntime* d, uint64_t now, bool disabled,
                        float left, float right, bool compute_panel) {
  if (!d || !d->initialized || now < d->now_us) {
    return;
  }
  d->now_us = now;
  if (d->maintenance_pause_requested || d->maintenance_paused) {
    d->snapshot.published_us = now;
    return;
  }
  if (!d->imu_pause_requested && !d->imu_paused) {
    uint64_t token;
    bool ok;
    uint8_t rx[13] = {0};
    size_t size = sizeof(rx);
    if (d->imu_streaming) {
      DeviceImuFrame frame = {0};
      if (d->io.imu_frame(d->io.context, &frame)) {
        Lsm6dsv16xStreamDropped(&d->imu, frame.failed_reads);
        if (frame.has_data) {
          (void)Lsm6dsv16xAcceptFrame(&d->imu, now, frame.received_us,
                                      frame.data, sizeof(frame.data));
        }
      }
    }
    if (d->io.imu_take(d->io.context, &token, &ok, rx, &size)) {
      (void)Lsm6dsv16xComplete(&d->imu, token, now, ok, rx, size);
    }
    if (!d->imu_queued) {
      d->imu_queued = Lsm6dsv16xPoll(
          &d->imu, now,
          !d->io.imu_available || d->io.imu_available(d->io.context),
          &d->imu_request);
    } else {
      (void)Lsm6dsv16xPoll(&d->imu, now, false, NULL);
    }
    if ((d->imu.status == kLsm6dsv16xFaulted || d->imu.drain) &&
        d->imu.pending) {
      if (d->io.imu_cancel(d->io.context)) {
        (void)Lsm6dsv16xComplete(&d->imu, d->imu.token, now, false, NULL, 0);
        d->imu_queued = false;
      }
    } else if (d->imu_queued &&
               d->io.imu_submit(d->io.context, &d->imu_request)) {
      d->imu_queued = false;
    }
    // Background reads only while the driver is ready for them: a fault or
    // restart stops them before any startup transfer is submitted.
    if (d->config.imu.stream_frames) {
      const bool stream = Lsm6dsv16xStreaming(&d->imu);
      if (stream != d->imu_streaming &&
          d->io.imu_stream(d->io.context, stream)) {
        d->imu_streaming = stream;
      }
    }
    if (d->imu.status != kLsm6dsv16xFaulted) {
      d->imu_fault_seen = false;
    } else if (d->config.imu_restart_delay_us != 0 && !d->imu.pending) {
      if (!d->imu_fault_seen) {
        d->imu_fault_seen = true;
        d->imu_fault_us = now;
        d->snapshot.imu_last_fault = d->imu.fault;
      } else if (now - d->imu_fault_us >= d->config.imu_restart_delay_us &&
                 Lsm6dsv16xStart(&d->imu, now)) {
        ++d->snapshot.imu_restarts;
        d->imu_fault_seen = false;
      }
    }
    d->snapshot.imu_dropped_reads = d->imu.dropped_reads;
    d->snapshot.imu_status = d->imu.status;
    d->snapshot.imu_fault = d->imu.fault;
    d->snapshot.imu_no_sample_only = Lsm6dsv16xNoSampleOnly(&d->imu);
    d->snapshot.imu_stalled = Lsm6dsv16xStalled(&d->imu);
    // Nothing below changes without a new sample except the freshness flags
    // and the calibration's stationary and timeout checks, which may lag by
    // the refresh time. The panel path keeps running on every step.
    const uint32_t gyro_generation = d->imu.latest.latest.gyro.generation;
    const uint32_t accel_generation = d->imu.latest.latest.accel.generation;
    if (compute_panel || gyro_generation != d->imu_view_gyro ||
        accel_generation != d->imu_view_accel ||
        now - d->imu_view_us >= kImuViewRefreshUs) {
      d->imu_view_gyro = gyro_generation;
      d->imu_view_accel = accel_generation;
      d->imu_view_us = now;
      (void)Lsm6dsv16xSnapshot(&d->imu, now, d->config.max_imu_age_us,
                               &d->snapshot.imu);
      GyroCalInput input = {
          .valid = d->snapshot.imu.accel.valid && d->snapshot.imu.gyro.valid,
          .drive_disabled = disabled,
          .left_speed_m_s = left,
          .right_speed_m_s = right,
          .captured_us = d->snapshot.imu.gyro.received_us,
          .generation = d->snapshot.imu.gyro.generation};
      memcpy(input.accel_m_s2, d->snapshot.imu.accel.value,
             sizeof(input.accel_m_s2));
      memcpy(input.gyro_rad_s, d->snapshot.imu.gyro.value,
             sizeof(input.gyro_rad_s));
      d->snapshot.calibration = GyroCalStep(&d->calibration, &input, now);
      d->snapshot.corrected_valid =
          input.valid && GyroCalCorrect(&d->calibration, input.gyro_rad_s,
                                        d->snapshot.corrected_gyro_rad_s);
      if (!d->snapshot.corrected_valid) {
        memset(d->snapshot.corrected_gyro_rad_s, 0,
               sizeof(d->snapshot.corrected_gyro_rad_s));
      }
      if (compute_panel) {
        if (!d->snapshot.corrected_valid) {
          PanelAttitudeReset(&d->attitude);
        } else if (d->attitude_generation != input.generation) {
          PanelAttitudeInput attitude = {.valid = true,
                                         .captured_us = input.captured_us};
          for (size_t i = 0; i < 3; ++i) {
            attitude.accel_g[i] = input.accel_m_s2[i] / 9.80665f;
            attitude.gyro_dps[i] =
                d->snapshot.corrected_gyro_rad_s[i] * 57.2957795f;
          }
          PanelAttitudeUpdate(&d->attitude, &attitude, d->config.max_imu_age_us);
          d->attitude_generation = input.generation;
        }
        d->snapshot.attitude = PanelAttitudeSnapshot(&d->attitude);
      }
    }
  }
  OledStep(d, now);
  d->snapshot.published_us = now;
}

uint32_t DeviceRuntimeNextWakeUs(const DeviceRuntime* d, uint64_t now,
                                 uint32_t limit_us) {
  uint32_t next = limit_us;
  if (d == NULL || !d->initialized) {
    return next;
  }
  if (d->imu_queued) {
    return 0;
  }
  if (!d->imu_pause_requested && !d->imu_paused && !d->imu.pending) {
    uint32_t imu = Lsm6dsv16xNextPollUs(&d->imu, now);
    if (d->imu.status == kLsm6dsv16xFaulted &&
        d->config.imu_restart_delay_us != 0) {
      // The restart wait; the first step after the fault records its time.
      const uint64_t elapsed = d->imu_fault_seen ? now - d->imu_fault_us : 0;
      imu = !d->imu_fault_seen || elapsed >= d->config.imu_restart_delay_us
                ? 0U
                : (uint32_t)(d->config.imu_restart_delay_us - elapsed);
    }
    if (imu < next) {
      next = imu;
    }
  }
  // The OLED transfers run on DMA; a few checks per transfer are enough.
  if (d->snapshot.oled_status == kDeviceOledFault && !d->oled_pending) {
    // Nothing to do until the restart, if there is one.
    if (d->config.oled_restart_delay_us != 0) {
      const uint64_t elapsed = d->oled_fault_seen ? now - d->oled_fault_us : 0;
      const uint64_t delay = d->config.oled_restart_delay_us;
      const uint32_t oled = !d->oled_fault_seen || elapsed >= delay
                                ? 0U
                                : (uint32_t)(delay - elapsed);
      if (oled < next) {
        next = oled;
      }
    }
  } else if ((d->oled_pending || d->oled_phase != kIdle) &&
             next > kOledBusyWakeUs) {
    next = kOledBusyWakeUs;
  }
  return next;
}

void DeviceRuntimeStep(DeviceRuntime* d, uint64_t now, bool disabled,
                       float left, float right) {
  RuntimeStep(d, now, disabled, left, right, true);
}

void DeviceRuntimeSensorStep(DeviceRuntime* d, uint64_t now, bool disabled,
                             float left, float right) {
  RuntimeStep(d, now, disabled, left, right, false);
}

void DeviceRuntimeUseExternalPanel(DeviceRuntime* d) {
  if (d && d->initialized) {
    d->external_panel = true;
  }
}

void DeviceRuntimeSetPanel(DeviceRuntime* d, const DevicePanelFrame* frame) {
  if (!d || !d->initialized || !d->external_panel || !frame) {
    return;
  }
  d->panel_frame = *frame;
  d->panel_pending = true;
  d->text_dirty = true;
  d->snapshot.attitude = frame->attitude;
  d->snapshot.panel_mode = frame->mode;
  d->snapshot.panel_error = frame->error;
}

void DevicePanelCompute(DevicePanelState* state, const DeviceSnapshot* source,
                        uint64_t max_gap_us, uint64_t now,
                        const char rows_override[2][kPanelRowBytes],
                        DevicePanelFrame* out) {
  if (!state || !source || !out) {
    return;
  }
  if (!source->corrected_valid) {
    PanelAttitudeReset(&state->attitude);
    state->generation = 0;
  } else if (state->generation != source->imu.gyro.generation) {
    PanelAttitudeInput input = {.valid = true,
                                .captured_us = source->imu.gyro.received_us};
    for (size_t i = 0; i < 3; ++i) {
      input.accel_g[i] = source->imu.accel.value[i] / 9.80665f;
      input.gyro_dps[i] = source->corrected_gyro_rad_s[i] * 57.2957795f;
    }
    PanelAttitudeUpdate(&state->attitude, &input, max_gap_us);
    state->generation = source->imu.gyro.generation;
  }
  DeviceSnapshot snapshot = *source;
  snapshot.attitude = PanelAttitudeSnapshot(&state->attitude);
  out->attitude = snapshot.attitude;
  PanelViewData view = {0};
  CalibrationView(snapshot.calibration, &view);
  if (snapshot.imu_status == kLsm6dsv16xFaulted) {
    view.mode = kPanelViewError;
    switch (snapshot.imu_fault) {
      case kLsm6dsv16xIdentityFault:
        view.error = kPanelErrorImuId;
        break;
      case kLsm6dsv16xReadbackFault:
        view.error = kPanelErrorImuConfig;
        break;
      case kLsm6dsv16xTransferTimeout:
      case kLsm6dsv16xStartupTimeout:
      case kLsm6dsv16xSampleTimeout:
        view.error = kPanelErrorImuTimeout;
        break;
      default:
        view.error = kPanelErrorImuTransfer;
        break;
    }
  }
  out->mode = view.mode;
  out->error = view.error;
  view.page = (uint8_t)((now / 2000000U) % kPanelPageCount);
  for (size_t i = 0; i < 3; ++i) {
    view.accel_g[i] = snapshot.imu.accel.value[i] / 9.80665f;
    view.gyro_dps[i] = snapshot.corrected_gyro_rad_s[i] * 57.2957795f;
  }
  view.roll_deg = snapshot.attitude.roll_deg;
  view.pitch_deg = snapshot.attitude.pitch_deg;
  view.yaw_deg = snapshot.attitude.yaw_deg;
  view.attitude_valid = snapshot.attitude.valid;
  char rows[2][kPanelRowBytes];
  PanelViewText(&view, rows);
  if (rows_override) {
    memcpy(rows, rows_override, sizeof(rows));
    rows[0][kPanelRowChars] = rows[1][kPanelRowChars] = '\0';
  }
  const char* text[2] = {rows[0], rows[1]};
  (void)PanelViewRender(text, out->pixels, sizeof(out->pixels));
}

bool DeviceRuntimeSnapshot(const DeviceRuntime* d, DeviceSnapshot* out) {
  if (!d || !d->initialized || !out) {
    return false;
  }
  *out = d->snapshot;
  return true;
}

void DeviceRuntimeSetText(DeviceRuntime* d,
                          const char rows[2][kPanelRowBytes]) {
  if (d == NULL || !d->initialized) {
    return;
  }
  if (rows == NULL) {
    d->text_dirty = d->text_override;
    d->text_override = false;
    return;
  }
  char next[2][kPanelRowBytes] = {{0}};
  for (size_t row = 0; row < 2; ++row) {
    for (size_t col = 0; col < kPanelRowChars && rows[row][col] != '\0';
         ++col) {
      next[row][col] = rows[row][col];
    }
  }
  if (!d->text_override || memcmp(next, d->text_rows, sizeof(next)) != 0) {
    memcpy(d->text_rows, next, sizeof(next));
    d->text_override = true;
    d->text_dirty = true;
  }
}

bool DeviceRuntimeRestartGyro(DeviceRuntime* d, uint64_t now_us) {
  if (d == NULL || !d->initialized || now_us < d->now_us ||
      d->imu_pause_requested || d->imu_paused) {
    return false;
  }
  if (!GyroCalStart(&d->calibration, now_us)) {
    return false;
  }
  d->snapshot.calibration = d->calibration.state;
  d->snapshot.corrected_valid = false;
  memset(d->snapshot.corrected_gyro_rad_s, 0,
         sizeof(d->snapshot.corrected_gyro_rad_s));
  PanelAttitudeReset(&d->attitude);
  d->snapshot.attitude = PanelAttitudeSnapshot(&d->attitude);
  d->attitude_generation = 0;
  return true;
}
