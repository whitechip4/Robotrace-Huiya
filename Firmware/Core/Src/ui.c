#include "ui.h"

#include <stddef.h>
#include <string.h>

void UiSoundInit(UiSound* sound) {
  if (sound) {
    *sound = (UiSound){0};
    SoundPlayerInit(&sound->player);
  }
}
uint32_t UiSoundStep(UiSound* s, SoundId ordinary_request, uint32_t nonce,
                     bool warning_start, bool battery_alarm, uint32_t now,
                     bool enabled, uint32_t* ack) {
  if (ack) {
    *ack = 0;
  }
  if (!s) {
    return 0;
  }
  s->ordinary_dropped = false;
  if (!enabled) {
    // A sensor/fan fault suppresses ordinary/start sounds, but cannot silence
    // an independently confirmed fresh low-voltage warning.
    ordinary_request = kSoundNone;
    warning_start = false;
    if (!s->battery_notice) {
      (void)SoundPlayerStep(&s->player, kSoundNone, now, false);
    }
    s->motor_notice = false;
    if (!battery_alarm) {
      s->battery_notice = s->have_alarm = false;
      return SoundPlayerStep(&s->player, kSoundNone, now, false);
    }
  }
  if (!battery_alarm) {
    if (s->battery_notice) {
      (void)SoundPlayerStep(&s->player, kSoundNone, now, false);
      s->battery_notice = false;
    }
    s->have_alarm = false;
  }
  SoundId request = kSoundNone;
  const bool new_motor_notice =
      warning_start && nonce != 0U && nonce != s->last_motor_nonce;
  if (new_motor_notice) {
    request = kSoundConfirm;
    s->last_motor_nonce = nonce;
    s->motor_notice = true;
    s->battery_notice = false;
  } else if (!s->motor_notice) {
    if (battery_alarm && !s->battery_notice &&
        (!s->have_alarm || (uint32_t)(now - s->last_alarm_ms) >= 2000U)) {
      request = kSoundBatteryWarning;
      s->battery_notice = s->have_alarm = true;
      s->last_alarm_ms = now;
    } else if (!s->battery_notice) {
      request = ordinary_request;
    }
  }
  s->ordinary_dropped =
      ordinary_request != kSoundNone && request != ordinary_request;
  const uint32_t hz = SoundPlayerStep(&s->player, request, now, true);
  if (new_motor_notice && hz != 0U && ack) {
    *ack = nonce;
  }
  if (s->player.current == kSoundNone) {
    s->motor_notice = s->battery_notice = false;
  }
  return hz;
}

// Initial acceptance thresholds for Function testing, subject to real optics.
static const LineCalConfig kLineConfig = {
    .min_span = 64, .min_pairs = 8, .max_age_us = 400000};
static const float kMonitorMaximum = 200.0f;

bool UiInit(Ui* ui, uint32_t now_ms, bool pressed) {
  if (ui == NULL) {
    return false;
  }
  memset(ui, 0, sizeof(*ui));
  OperationInit(&ui->operation, now_ms, pressed);
  return LineCalInit(&ui->calibration, &kLineConfig);
}

const OperationResult* UiStep(Ui* ui, const UiInput* input, uint32_t now_ms,
                              uint32_t now_us) {
  if (ui == NULL || input == NULL) {
    return NULL;
  }
  if (ui->calibration.active && input->optical != NULL &&
      (!ui->have_generation ||
       ui->last_generation != input->optical->generation)) {
    ui->have_generation = true;
    ui->last_generation = input->optical->generation;
    if (LineCalPush(&ui->calibration, &ui->partial, input->optical, now_us)) {
      ui->last_pair_us = input->optical->completed_us;
    }
  }
  // Only a motor status published for a bench command can adopt these controls.
  // A RunBoard Done can be newer than the last active motor status.
  if (input->motor_bench_active && !input->run_active &&
#if HUIYA_TUNING_ENABLED
      ui->operation.result.state != kOperationTuningArm &&
      ui->operation.result.state != kOperationTuningMove &&
#endif
      ui->operation.result.state != kOperationMotorBench) {
    ui->operation.result.state = kOperationMotorBench;
    ui->operation.result.motor_side =
        input->motor_requested_mask == 3U ? 2U : input->motor_side;
    ui->operation.result.motor_run = !input->motor_calibration_only;
    ui->operation.motor_started = true;
    ui->operation.motor_armed = false;
    ui->operation.long_consumed = true;
  }
  if (input->maintenance.busy && input->maintenance.operation >= 7U &&
      (ui->operation.result.state != kOperationMotorMaintenance ||
       ui->operation.result.motor_maintenance_action !=
           input->maintenance.operation ||
       ui->operation.result.motor_side != input->maintenance.side ||
       (ui->operation.maintenance_seen &&
        ui->operation.maintenance_nonce != input->maintenance.command_nonce))) {
    ui->operation.startup_restore = false;
    ui->operation.settings_context = false;
    ui->operation.result.state = kOperationMotorMaintenance;
    ui->operation.result.motor_maintenance_action =
        (uint8_t)input->maintenance.operation;
    ui->operation.result.motor_side = (uint8_t)input->maintenance.side;
    ui->operation.motor_started = true;
    ui->operation.motor_armed = false;
    ui->operation.long_consumed = true;
    ui->operation.maintenance_seen = true;
    ui->operation.maintenance_nonce = input->maintenance.command_nonce;
  }
  OperationInput state = {
      .maintenance = input->maintenance,
      .primary = input->primary,
      .raw_pressed = input->pressed,
      .run_active = input->run_active,
      .sound_dropped = input->sound_dropped,
      .marker_mirror = input->marker_mirror,
      .motor_active = input->motor_active,
      .motor_calibration_available = {input->motor_calibration_available[0],
                                      input->motor_calibration_available[1]},
      .motor_speed_rad_s = input->motor_speed_rad_s,
      .motor_speed_lr = {input->motor_speed_lr[0], input->motor_speed_lr[1]},
      .motor_iq_lr = {input->motor_iq_lr[0], input->motor_iq_lr[1]},
      .motor_requested_mask = input->motor_requested_mask,
      .motor_forward_sign = {input->motor_forward_sign[0],
                             input->motor_forward_sign[1]},
      .motor_iq_a = input->motor_iq_a,
      .motor_calibration_only = input->motor_calibration_only,
      .motor_angle_done = input->motor_angle_done,
      .motor_angle_passed = input->motor_angle_passed,
      .motor_angle_completed = input->motor_angle_completed,
      .motor_angle_quality = input->motor_angle_quality,
      .motor_calibrated = input->motor_calibrated,
      .motor_foc = input->motor_foc,
      .motor_phase = input->motor_phase,
      .motor_fault = input->motor_fault,
      .line_ready =
          ui->calibration.valid_count == kSensorChannels &&
          ui->calibration.pair_count >= kLineConfig.min_pairs &&
          (uint32_t)(now_us - ui->last_pair_us) <= kLineConfig.max_age_us,
      // what was read so far, also beside a saturated marker point.
      .line_valid_count = (uint8_t)ui->partial.valid_count,
      .line_samples = ui->partial.pair_count,
      .line_usable =
          LineCalLineUsable(&ui->calibration, &ui->partial) &&
          (uint32_t)(now_us - ui->partial.last_us) <= kLineConfig.max_age_us,
      .line_low_mask = LineCalLowMask(&ui->calibration, &ui->partial),
      .line_typical_mask = LineCalTypicalMask(&ui->calibration, &ui->partial),
      .gyro_ready = input->gyro_ready,
      .gyro_failed = input->gyro_failed,
      .peripheral_ready = input->peripheral_ready,
      .peripheral_fault = input->peripheral_fault,
      .optical_valid = input->optical != NULL &&
                       (uint32_t)(now_us - input->optical->completed_us) <=
                           kLineConfig.max_age_us};
#if HUIYA_TUNING_ENABLED
  state.tune = input->tune;
#endif
  if (state.optical_valid) {
    for (size_t i = 0; i < kSensorChannels; ++i) {
      if (input->optical->on[i] >= 4095 || input->optical->off[i] >= 4095) {
        state.optical_saturated |= UINT32_C(1) << i;
      }
      state.optical_delta[i] =
          (int32_t)input->optical->on[i] - (int32_t)input->optical->off[i];
    }
    float normalized[kSensorChannels];
    state.optical_normalized =
        state.optical_valid &&
        LineCalLineStrength(&ui->calibration, input->optical,
                            ui->operation.result.black_line, normalized);
    if (state.optical_normalized) {
      for (size_t i = 0; i < kSensorChannels; ++i) {
        state.optical_level[i] =
            (uint16_t)(normalized[i] * kMonitorMaximum + 0.5f);
      }
    }
  }
  const OperationResult* result = OperationStep(&ui->operation, &state, now_ms);
  ui->operation.result.motor_warning_start = false;
  if (input->motor_warning_nonce != 0U &&
      input->motor_warning_nonce != ui->last_motor_warning_nonce) {
    // The backend holds both bridges inhibited until the board has actually
    // started this existing sound and acknowledged its matching nonce.
    ui->last_motor_warning_nonce = input->motor_warning_nonce;
    ui->operation.result.motor_warning_start = true;
    ui->operation.result.sound_request = kSoundConfirm;
  }
  if (result->line_backup) {
    ui->held_calibration = ui->calibration;
  }
  if (result->line_begin) {
    LineCalBegin(&ui->calibration, &ui->partial, now_us);
    ui->have_generation = false;
  }
  if (result->line_finish) {
    const bool finished = LineCalFinish(&ui->calibration);
    // with a low point nothing can run on it until
    // the operator has chosen. The capture is frozen meanwhile.
    ui->calibration.ready =
        finished && state.line_ready && state.line_low_mask == 0U;
  }
  if (result->line_accept) {
    (void)LineCalAcceptLow(&ui->calibration, &ui->partial);
  }
  if (result->line_cancel) {
    LineCalCancel(&ui->calibration);
  }
  if (result->line_restore) {
    // an aborted Settings "Line cal" keeps the held values.
    ui->calibration = ui->held_calibration;
  }
  return result;
}
