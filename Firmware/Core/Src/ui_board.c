#include "ui_board.h"

#include <stdio.h>
#include <string.h>

#include "app_board.h"
#include "battery_notice.h"
#include "doctor_board.h"
#include "fan_board.h"
#include "fast_code.h"
#include "main.h"
#include "motor_board.h"
#include "planner_job.h"
#include "runtime_board.h"
#include "sound_player.h"
#include "uart_runtime.h"
#include "watchdog_board.h"
#if HUIYA_TUNING_ENABLED
#include "tune_board.h"
#include "tune_run.h"
#else
#include "run_board.h"
// the menu takes the plan's state by value.
_Static_assert((int)kOperationPlanIdle == (int)kRunBoardPlanIdle &&
                   (int)kOperationPlanBuilding == (int)kRunBoardPlanBuilding &&
                   (int)kOperationPlanReady == (int)kRunBoardPlanReady &&
                   (int)kOperationPlanInUse == (int)kRunBoardPlanInUse &&
                   (int)kOperationPlanNoRecord == (int)kRunBoardPlanNoRecord &&
                   (int)kOperationPlanParams == (int)kRunBoardPlanParams &&
                   (int)kOperationPlanRefused == (int)kRunBoardPlanRefused,
               "plan states");
_Static_assert((int)kOperationPlanFailNone == (int)kRunBoardPlanFailNone &&
                   (int)kOperationPlanFailSpeed ==
                       (int)kRunBoardPlanFailSpeed &&
                   (int)kOperationPlanFailPath == (int)kRunBoardPlanFailPath &&
                   (int)kOperationPlanFailDensity ==
                       (int)kRunBoardPlanFailDensity,
               "plan refusals");
_Static_assert((int)kOperationRejectOptics == (int)kRunBoardArmOptics,
               "arm refusals");
// the menu takes the Flash record's state by value.
_Static_assert((int)kOperationFlashUnknown == (int)kRecordFlashUnknown &&
                   (int)kOperationFlashNone == (int)kRecordFlashNone &&
                   (int)kOperationFlashValid == (int)kRecordFlashValid,
               "flash contents");
_Static_assert((int)kOperationFlashOpNone == (int)kRecordFlashOpNone &&
                   (int)kOperationFlashOpInspect ==
                       (int)kRecordFlashOpInspect &&
                   (int)kOperationFlashOpSave == (int)kRecordFlashOpSave &&
                   (int)kOperationFlashOpLoad == (int)kRecordFlashOpLoad,
               "flash ops");
_Static_assert(
    (int)kOperationFlashAnswerStarted == (int)kRunBoardRecordFlashStarted + 1 &&
        (int)kOperationFlashAnswerSame == (int)kRunBoardRecordFlashSame + 1 &&
        (int)kOperationFlashAnswerNoRecord ==
            (int)kRunBoardRecordFlashNoRecord + 1 &&
        (int)kOperationFlashAnswerBusy == (int)kRunBoardRecordFlashBusy + 1 &&
        (int)kOperationFlashAnswerRefused ==
            (int)kRunBoardRecordFlashRefused + 1,
    "flash answers");
_Static_assert((int)kOperationFlashReasonOk == (int)kRouteStoreOk &&
                   (int)kOperationFlashReasonNone == (int)kRouteStoreNone &&
                   (int)kOperationFlashReasonInterrupted ==
                       (int)kRouteStoreInterrupted,
               "flash reasons");
static uint8_t flash_answer;
static uint32_t flash_requests;
static OperationPrimary PrimaryView(bool start_ready) {
  RunBoardView v;
  RunBoardRead(&v);
  RunBoardPlanView plan;
  RunBoardPlanRead(&plan);
  uint8_t path_slots, advanced_slots;
  UartRuntimeSecondMethods(&path_slots, &advanced_slots);
  RunBoardRecordFlashView f;
  RunBoardRecordFlashRead(&f);
  const bool valid = f.available && f.flash.content == kRecordFlashValid;
  return (OperationPrimary){
      .flash_available = f.available,
      .flash_busy = f.available && f.flash.busy,
      .ram_in_flash = f.ram_in_flash,
      .save_pending = f.save_pending,
      .flash_content = (uint8_t)f.flash.content,
      .flash_op = (uint8_t)f.flash.op,
      .flash_answer = flash_answer,
      .flash_content_reason = (uint32_t)f.flash.content_reason,
      .flash_reason = (uint32_t)f.flash.reason,
      .flash_sector = f.flash.sector,
      .flash_points = valid ? f.flash.summary.point_count : 0U,
      .flash_record_id = valid ? f.flash.summary.record_id : 0U,
      .flash_start_goal_m = valid ? f.flash.summary.start_goal_m : 0.0f,
      .record_start_goal_m = v.record_start_goal_m,
      .crosses_before_start = v.marker_crosses_before_start,
      .flash_ended = f.flash.ended,
      .flash_requests = flash_requests,
      .ram_record_id = f.ram_record_id,
      .save_ended = f.flash.save_ended,
      .save_reason = (uint32_t)f.flash.save_reason,
      .save_record_id = f.flash.save_record_id,
      .load_ended = f.flash.load_ended,
      .load_reason = (uint32_t)f.flash.load_reason,
      .second_path_slots = path_slots,
      .second_advanced_slots = advanced_slots,
      .plan_advanced = plan.advanced,
      .second_advanced = v.second_advanced,
      .second_slot = v.second_slot,
      .marker_missing = v.marker_missing,
      .marker_typical = v.marker_typical,
      .enabled = true,
      .start_ready = start_ready,
      .inhibit_output =
          RunBoardOwnsMotor() ? v.inhibit_output : !HUIYA_FIRST_RUN_OUTPUT,
      .armed = v.state == kRunBoardArmed,
      .running = v.state == kRunBoardRunning,
      .done = v.state == kRunBoardDone,
      .braking =
          v.stop_state == kRunStopBraking || v.stop_state == kRunStopHolding,
      .normal = v.normal,
      .goal_stopped = v.goal_stopped,
      .reading = RunBoardRecordReading(),
      .blocked = UartRuntimeUiBlocked(),
      .returned = v.record.returned,
      .return_expired = v.record.return_expired,
      .readable = v.record.readable,
      .no_record = v.no_record,
      .second = v.second,
      .first_goal_skip = UartRuntimeGoalSkip(false),
      .phase = v.record.phase,
      .fail = v.record.fail,
      .generation = v.record.generation,
      .reject = v.last_arm,
      .request_reason = v.request_reason,
      .fault_reason = v.fault_reason,
      .off_reason = v.off_reason,
      .fault_code = v.step_fault.code,
      .points = v.points,
      .events = v.events,
      .intervals = v.intervals,
      .record_fault = v.record_fault,
      .point_overflow = v.record_fault == kRoutePointOverflow,
      .event_overflow = v.record_fault == kRouteEventOverflow,
      .record_id = v.record_id,
      .complete = v.record_complete,
      .exclusions_complete = v.exclusions_complete,
      .pair_repeats = v.pair_repeats,
      .pair_skips = v.pair_skips,
      .queue_high = v.queue_high,
      .control_us = v.control_max_us,
      .heat = {v.heat_max[0], v.heat_max[1]},
      .heat_warning = v.heat_warning,
      .plan_state = (uint32_t)plan.state,
      .plan_build_us = plan.build_us,
      .plan_phase = (uint8_t)plan.phase,
      .plan_phases = kPlannerJobPhases,
      .plan_passes = plan.passes,
      .plan_length_m = plan.length_m,
      .plan_predicted_s = plan.predicted_s,
      .plan_path = plan.path,
      .plan_slot = plan.slot,
      .plan_fail = (uint32_t)plan.fail,
      .second_path = v.second_path,
      .start_aligned = v.start_aligned,
      .path_counted_periods = v.path_counted_periods,
      .path_valid_periods = v.path_valid_periods,
      .path_fallbacks = v.path_fallbacks,
      .start_aligned_mm = v.start_aligned_mm};
}
#endif
#ifdef HUIYA_TIMING_PROFILE
#include "timing_profile.h"
#endif

static Ui ui HUIYA_SLOW_BSS;
static UiSound ui_sound HUIYA_SLOW_BSS;
static Battery battery HUIYA_SLOW_BSS;
static BatteryActiveAlarm active_alarm HUIYA_SLOW_BSS;
static BatteryNoticeView battery_view;
static BatterySample battery_sample;
#ifndef HUIYA_TIMING_PROFILE
static uint64_t battery_received_us;
#endif
static bool battery_received;
static RuntimeBoardStatus runtime HUIYA_SLOW_BSS;
static bool fan_failed;
volatile UiBoardStatus gUiBoardStatus;

#if HUIYA_TUNING_ENABLED
static TuneReject tune_reject;
static OperationTune TuneView(void) {
  OperationTune view = {.reject = (uint8_t)tune_reject};
  TuneRunStatus status;
  TuneRunRead(&status);
  view.runner_state = (uint8_t)status.state;
  view.reason = (uint8_t)status.reason;
  view.abnormal = status.abnormal;
  view.run_ms = status.run_ms;
  view.final_speed_mm_s = TuneLogScale(status.final_speed_m_s, 1000);
  view.max_error_mm_s = TuneLogScale(status.max_speed_error_m_s, 1000);
  view.step_us = gTuneRunMeasure.step_cycles_max / 280U;
  view.gap_us = gTuneRunMeasure.gap_cycles_max / 280U;
  uint32_t generation = 0, size = 0, crc = 0;
  view.log_present = TuneBoardLogInfo(&generation, &size, &crc);
  if (view.log_present) {
    view.log_generation = generation;
    view.log_records = TuneBoardLogRecords();  // The size includes the trailer.
  }
  view.log_reading = TuneBoardLogReading();
  view.distance_mm = UartRuntimeTuneDistanceMm();
  view.line_distance_mm = UartRuntimeTuneLineDistanceMm();
  view.param_valid = UartRuntimeTuneParamText(
      ui.operation.result.tune_param_index, view.param_name,
      sizeof(view.param_name), view.param_value, sizeof(view.param_value));
  return view;
}
#endif

bool UiBoardInit(uint32_t now_ms) {
  FanBoardInit();
  UiSoundInit(&ui_sound);
  AppBoardSetTone(0U);
  fan_failed = false;
  battery_received = false;
  battery_sample = (BatterySample){0};
  battery_view = (BatteryNoticeView){0};
  return BatteryNoticeInit(&battery) && BatteryActiveAlarmInit(&active_alarm) &&
         UiInit(&ui, now_ms, AppBoardPressed());
}

bool UiBoardRunCalibration(LineCal* calibration, bool* black_line) {
  if (calibration == NULL || black_line == NULL || !ui.calibration.ready ||
      ui.calibration.active) {
    return false;
  }
  *calibration = ui.calibration;
  *black_line = ui.operation.result.black_line;
  return true;
}

bool UiBoardCalibrationSummary(LineCalSummary* summary) {
  return LineCalSummarize(&ui.calibration, summary);
}

void UiBoardUartBlocked(void) {
#if !HUIYA_TUNING_ENABLED && HUIYA_ANCHOR_BEEP
  (void)RunBoardTakeAnchorSound();
#endif
#if !HUIYA_TUNING_ENABLED && HUIYA_SLOW_BEEP
  (void)RunBoardTakeSlowSound();
#endif
  static const char rows[2][kPanelRowBytes] = {"UART reading", "Wait"};
  RuntimeBoardSetUi(rows, false, false);
}

void UiBoardStep(uint32_t now_ms) {
  WatchdogResetRecord reset;
  uint32_t reset_flags;
  RuntimeBoardRead(&runtime);
  MotorBoardStatus motor;
  MotorBoardRead(&motor);
  const bool saving =
      motor.maintenance.busy && motor.maintenance.operation == 7U;
  // Sensors recover by themselves; only seconds of failed recovery reach the
  // operator. A stop for safety during recovery is the motor service's.
#if HUIYA_TUNING_ENABLED
  const bool failed = fan_failed || gDoctorBoard.doctor.fatal_mask != 0U;
  const bool run_owner = false;
#else
  // of the doctor's fatal items only the IMU refuses a
  // start; the others are recorded in gDoctorBoard and do not stop anything.
  // A run in progress is never cut by a fatal item (record only): the run's
  // own stops (line loss, wheel yaw braking without the IMU) stay.
  const bool failed = fan_failed || (gDoctorBoard.doctor.fatal_mask &
                                     (1UL << kDoctorItemImu)) != 0U;
  const bool run_owner = RunBoardOwnsMotor();
#endif
  const UiInput input = {
      .pressed = AppBoardPressed(),
      .run_active = run_owner,
      .sound_dropped = ui_sound.ordinary_dropped,
      .marker_mirror = UartRuntimeMarkerMirror(),
#if !HUIYA_TUNING_ENABLED
      // a low battery (7.0 V for 2 s) no longer refuses
      // the start; Prepare and Ready show "Low bat" (battery_notice.c).
      .primary = PrimaryView(true),
#endif
      .maintenance =
          {.operation = motor.maintenance.operation,
           .command_nonce = motor.maintenance.command_nonce,
           .phase = motor.maintenance.phase,
           .error = motor.maintenance.error,
           .side = motor.maintenance.side,
           .edges = motor.maintenance.edges,
           .flash_generation = motor.maintenance.flash_generation,
           .busy = motor.maintenance.busy,
           .stored_available = {motor.maintenance.stored_available[0],
                                motor.maintenance.stored_available[1]},
           .restored_ready = {motor.maintenance.restored_ready[0],
                              motor.maintenance.restored_ready[1]},
           .dirty = {motor.maintenance.dirty[0], motor.maintenance.dirty[1]}},
      .motor_active = motor.active,
      .motor_bench_active = motor.bench_active,
      .motor_calibration_available = {motor.calibration_available[0],
                                      motor.calibration_available[1]},
      .motor_speed_rad_s = motor.run.speed_rad_s,
      .motor_speed_lr = {motor.speed_lr[0], motor.speed_lr[1]},
      .motor_iq_lr = {motor.iq_lr[0], motor.iq_lr[1]},
      .motor_requested_mask = motor.requested_mask,
      .motor_forward_sign = {motor.forward_sign[0], motor.forward_sign[1]},
      .motor_iq_a = motor.run.iq_a,
      .motor_calibration_only = motor.calibration_only,
      .motor_angle_done = motor.bench.angle.done,
      .motor_angle_passed = motor.bench.angle.passed,
      .motor_angle_completed = motor.bench.angle.completed,
      .motor_angle_quality = motor.bench.angle.quality_flags,
      .motor_side = motor.side,
      .motor_warning_nonce = motor.warning_nonce,
      .motor_calibrated = motor.calibrated,
      .motor_foc = motor.foc,
      .motor_phase = motor.phase,
      .motor_fault = motor.fault,
      .peripheral_ready = UiPeripheralReady(
          ((runtime.motor_acquisition_pause_requested ||
            runtime.motor_acquisition_pause) &&
           runtime.battery_valid) ||
              (runtime.acquisition_ready &&
               runtime.device.imu_status == kLsm6dsv16xReady),
          runtime.device.oled_status == kDeviceOledReady, motor.active),
      .peripheral_fault = failed,
      .gyro_ready = runtime.device.calibration == kGyroCalReady,
      .gyro_failed = runtime.device.calibration == kGyroCalFailed,
      .optical = runtime.optical_valid ? &runtime.optical : NULL,
#if HUIYA_TUNING_ENABLED
      .tune = TuneView()
#endif
  };
  const OperationResult* output =
      UiStep(&ui, &input, now_ms, (uint32_t)runtime.now_us);
#if HUIYA_TUNING_ENABLED
  const bool tuning_owner = output->state == kOperationTuningArm ||
                            output->state == kOperationTuningMove;
  if (output->tune_stop || failed) {
    TuneRunRequestStop();
  }
  if (output->tune_discard) {
    (void)TuneBoardLogDiscard();
  }
#else
  const bool tuning_owner = false;
  if (output->run_stop) {
    RunBoardRequestStop();
  }
  if (output->record_discard) {
    (void)RunBoardRecordDiscard();
  }
  // Settings "Mirror" flips the UART value; a run
  // or a pending UART transaction refuses it there (the screen shows the
  // value as it stays).
  if (output->mirror_toggle && !run_owner) {
    (void)UartRuntimeSetMarkerMirror(!UartRuntimeMarkerMirror(), now_ms);
  }
  if (output->run_request && !failed && !UartRuntimeUiBlocked()) {
    (void)RunBoardArmFromUi(!HUIYA_FIRST_RUN_OUTPUT);
  }
  // the basic second run. The plan is built in
  // RunBoardBackground; the arm checks it against the RAM record.
  if (output->plan_cancel) {
    RunBoardPlanCancel();
  }
  if (output->plan_request) {
    (void)RunBoardPlanRequest(output->mode);
  }
  if (output->second_request && !failed && !UartRuntimeUiBlocked()) {
    (void)RunBoardArmSecondFromUi(!HUIYA_FIRST_RUN_OUTPUT, output->mode);
  }
  // pass the board's answer to the Record screen.
  if (output->record_load) {
    flash_answer = (uint8_t)(RunBoardRecordLoad() + 1);
    ++flash_requests;
  }
#endif
  // a fan failure still cuts at once, a run included;
  // only the doctor's fatal item waits for the run.
  if (fan_failed || (failed && !run_owner) || output->motor_stop ||
      (motor.active && output->state != kOperationMotorBench && !tuning_owner &&
       !run_owner)) {
    MotorBoardStop();
#if HUIYA_TUNING_ENABLED
  } else if (output->tune_request) {
    TuneParams params;
    // "T:Line" takes the operator's line calibration and line colour once,
    // here; the run never reads the UI again.
    static TuneLineCalibration line;
    line = (TuneLineCalibration){
        .calibrated = ui.calibration.ready && !ui.calibration.active,
        .black_line = output->black_line};
    for (size_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
      line.black_delta[i] = (float)ui.calibration.black_delta[i];
      line.white_delta[i] = (float)ui.calibration.white_delta[i];
    }
    tune_reject = UartRuntimeTuneParams(&params)
                      ? TuneRunArm(&params, (TuneRunKind)output->tune_kind,
                                   (float)output->tune_scale,
                                   (TuneRunMode)output->tune_mode, &line)
                      : kTuneRejectParams;
#endif
  } else if (output->motor_save) {
    (void)MotorBoardRequestSave();
  } else if (output->motor_restore) {
    (void)MotorBoardRequestRestore(output->motor_side);
  } else if (output->motor_request) {
    (void)MotorBoardRequest(output->motor_side);
  } else if (output->motor_request_foc) {
    (void)MotorBoardRequestFoc(output->motor_side);
  }
  /* The UI's optics demand: only the
     screens that use the pairs, the line calibration and the sensor
     display. Menus, a held calibration and motor work keep the LED off; a
     run that follows the line asks for the optics itself (runtime_board.c). */
  const bool optical =
      !failed && (output->calibration_capture || output->optical_test);
  // A raw release overrides the debounced UI request in the same poll.
#ifdef HUIYA_TIMING_PROFILE
  if (!FanBoardSetTest(false)) {
#else
  if (!FanBoardSetTest(!saving && !failed && input.pressed &&
                       output->suction_test)) {
#endif
    fan_failed = true;
  }
#ifdef HUIYA_TIMING_PROFILE
  (void)optical;
  static const char kRunningRows[2][kPanelRowBytes] = {"TIMING TEST",
                                                       "MEASURING"};
  static const char kDoneRows[2][kPanelRowBytes] = {"TIMING TEST", "DONE"};
  const bool measuring = gTimingProfileStatus.state == 1U;
  RuntimeBoardSetUi(measuring ? kRunningRows : kDoneRows, measuring, false);
#else
  // Sensor timestamps have a separate origin. Map each distinct acquisition
  // once using its age, then retain that immutable RTOS timestamp on repeats.
  if (runtime.battery_valid && runtime.now_us >= runtime.battery_received_us &&
      (!battery_received ||
       runtime.battery_received_us != battery_received_us)) {
    const uint64_t age_ms =
        (runtime.now_us - runtime.battery_received_us) / 1000U;
    if (age_ms <= 300U) {
      battery_sample =
          (BatterySample){runtime.battery_v, now_ms - (uint32_t)age_ms, true};
      battery_received_us = runtime.battery_received_us;
      battery_received = true;
    }
  }
  battery_sample.valid = runtime.battery_valid && battery_received;
  const bool motor_loaded = output->drive_enabled || MotorBoardActive();
  BatteryStep(&battery, motor_loaded, FanBoardRunning(), now_ms,
              &battery_sample);
  BatteryActiveAlarmStep(&active_alarm, motor_loaded || FanBoardRunning(),
                         now_ms, &battery_sample);
  char display_rows[2][17];
  memcpy(display_rows, output->rows, sizeof(display_rows));
  (void)BatteryNoticeOverlay(&battery_view, &battery, output->state, now_ms,
                             display_rows);
  const bool reset_valid = WatchdogBoardPrevious(&reset, &reset_flags);
  // Boot notice only, no changes to arm/calibration state or permissions.
  // An Error screen or a battery warning keeps the display (both outrank it).
  if (now_ms < 5000U && !motor.active && (reset_flags & RCC_RSR_IWDG1RSTF) &&
      output->state != kOperationError && !battery.warning) {
    (void)snprintf(display_rows[0], sizeof(display_rows[0]), "IWDG RESET");
    if (reset_valid) {
      (void)snprintf(display_rows[1], sizeof(display_rows[1]), "MASK %08lX",
                     (unsigned long)reset.expired);
    } else {
      (void)snprintf(display_rows[1], sizeof(display_rows[1]),
                     "NO STOP RECORD");
    }
  }
  RuntimeBoardSetUi(display_rows, optical, output->gyro_restart);
#endif
  AppBoardSetIndicators(output->led_bits);
#ifdef HUIYA_TIMING_PROFILE
  const bool sound_enabled = false;
#else
  const bool sound_enabled = !saving && !failed && !fan_failed;
#endif
  SoundId sound_request = output->sound_request;
#if !HUIYA_TUNING_ENABLED && HUIYA_ANCHOR_BEEP
  // Consume even if busy or muted. Menu, Goal and warning sounds keep priority.
  if (RunBoardTakeAnchorSound() && run_owner && sound_enabled &&
      sound_request == kSoundNone &&
      (ui_sound.player.current == kSoundNone ||
       ui_sound.player.current == kSoundSlowdown)) {
    sound_request = kSoundConfirm;
  }
#endif
#if !HUIYA_TUNING_ENABLED && HUIYA_SLOW_BEEP
  if (RunBoardTakeSlowSound() && run_owner && sound_enabled &&
      sound_request == kSoundNone && ui_sound.player.current == kSoundNone) {
    sound_request = kSoundSlowdown;
  }
#endif
  uint32_t warning_ack_nonce = 0;
  const uint32_t tone_hz = UiSoundStep(
      &ui_sound, sound_request, input.motor_warning_nonce,
      output->motor_warning_start,
      !saving && active_alarm.loaded && active_alarm.evidence.warning &&
          active_alarm.evidence.sample_valid,
      now_ms, sound_enabled, &warning_ack_nonce);
  AppBoardSetTone(tone_hz);
  const bool buzzer_running =
      tone_hz != 0U && LL_TIM_IsEnabledCounter(TIM15) != 0U &&
      LL_TIM_IsEnabledAllOutputs(TIM15) != 0U &&
      LL_TIM_CC_IsEnabledChannel(TIM15, LL_TIM_CHANNEL_CH1) != 0U &&
      LL_GPIO_GetPinMode(BUZZER_PWM_GPIO_Port, BUZZER_PWM_Pin) ==
          LL_GPIO_MODE_ALTERNATE;
  if (warning_ack_nonce != 0U && buzzer_running) {
    // Arm the backend's audible lead time only AFTER setting the real buzzer.
    // Disabled/failed playback never grants motor authorization.
    MotorBoardWarningAcknowledge(warning_ack_nonce);
  }

  ++gUiBoardStatus.sequence;
  __DMB();
  gUiBoardStatus.operation = *output;
  gUiBoardStatus.calibration = ui.calibration;
  gUiBoardStatus.fan_running = FanBoardRunning();
  gUiBoardStatus.fan_fault = fan_failed;
  gUiBoardStatus.battery_active_alarm =
      active_alarm.loaded && active_alarm.evidence.warning;
  gUiBoardStatus.battery_warning = battery.warning;
  gUiBoardStatus.battery_sample_valid = battery.sample_valid;
  gUiBoardStatus.battery_v = battery.current_v;
  gUiBoardStatus.battery_run_min_v = battery.run_min_v;
  gUiBoardStatus.battery_run_min_valid = battery.run_min_valid;
  gUiBoardStatus.watchdog_previous_valid =
      WatchdogBoardPrevious(&reset, &reset_flags);
  gUiBoardStatus.reset_flags = reset_flags;
  gUiBoardStatus.watchdog_previous = reset;
  float reflection[kSensorChannels] = {0};
  float line_strength[kSensorChannels] = {0};
  gUiBoardStatus.reflection_valid =
      runtime.optical_valid &&
      LineCalNormalize(&ui.calibration, &runtime.optical, reflection);
  gUiBoardStatus.line_strength_valid =
      runtime.optical_valid &&
      LineCalLineStrength(&ui.calibration, &runtime.optical, output->black_line,
                          line_strength);
  for (size_t i = 0; i < kSensorChannels; ++i) {
    gUiBoardStatus.reflection[i] = reflection[i];
    gUiBoardStatus.line_strength[i] = line_strength[i];
  }
  __DMB();
  ++gUiBoardStatus.sequence;
}
