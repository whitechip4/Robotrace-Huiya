#include "operation.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "pwm_window.h"

static const uint32_t kDebounceMs = 30;
static const uint32_t kLongMs = 800;
static const uint32_t kBootMs = 500;
static const uint32_t kPrepareMs = 1000;
static const uint32_t kStartSettleMs = 2000;
static const uint32_t kGyroTimeoutMs = 8000;
static const uint32_t kStopMs = 2000;
static const uint32_t kSaveMs = 500;
static const uint32_t kMinimumPairs = 2;

enum { kMenuRecord = 6, kMenuFunction = 7, kMenuSettings = 8, kMenuCount };

static void Enter(Operation* s, OperationState state, uint32_t now) {
#if HUIYA_TUNING_ENABLED
  // The tuning image has no course menu and skips the line calibration at
  // boot: every path to them leads to motor restoration and then the tuning
  // menu. Only "T:Line cal" runs the calibration states.
  if (state == kOperationMenu) {
    state = kOperationTuningMenu;
  } else if ((state == kOperationLineWait || state == kOperationLineRetry) &&
             !s->tune_line_cal && !s->line_recal) {
    state = kOperationMotorWait;
  }
  if (state == kOperationTuningMenu) {
    s->tune_pending = s->tune_params = false;
  }
  if (state == kOperationTuningMenu || state == kOperationError) {
    s->tune_line_cal = false;
  }
#endif
  s->result.state = state;
  s->entered_ms = now;
  if (s->stable_pressed) {
    s->long_consumed = true;
  }
  if (state == kOperationGyroCal) {
    s->result.gyro_restart = true;
    s->gyro_seen_not_ready = false;
  }
  if (state == kOperationMotorBench || state == kOperationMotorMaintenance) {
    s->motor_armed = s->motor_started = s->motor_stopped = false;
    s->maintenance_seen = false;
  }
  if (state == kOperationFanTest) {
    s->fan_armed = s->fan_started = s->fan_interrupted = false;
  }
}

static bool BothMotorsReady(const OperationInput* in) {
  return in->maintenance.restored_ready[0] && in->maintenance.restored_ready[1];
}
// The next run drives without a record: the last record is not returned yet
// or its return expired.
static bool NoRecordAhead(const OperationInput* in) {
  return in->primary.enabled &&
         (!in->primary.returned || in->primary.return_expired);
}
// a Flash op runs or a save waits; nothing may turn the outputs on then.
// The board also refuses the op if the outputs are on.
static bool FlashHolds(const OperationInput* in) {
  return in->primary.enabled &&
         (in->primary.flash_busy || in->primary.save_pending);
}
static OperationState MotorReturn(const Operation* s) {
  return s->startup_restore    ? kOperationMotorWait
         : s->settings_context ? kOperationSettingsMenu
                               : kOperationFunctionMenu;
}
static void BeginMaintenance(Operation* s, const OperationInput* in,
                             uint8_t action, uint8_t side, uint32_t now,
                             bool request) {
  s->result.motor_maintenance_action = action;
  s->result.motor_side = side;
  Enter(s, kOperationMotorMaintenance, now);
  s->maintenance_before_nonce = in->maintenance.command_nonce;
  s->maintenance_seen = false;
  s->motor_started = request;
  s->result.motor_restore = request && action == 8U;
}

// leaving the Settings "Line cal" without a new calibration
// keeps the one held before it.
static void LineRecalAbort(Operation* s) {
  s->line_calibrated = s->line_recal_held;
  s->result.line_restore = true;
  s->line_recal = false;
}

// The line calibration ended well: go on to the screen that follows it.
static void LineCalDone(Operation* s, const OperationInput* in, uint32_t now) {
  // a skipped hand restore does not ask again here; a run start from
  // the menu still sends it back to the hand screen while a side is not ready.
  OperationState next = BothMotorsReady(in) || s->hand_skipped
                            ? kOperationMenu
                            : kOperationMotorWait;
  s->line_calibrated = true;
  if (s->line_recal) {
    // the new calibration replaces the held one.
    s->line_recal = false;
    next = kOperationSettingsMenu;
  }
#if HUIYA_TUNING_ENABLED
  if (s->tune_line_cal) {
    next = kOperationTuningMenu;
  }
#endif
  Enter(s, next, now);
}

static void Rows(Operation* s, const char* first, const char* second) {
  snprintf(s->result.rows[0], sizeof(s->result.rows[0]), "%-16.16s", first);
  // Six columns at the right always belong to the battery. The board replaces
  // this unavailable marker with its latest fresh measurement.
  snprintf(s->result.rows[1], sizeof(s->result.rows[1]), "%-10.10s--.--V",
           second);
}

static void Countdown(Operation* s, const char* label, uint32_t duration_ms,
                      uint32_t now, const char* footer) {
  const uint32_t elapsed = now - s->entered_ms;
  const uint32_t remaining = elapsed < duration_ms ? duration_ms - elapsed : 0;
  const unsigned int tenths = (unsigned int)((remaining + 99U) / 100U);
  char text[17];
  (void)snprintf(text, sizeof(text), "%s %u.%us", label, (tenths / 10U) % 10U,
                 tenths % 10U);
  Rows(s, text, footer);
}

static bool MotorCalibrationReady(const Operation* s,
                                  const OperationInput* in) {
  return s->result.motor_side == 2U
             ? in->motor_calibration_available[0] &&
                   in->motor_calibration_available[1]
             : s->result.motor_side < 2U &&
                   in->motor_calibration_available[s->result.motor_side];
}
static char MotorLetter(uint8_t side) {
  return side == 2U ? 'B' : side ? 'R' : 'L';
}

#if HUIYA_TUNING_ENABLED
#if HUIYA_TRIGGER_SWEEP
#define TUNE_SWEEP_LABEL " " PWM_SWEEP_LABEL
#else
#define TUNE_SWEEP_LABEL ""
#endif
enum {
  kTuneItemForward,
  kTuneItemForwardFar,
  kTuneItemYaw,
  kTuneItemForwardYaw,
  kTuneItemLine,
  kTuneItemLineCal,
  kTuneItemLog,
  kTuneItemParams,
  kTuneItemDryNormal,
  kTuneItemDrySaturate,
  kTuneItemDryExpire,
  kTuneItemFunctions,
  kTuneItemSettings,
  kTuneItemCount
};
static void RenderTuningMenu(Operation* s, const OperationInput* in) {
  char text[24];
  const OperationTune* t = &in->tune;
  if (s->tune_params) {
    Rows(s, t->param_valid ? t->param_name : "No params",
         t->param_valid ? t->param_value : "L:<");
    return;
  }
  const char* footer = "S:> L:Go";
  switch (s->tune_index) {
    case kTuneItemForward:
    case kTuneItemForwardFar: {
      const uint32_t mm =
          t->distance_mm * (s->tune_index == kTuneItemForwardFar ? 2U : 1U);
      snprintf(text, sizeof(text), "T:Fwd %lu.%02lum",
               (unsigned long)(mm / 1000U % 10U),
               (unsigned long)(mm / 10U % 100U));
      break;
    }
    case kTuneItemYaw:
      snprintf(text, sizeof(text), "T:Yaw step");
      break;
    case kTuneItemForwardYaw:
      snprintf(text, sizeof(text), "T:Fwd+Yaw");
      break;
    case kTuneItemLine:
      snprintf(text, sizeof(text), "T:Line %lu.%02lum",
               (unsigned long)(t->line_distance_mm / 1000U % 10U),
               (unsigned long)(t->line_distance_mm / 10U % 100U));
      if (!s->line_calibrated) {
        footer = "S:> NoCal";  // Calibrate first with "T:Line cal".
      }
      break;
    case kTuneItemLineCal:
      snprintf(text, sizeof(text), "T:Line cal");
      if (s->line_calibrated) {
        footer = "S:> L:Redo";
      }
      break;
    case kTuneItemLog:
      if (t->log_reading) {
        snprintf(text, sizeof(text), "T:Log reading");
      } else if (t->log_present) {
        snprintf(text, sizeof(text), "T:Log g%lu n%lu",
                 (unsigned long)(t->log_generation % 1000U),
                 (unsigned long)(t->log_records % 10000U));
        footer = "S:> L:Del";
      } else {
        snprintf(text, sizeof(text), "T:Log none");
        footer = "S:>";
      }
      break;
    case kTuneItemParams:
      snprintf(text, sizeof(text), "T:Params");
      break;
    case kTuneItemDryNormal:
      snprintf(text, sizeof(text), "T:Dry run");
      break;
    case kTuneItemDrySaturate:
      snprintf(text, sizeof(text), "T:Dry sat");
      break;
    case kTuneItemDryExpire:
      snprintf(text, sizeof(text), "T:Dry exp");
      break;
    case kTuneItemFunctions:
      snprintf(text, sizeof(text), "T:Functions");
      break;
    default:
      snprintf(text, sizeof(text), "T:Settings");
      break;
  }
  Rows(s, text, footer);
}
static void RenderTuningResult(Operation* s, const OperationInput* in) {
  static const char* const kReasons[] = {"Done",   "Time", "Button", "Permit",
                                         "Stale",  "Body", "Trip",   "Geom",
                                         "NoLine", "Lost", "LStale"};
  static const char* const kRejects[] = {"",     "Param", "Dist",  "Time",
                                         "Busy", "NoCal", "Iq>0.8"};
  enum {
    kReasonCount = sizeof(kReasons) / sizeof(kReasons[0]),
    kRejectCount = sizeof(kRejects) / sizeof(kRejects[0])
  };
  const OperationTune* t = &in->tune;
  char text[48];
  if (t->reject != 0U) {
    snprintf(text, sizeof(text), "Not run: %s",
             t->reject < kRejectCount ? kRejects[t->reject] : "?");
    Rows(s, text, "L:<");
    return;
  }
  if (s->tune_result_page == 0U) {
    snprintf(text, sizeof(text), "%s %lu.%02lus",
             t->reason < kReasonCount ? kReasons[t->reason] : "?",
             (unsigned long)(t->run_ms / 1000U % 100U),
             (unsigned long)(t->run_ms / 10U % 100U));
  } else if (s->tune_result_page == 1U) {
    snprintf(text, sizeof(text), "Vf%+ld Em%ld", (long)t->final_speed_mm_s,
             (long)t->max_error_mm_s);
  } else {
    snprintf(text, sizeof(text), "C%luus G%luus", (unsigned long)t->step_us,
             (unsigned long)t->gap_us);
  }
  Rows(s, text, "S:> L:<");
}
static void StepTuning(Operation* s, const OperationInput* in,
                       bool short_action, bool long_action, uint32_t now) {
  switch (s->result.state) {
    case kOperationTuningMenu:
      if (s->tune_params) {
        if (short_action) {
          s->result.tune_param_index =
              in->tune.param_valid ? (uint8_t)(s->result.tune_param_index + 1U)
                                   : 0U;
        }
        if (long_action) {
          s->tune_params = false;
        }
        break;
      }
      if (short_action) {
        s->tune_index = (uint8_t)((s->tune_index + 1U) % kTuneItemCount);
      }
      if (!long_action) {
        break;
      }
      switch (s->tune_index) {
        case kTuneItemLog:
          s->result.tune_discard =
              in->tune.log_present && !in->tune.log_reading;
          break;
        case kTuneItemParams:
          s->tune_params = true;
          s->result.tune_param_index = 0;
          break;
        case kTuneItemFunctions:
          s->function_index = 0;
          s->settings_context = s->startup_restore = false;
          Enter(s, kOperationFunctionMenu, now);
          break;
        case kTuneItemSettings:
          s->settings_context = true;
          s->startup_restore = false;
          s->settings_index = 0;
          Enter(s, kOperationSettingsMenu, now);
          break;
        case kTuneItemLineCal:
          // The previous calibration is dropped first: an aborted or failed
          // one leaves "T:Line" refused until a calibration completes.
          s->line_calibrated = false;
          s->result.line_cancel = true;
          s->tune_line_cal = true;
          Enter(s, kOperationLineWait, now);
          break;
        case kTuneItemLine:
          if (!s->line_calibrated) {
            break;  // The board also refuses it (kTuneRejectLineCal).
          }
          // fall through
        default:
          if (!BothMotorsReady(in)) {
            s->startup_restore = true;
            Enter(s, kOperationMotorWait, now);
            break;
          }
          s->result.tune_mode = s->tune_index == kTuneItemDryNormal     ? 1U
                                : s->tune_index == kTuneItemDrySaturate ? 2U
                                : s->tune_index == kTuneItemDryExpire   ? 3U
                                                                        : 0U;
          s->result.tune_kind = s->tune_index == kTuneItemYaw          ? 2U
                                : s->tune_index == kTuneItemForwardYaw ? 3U
                                : s->tune_index == kTuneItemLine       ? 4U
                                                                       : 1U;
          s->result.tune_scale = s->tune_index == kTuneItemForwardFar ? 2U : 1U;
          s->tune_pending = true;
          Enter(s, kOperationStartSettle, now);
          break;
      }
      break;
    case kOperationTuningArm:
      if (in->raw_pressed || !in->peripheral_ready) {
        s->result.tune_stop = s->result.motor_stop = true;
      }
      if (in->tune.reject != 0U || in->tune.runner_state == 3U) {
        s->tune_result_page = 0;
        Enter(s, kOperationTuningResult, now);
      } else if (in->tune.runner_state == 2U) {
        // A press held across the start is not a new one.
        s->tune_press_latched = in->raw_pressed || s->stable_pressed;
        Enter(s, kOperationTuningMove, now);
      }
      break;
    case kOperationTuningMove: {
      // a press brakes the run to a stop (tune_stop
      // only); the runner turns the bridges Off at a second press. Each
      // press counts once, at its first raw edge: holding and bounce do not
      // repeat it until the switch has been released for the debounce time.
      const bool press = in->raw_pressed && !s->tune_press_latched;
      if (press) {
        s->tune_press_latched = true;
        s->result.tune_stop = true;
      } else if (!in->raw_pressed && !s->stable_pressed &&
                 (uint32_t)(now - s->raw_changed_ms) >= kDebounceMs) {
        s->tune_press_latched = false;
      }
      if (!in->peripheral_ready) {
        s->result.tune_stop = s->result.motor_stop = true;
      }
      if (in->tune.runner_state == 3U) {
        s->tune_result_page = 0;
        Enter(s, kOperationTuningResult, now);
      }
      break;
    }
    case kOperationTuningResult:
      if (short_action) {
        s->tune_result_page = (uint8_t)((s->tune_result_page + 1U) % 3U);
      }
      if (long_action) {
        Enter(s, kOperationTuningMenu, now);
      }
      break;
    default:
      break;
  }
}
#endif

// the second run's method letter, N
// (basic), C (coordinate) or X (advanced), in the run's own precedence
// (run_board: advanced, then coordinate).
static char MethodLetter(bool path, bool advanced) {
  return advanced ? 'X' : path ? 'C' : 'N';
}
// The letter the settings give a menu slot (1..5).
static char SlotLetter(const OperationPrimary* p, unsigned slot) {
  const unsigned bit = slot >= 1U && slot <= 5U ? 1U << (slot - 1U) : 0U;
  return MethodLetter((p->second_path_slots & bit) != 0U,
                      (p->second_advanced_slots & bit) != 0U);
}
// "S1N": the short form where "Second1 N" does not fit the 16 columns.
static void SlotTag(char* out, size_t size, unsigned slot, char letter) {
  snprintf(out, size, "S%u%c", slot % 10U, letter);
}

// the basic second run's Prepare shows the plan; a plan that
// cannot be made waits for the long press back.
static void RenderPlan(Operation* s, const OperationInput* in) {
  const OperationPrimary* p = &in->primary;
  char line[24];
  char tag[8];
  SlotTag(tag, sizeof(tag), s->result.mode, SlotLetter(p, s->result.mode));
  const char* footer = "Wait L:<";
  switch (p->plan_state) {
    case kOperationPlanBuilding: {
      if (p->plan_phase != 0U) {
        snprintf(line, sizeof(line), "Plan %u/%u", (unsigned)p->plan_phase,
                 (unsigned)p->plan_phases);
      } else {
        const unsigned long ds = (unsigned long)(p->plan_passes / 10U);
        snprintf(line, sizeof(line), "Plan %lu.%lus", ds / 10U, ds % 10U);
      }
      break;
    }
    case kOperationPlanReady:
    case kOperationPlanInUse:
      snprintf(line, sizeof(line), "Plan %.1fs", (double)p->plan_predicted_s);
      break;
    case kOperationPlanNoRecord:
      snprintf(line, sizeof(line), "No record");
      footer = "L:<";
      break;
    case kOperationPlanParams:
      snprintf(line, sizeof(line), "Plan params");
      footer = "L:<";
      break;
    case kOperationPlanRefused:
      // Second 2's path stages say which refused (a 250 mm
      // observation gap, or the record's density); Second 1 still plans.
      snprintf(line, sizeof(line), "%s",
               p->plan_fail == kOperationPlanFailPath      ? "Path fail"
               : p->plan_fail == kOperationPlanFailDensity ? "Path density"
                                                           : "Plan refused");
      footer = "L:<";
      break;
    default:
      snprintf(line, sizeof(line), "Plan wait");
      break;
  }
  char shown[32];
  snprintf(shown, sizeof(shown), "%s %s", tag, line);
  Rows(s, shown, footer);
}

static const char* const kMarkerPoints[] = {"CI", "CO", "GI", "GO"};
// Appends "Low CI ..." for the points in mask; nothing for none.
static void MarkerPoints(char* line, size_t size, const char* head,
                         uint32_t mask) {
  if (mask == 0U) {
    return;
  }
  const size_t start = strlen(line);
  snprintf(line + start, size - start, "%s%s", start == 0U ? "" : " ", head);
  for (unsigned i = 0; i < 4U; ++i) {
    if ((mask & (1U << i)) != 0U) {
      const size_t used = strlen(line);
      snprintf(line + used, size - used, " %s", kMarkerPoints[i]);
    }
  }
}

// What the run does with low points, e.g. "No CI Typ GI GO": No = not used,
// Typ = read with the typical span of the good ones. Four points of both kinds
// do not fit in a row and take two pages. Returns the pages, 0 without points.
static unsigned MarkerChoice(char pages[2][24], uint32_t missing,
                             uint32_t typical) {
  pages[0][0] = pages[1][0] = '\0';
  MarkerPoints(pages[0], sizeof(pages[0]), "No", missing);
  MarkerPoints(pages[0], sizeof(pages[0]), "Typ", typical);
  if (strlen(pages[0]) <= 16U) {
    return pages[0][0] == '\0' ? 0U : 1U;
  }
  pages[0][0] = '\0';
  MarkerPoints(pages[0], sizeof(pages[0]), "No", missing);
  MarkerPoints(pages[1], sizeof(pages[1]), "Typ", typical);
  return 2U;
}

// a run with low marker points has one more result
// page (or two), after the first one. False: show *page, as without it.
static bool RenderMissing(Operation* s, const OperationPrimary* p, uint32_t now,
                          unsigned pages, unsigned* page) {
  char lines[2][24];
  const unsigned extra =
      MarkerChoice(lines, p->marker_missing, p->marker_typical);
  if (extra == 0U) {
    return false;
  }
  const unsigned shown = ((now - s->entered_ms) / 2000U) % (pages + extra);
  if (shown >= 1U && shown <= extra) {
    Rows(s, lines[shown - 1U], "MarkerCal");
    return true;
  }
  *page = shown == 0U ? 0U : shown - extra;
  return false;
}

// the basic second run keeps no record; its result is the stop,
// the plan and the run's maxima.
static void RenderSecondResult(Operation* s, const OperationInput* in,
                               uint32_t now) {
  const OperationPrimary* p = &in->primary;
  // Second 2 adds a page of its path following (record only).
  const bool path = s->second_path && p->second_path;
  unsigned page = ((now - s->entered_ms) / 2000U) % (path ? 7U : 6U);
  char line[48];
  char aligned[24];
  // the run's slot and method, e.g. "Second1 N". A
  // refused arm keeps the earlier run's view: no slot is named then.
  const bool refused = p->reject != 0U && p->reject != 7U;
  if (!refused && RenderMissing(s, p, now, path ? 7U : 6U, &page)) {
    return;
  }
  const bool named = p->second_slot != 0U && !refused;
  char name[16];
  if (named) {
    snprintf(name, sizeof(name), "Second%u %c",
             (unsigned)(p->second_slot % 10U),
             MethodLetter(p->second_path, p->second_advanced));
  } else {
    snprintf(name, sizeof(name), "%s", path ? "2nd path" : "2nd run");
  }
  const char* footer = name;
  switch (page) {
    case 0:
      if (refused) {
        snprintf(line, sizeof(line), "Arm reject %lu",
                 (unsigned long)p->reject);
        if (p->reject == kOperationRejectOptics) {
          footer = "LineSensor";
        }
        break;
      }
      snprintf(line, sizeof(line), "%s %s", named ? name : "2nd",
               p->normal ? "Normal" : "Abort");
      footer = "Press:Menu";
      break;
    case 1:
      snprintf(line, sizeof(line), "Req%lu F%lu O%lu",
               (unsigned long)p->request_reason, (unsigned long)p->fault_reason,
               (unsigned long)p->off_reason);
      break;
    case 2:
      snprintf(line, sizeof(line), "Fault %04lX", (unsigned long)p->fault_code);
      footer = p->normal ? "Goal trace" : "Step fault";
      break;
    case 3:
      snprintf(line, sizeof(line), "Plan %.1fs %.1fm",
               (double)p->plan_predicted_s, (double)p->plan_length_m);
      break;
    case 4:
      snprintf(line, sizeof(line), "H %.2f %.2f", (double)p->heat[0],
               (double)p->heat[1]);
      footer = p->heat_warning ? "Heat warn" : "Heat max";
      break;
    case 6: {
      const unsigned long pct =
          p->path_counted_periods == 0U
              ? 0UL
              : (unsigned long)((uint64_t)p->path_valid_periods * 100U /
                                p->path_counted_periods);
      snprintf(line, sizeof(line), "Path %lu%% F%lu", pct,
               (unsigned long)p->path_fallbacks);
      if (p->start_aligned) {
        snprintf(aligned, sizeof(aligned), "St %lumm",
                 (unsigned long)p->start_aligned_mm);
        footer = aligned;
      } else {
        footer = "Start none";
      }
      break;
    }
    default:
      snprintf(line, sizeof(line), "Q%lu/32 C%luus",
               (unsigned long)p->queue_high, (unsigned long)p->control_us);
      break;
  }
  Rows(s, line, footer);
}

// the first run's own save, shown on the result pages.
static const char* SaveFooter(const OperationPrimary* p) {
  if (!p->flash_available) {
    return "Unsaved";
  }
  if (p->save_pending) {
    return "Save wait";
  }
  if (p->flash_busy && p->flash_op == kOperationFlashOpSave) {
    return "Saving";
  }
  if (p->ram_in_flash) {
    return "Saved";
  }
  // This record's own save failed, even if a startup check ran after it.
  // 
  return p->save_ended != 0U && p->save_record_id == p->ram_record_id &&
                 p->save_reason != kOperationFlashReasonOk
             ? "Save fail"
             : "Unsaved";
}

// A Flash op in progress, "" when none.
static void FlashProgress(const OperationPrimary* p, char* line, size_t size) {
  line[0] = '\0';
  if (p->flash_busy) {
    if (p->flash_op == kOperationFlashOpInspect) {
      snprintf(line, size, "Flash check");
    } else {
      snprintf(line, size, "%s %lu/32",
               p->flash_op == kOperationFlashOpSave ? "Saving" : "Loading",
               (unsigned long)p->flash_sector);
    }
  } else if (p->save_pending) {
    snprintf(line, size, "Save waits");
  }
}

// show Flash progress, the Load result, or the stored records.
static void RenderRecord(Operation* s, const OperationInput* in, uint32_t now) {
  const OperationPrimary* p = &in->primary;
  const bool answered =
      s->record_asked && p->flash_requests != s->record_requests;
  char line[48];
  FlashProgress(p, line, sizeof(line));
  if (!p->flash_available) {
    snprintf(line, sizeof(line), "No Flash");
  } else if (line[0] != '\0') {
    // In progress.
  } else if (answered && p->flash_answer != kOperationFlashAnswerStarted) {
    switch (p->flash_answer) {
      case kOperationFlashAnswerSame:
        snprintf(line, sizeof(line), "Same in RAM");
        break;
      case kOperationFlashAnswerNoRecord:
        snprintf(line, sizeof(line), "No Flash rec");
        break;
      case kOperationFlashAnswerBusy:
        snprintf(line, sizeof(line), "Busy, again");
        break;
      default:
        snprintf(line, sizeof(line), "Refused R%lu",
                 (unsigned long)p->flash_reason);
        break;
    }
  } else if (answered && p->load_ended != s->record_ended) {
    const uint32_t reason = p->load_reason;
    if (reason == kOperationFlashReasonOk) {
      snprintf(line, sizeof(line), "Load OK %lup",
               (unsigned long)p->flash_points);
    } else {
      snprintf(line, sizeof(line), "Load fail R%lu", (unsigned long)reason);
    }
  } else if (p->flash_content == kOperationFlashValid &&
             ((now - s->entered_ms) / 2000U) % 2U == 1U) {
    snprintf(line, sizeof(line), "F:%.1fm %08lX", (double)p->flash_start_goal_m,
             (unsigned long)p->flash_record_id);
  } else {
    char flash[16];
    if (p->flash_content == kOperationFlashValid) {
      snprintf(flash, sizeof(flash), "%lup", (unsigned long)p->flash_points);
    } else if (p->flash_content == kOperationFlashUnknown) {
      snprintf(flash, sizeof(flash), "?");
    } else if (p->flash_content_reason == kOperationFlashReasonInterrupted) {
      snprintf(flash, sizeof(flash), "cut");
    } else if (p->flash_content_reason == kOperationFlashReasonNone) {
      snprintf(flash, sizeof(flash), "none");
    } else {
      snprintf(flash, sizeof(flash), "err%lu",
               (unsigned long)p->flash_content_reason);
    }
    snprintf(line, sizeof(line), "F:%s R:%s", flash,
             !p->readable      ? "none"
             : p->ram_in_flash ? "saved"
                               : "new");
  }
  Rows(s, line, s->record_back ? "Back L:Go" : "Load L:Go");
}

// which points are low, and what a long press does.
static void RenderLineLow(Operation* s, const OperationInput* in,
                          uint32_t now) {
  const uint32_t line = in->line_low_mask & 0xffffU;
  const uint32_t marker = (in->line_low_mask >> 16U) & 15U;
  char pages[9][24] = {{0}};  // Marker points, 16 line sensors, the choice.
  unsigned count = 0;
  if (marker != 0U) {
    MarkerPoints(pages[count++], sizeof(pages[0]), "Low", marker);
  }
  unsigned shown = 0;
  for (unsigned i = 0; i < 16U; ++i) {
    if ((line & (1U << i)) != 0U) {
      // Three names fill a row: "Low L01 L02 L03".
      char* const page = pages[shown % 3U == 0U ? count++ : count - 1U];
      const size_t used = strlen(page);
      snprintf(page + used, sizeof(pages[0]) - used, "%s L%02u",
               used == 0U ? "Low" : "", i + 1U);
      ++shown;
    }
  }
  // A long press changes marker points only; the line keeps all of its points.
  if (marker != 0U) {
    const uint32_t typical = in->line_typical_mask;
    count += MarkerChoice(&pages[count], marker & ~typical, typical);
  } else {
    snprintf(pages[count++], sizeof(pages[0]), "L:Use as it is");
  }
  Rows(s, pages[((now - s->entered_ms) / 1500U) % count], "S:Try L:Go");
}

static void RequestRecordLoad(Operation* s, const OperationInput* in) {
  s->result.record_load = true;
  s->record_asked = true;
  s->record_requests = in->primary.flash_requests;
  s->record_ended = in->primary.load_ended;
}

static void Render(Operation* s, const OperationInput* in, uint32_t now) {
  char text[17];
  switch (s->result.state) {
#if HUIYA_TUNING_ENABLED
    case kOperationTuningMenu:
      RenderTuningMenu(s, in);
      break;
    // A trigger-sweep measurement image shows its shift.
    case kOperationTuningArm:
      Rows(s, "T:Armed" TUNE_SWEEP_LABEL, "Press:Stop");
      break;
    case kOperationTuningMove:
      Rows(s, "T:Running" TUNE_SWEEP_LABEL, "Press:Stop");
      break;
    case kOperationTuningResult:
      RenderTuningResult(s, in);
      break;
#endif
    case kOperationBoot:
      Rows(s, "Huiya safe demo", "Boot");
      break;
    case kOperationLineWait:
      Rows(s, "Line cal real", "S:Cal L:<");
      break;
    case kOperationLineCollect:
      snprintf(
          text, sizeof(text), "Cal %02u/20 N%02u",
          (unsigned)(in->line_valid_count > 20 ? 20 : in->line_valid_count),
          (unsigned)(in->line_samples > 99 ? 99 : in->line_samples));
      Rows(s, text, "S:End L:<");
      break;
    case kOperationLineRetry:
      snprintf(
          text, sizeof(text), "Missing %02u/20",
          (unsigned)(20 -
                     (in->line_valid_count > 20 ? 20 : in->line_valid_count)));
      Rows(s, in->line_valid_count >= 20 ? "More data needed" : text,
           "S:Try L:<");
      break;
    case kOperationLineLow:
      RenderLineLow(s, in, now);
      break;
    case kOperationMotorWait: {
      const uint8_t side = in->maintenance.restored_ready[0] ? 1U : 0U;
      snprintf(text, sizeof(text), "Hand %c S%u R%u", side ? 'R' : 'L',
               in->maintenance.stored_available[side],
               in->maintenance.restored_ready[side]);
      Rows(
          s, text,
          in->maintenance.stored_available[side] ? "S:Go L:Skp" : "Set L:Skip");
      break;
    }
    case kOperationMotorDummy:
      Rows(s, "Motor status", "No drive");
      break;
    case kOperationMenu:
      if (s->result.mode == 0) {
        snprintf(text, sizeof(text), "%s",
                 in->primary.enabled ? "First run" : "First run dummy");
      } else if (s->result.mode <= 5) {
        snprintf(text, sizeof(text), "Second %u %c%s",
                 (unsigned)(s->result.mode % 10U),
                 SlotLetter(&in->primary, s->result.mode),
                 in->primary.enabled ? "" : " dummy");
      } else {
        snprintf(text, sizeof(text), "%s",
                 s->result.mode == kMenuFunction   ? "Function test"
                 : s->result.mode == kMenuSettings ? "Settings"
                 : in->primary.enabled             ? "Record"
                                                   : "Course log dummy");
      }
      Rows(s, text, NoRecordAhead(in) ? "No rec S:> L:Go" : "S:> L:Go");
      break;
    case kOperationPrepare:
      if (s->second_pending) {
        RenderPlan(s, in);
        break;
      }
      Rows(s, in->primary.enabled ? "Prepare" : "Prepare dummy", "Wait L:<");
      break;
    case kOperationStartWait:
      if (s->second_pending) {
        // Ready shows the predicted time too (the plan
        // screen may be skipped when the plan is already Ready).
        const OperationPrimary* p = &in->primary;
        const bool timed = p->plan_state == kOperationPlanReady ||
                           p->plan_state == kOperationPlanInUse;
        char ready[32];
        // "S1N" names the slot and its method.
        char tag[8];
        SlotTag(tag, sizeof(tag), s->result.mode,
                SlotLetter(p, s->result.mode));
        if (timed && p->inhibit_output) {
          snprintf(ready, sizeof(ready), "%s DRY %.1fs", tag,
                   (double)p->plan_predicted_s);
        } else if (timed) {
          snprintf(ready, sizeof(ready), "Ready %s %.1fs", tag,
                   (double)p->plan_predicted_s);
        } else {
          snprintf(ready, sizeof(ready), "Ready %s%s", tag,
                   p->inhibit_output ? " DRY" : "");
        }
        Rows(s, ready, "S:Go L:<");
        break;
      }
      if (in->primary.enabled && in->primary.first_goal_skip != 0) {
        snprintf(text, sizeof(text), "Skip %u%s",
                 (unsigned)in->primary.first_goal_skip,
                 in->primary.inhibit_output ? " DRY" : "");
        Rows(s, text, NoRecordAhead(in) ? "No rec S:Go L:<" : "S:Go L:<");
        break;
      }
      Rows(s,
           !in->primary.enabled         ? "Ready dummy"
           : in->primary.inhibit_output ? "Ready DRY"
                                        : "Ready",
           NoRecordAhead(in) ? "No rec S:Go L:<" : "S:Go L:<");
      break;
    case kOperationUnsaved:
      // Saved: Flash keeps it, only RAM's copy goes.
      Rows(s,
           in->primary.ram_in_flash ? "Replace RAM rec?" : "Discard unsaved?",
           in->primary.reading ? "UART read" : "S:< L:Del");
      break;
    case kOperationRunArm:
    case kOperationRun:
    case kOperationRunStop: {
      const OperationPrimary* p = &in->primary;
      const char* label = "Stopping";
      if (s->result.state == kOperationRunArm) {
        label = "Armed";
      } else if (s->result.state == kOperationRun) {
        label = "Running";
      }
      // an accepted second run adds "S1N" (the board's
      // view: its slot and the method it runs).
      char tag[8] = "";
      if (p->second && p->second_slot != 0U) {
        tag[0] = ' ';
        SlotTag(tag + 1, sizeof(tag) - 1U, p->second_slot,
                MethodLetter(p->second_path, p->second_advanced));
      }
      char line[32];
      snprintf(line, sizeof(line), "%s%s%s", label,
               p->inhibit_output ? " DRY" : "", tag);
      Rows(s, line, "Press:Stop");
      break;
    }
    case kOperationRunResult: {
      const OperationPrimary* p = &in->primary;
      // an accepted run shows its own kind (the board's view), so a
      // first run armed from UART while "Second 1" arms shows the first result.
      // A refused arm may leave the earlier run's view: the menu's choice.
      if (p->reject == 0U ? p->second : s->second_run) {
        RenderSecondResult(s, in, now);
        break;
      }
      // Deadline failures must appear on the next refresh on every page.
      if (p->return_expired && !p->no_record) {
        Rows(s, "Return expired", "Unreadable");
        break;
      }
      if (p->fail == 2U && !p->no_record) {  // kRecordFailDeadline
        Rows(s, "Finish expired", "Failed");
        break;
      }
      unsigned page = ((now - s->entered_ms) / 2000U) % 13U;
      if ((p->reject == 0U || p->reject == 7U) &&
          RenderMissing(s, p, now, 13U, &page)) {
        break;
      }
      char line[48];
      char foot[11];
      // a run without a record has no record pages; the
      // earlier generation's fields are not this run's.
      const char* footer = p->no_record ? "No record" : SaveFooter(p);
      if (p->no_record && ((page >= 3U && page <= 7U) || page == 11U)) {
        Rows(s, "No record", "This run");
        break;
      }
      switch (page) {
        case 0:
          if (p->reject != 0U && p->reject != 7U) {
            snprintf(line, sizeof(line), "Arm reject %lu",
                     (unsigned long)p->reject);
            // this refusal comes after the arm took the record,
            // so the record shown is not an earlier run's.
            footer = p->reject == kOperationRejectOptics ? "LineSensor"
                     : p->phase == 0U                    ? "No record"
                                                         : "Prev run";
            break;
          }
          if (p->phase == 0U || p->no_record) {
            snprintf(line, sizeof(line), "No record");
            footer = "Press:Menu";
            break;
          }
          snprintf(line, sizeof(line), "%s %s", p->normal ? "Normal" : "Abort",
                   p->phase == 3U   ? "Sealed"
                   : p->phase == 4U ? "Failed"
                   : p->phase == 5U ? "Discarded"
                                    : "Finalizing");
          if (p->return_expired) {
            footer = "Unreadable";
          } else if (!p->returned) {
            footer = "Wait return";
          }
          break;
        case 1:
          snprintf(line, sizeof(line), "Req%lu F%lu O%lu",
                   (unsigned long)p->request_reason,
                   (unsigned long)p->fault_reason,
                   (unsigned long)p->off_reason);
          break;
        case 2:
          snprintf(line, sizeof(line), "Fault %04lX",
                   (unsigned long)p->fault_code);
          footer = p->normal ? "Goal trace" : "Step fault";
          break;
        case 3:
          snprintf(line, sizeof(line), "Record V%u C%u F%lu", p->readable,
                   p->complete, (unsigned long)p->record_fault);
          footer = p->point_overflow   ? "Point over"
                   : p->event_overflow ? "Event over"
                                       : SaveFooter(p);
          break;
        case 4:
          snprintf(line, sizeof(line), "P%lu/8192 %lu%%",
                   (unsigned long)p->points,
                   (unsigned long)(p->points * 100U / 8192U));
          if (p->points >= 7373U) {
            footer = "Points 90%";
          }
          break;
        case 5:
          snprintf(line, sizeof(line), "Events %lu/512",
                   (unsigned long)p->events);
          break;
        case 6:
          snprintf(line, sizeof(line), "Excl %lu/128",
                   (unsigned long)p->intervals);
          footer = p->exclusions_complete ? "Complete" : "Incomplete";
          break;
        case 7:
          // the record's length; a short one with crossings
          // before Start means the Start was missed.
          if (p->record_start_goal_m > 0.0f) {
            snprintf(line, sizeof(line), "Rec %.1fm",
                     (double)(p->record_start_goal_m < 999.9f
                                  ? p->record_start_goal_m
                                  : 999.9f));
          } else {
            snprintf(line, sizeof(line), "Rec --");
          }
          snprintf(foot, sizeof(foot), "PreX %lu",
                   (unsigned long)(p->crosses_before_start < 9999U
                                       ? p->crosses_before_start
                                       : 9999U));
          footer = foot;
          break;
        case 8:
          snprintf(line, sizeof(line), "H %.2f %.2f", (double)p->heat[0],
                   (double)p->heat[1]);
          footer = p->heat_warning ? "Heat warn" : "Heat max";
          break;
        case 9:
          snprintf(line, sizeof(line), "R%lu S%lu",
                   (unsigned long)p->pair_repeats,
                   (unsigned long)p->pair_skips);
          break;
        case 10:
          snprintf(line, sizeof(line), "Q%lu/32 C%luus",
                   (unsigned long)p->queue_high, (unsigned long)p->control_us);
          break;
        case 11:
          snprintf(line, sizeof(line), "g%lu fail%lu",
                   (unsigned long)p->generation, (unsigned long)p->fail);
          footer = p->return_expired ? "Return exp"
                   : !p->returned    ? "Wait return"
                                     : "Returned";
          break;
        default:
          snprintf(line, sizeof(line), "Arm reject %lu",
                   (unsigned long)p->reject);
          break;
      }
      Rows(s, line, footer);
      break;
    }
    case kOperationRunDummy:
      Rows(s, "Run dummy", "S:End L:X");
      break;
    case kOperationStopDummy:
      Rows(s, "Stop dummy", "RAM only");
      break;
    case kOperationSaveDummy:
      Rows(s, "Save dummy", "RAM only");
      break;
    case kOperationNoData:
      Rows(s, "No data", "S:Back");
      break;
    case kOperationError:
      Rows(s, "Periph/gyro err", "S:Try");
      break;
    case kOperationFunctionMenu: {
      static const char* const kFunctions[] = {
          "Line sensor",  "Fan test",    "Sound select", "Sound confirm",
          "Sound marker", "Sound cross", "FOC left",     "FOC right",
          "FOC both",     "Back"};
      Rows(s, kFunctions[s->function_index],
           s->function_index >= 2U && s->function_index <= 5U ? "S:> L:Play"
                                                              : "S:> L:Go");
      break;
    }
    case kOperationSettingsMenu: {
      static const char* const entries[] = {
          "Full cal left", "Full cal right", "Save motor cal",
          "Restore left",  "Restore right",  "Line",
          "Line cal",      "Mirror",         "Back"};
      // marker.mirror, the same RAM value as UART.
      Rows(s,
           s->settings_index == 5U
               ? (s->result.black_line ? "Line:black" : "Line:white")
           : s->settings_index == 7U
               ? (in->marker_mirror ? "Mirror:on" : "Mirror:off")
               : entries[s->settings_index],
           "S:> L:Go");
      break;
    }
    case kOperationMotorMaintenance: {
      const OperationMaintenance* m = &in->maintenance;
      const bool save = s->result.motor_maintenance_action == 7U;
      char title[24];
      if (save) {
        snprintf(title, sizeof(title), "Save D%u%u S%u%u", m->dirty[0],
                 m->dirty[1], m->stored_available[0], m->stored_available[1]);
      } else {
        const uint8_t side = s->result.motor_side;
        snprintf(title, sizeof(title), "%c S%uR%uD%u %lu/3", side ? 'R' : 'L',
                 m->stored_available[side], m->restored_ready[side],
                 m->dirty[side], (unsigned long)m->edges);
      }
      if (!s->motor_started) {
        Rows(s, title,
             !save && !m->stored_available[s->result.motor_side] ? "Full cal"
             : s->motor_armed                                    ? "S:Go L:<"
                                                                 : "Release");
      } else if (!s->maintenance_seen ||
                 m->command_nonce != s->maintenance_nonce ||
                 m->operation != s->result.motor_maintenance_action ||
                 m->side != s->result.motor_side) {
        Rows(s, title, "Pending");
      } else if (m->phase == 6U) {
        char error[24];
        snprintf(error, sizeof(error), "Fail E%lu", (unsigned long)m->error);
        Rows(s, title, error);
      } else {
        static const char* const phases[] = {"Idle",   "Boot load", "Quiesce",
                                             "Saving", "Turn hand", "Ready",
                                             "Failed", "Canceled"};
        Rows(s, title, m->phase < 8U ? phases[m->phase] : "Unknown");
      }
      break;
    }
    case kOperationMotorBench: {
      static const char* const phases[] = {"Idle", "Offset", "Align",
                                           "Fwd",  "Rev",    "Zero",
                                           "Run",  "Done",   "Fault"};
      if (!s->motor_started) {
        if (s->result.motor_run && !MotorCalibrationReady(s, in)) {
          Rows(s,
               s->result.motor_side == 2U ? "Both need cal"
               : s->result.motor_side     ? "FOC R need cal"
                                          : "FOC L need cal",
               "Cal first");
        } else {
          Rows(s,
               s->result.motor_run
                   ? (s->result.motor_side == 2U ? "BOTH FOC LIFTED"
                      : s->result.motor_side     ? "FOC R LIFTED"
                                                 : "FOC L LIFTED")
                   : (s->result.motor_side ? "Cal R LIFTED" : "Cal L LIFTED"),
               !s->motor_armed  ? "Release"
               : FlashHolds(in) ? "Flash wait"
                                : "S:Go L:<");
        }
      } else if (in->motor_calibration_only && !s->result.motor_run) {
        if (in->motor_angle_done) {
          snprintf(text, sizeof(text), "%c Cal %s",
                   MotorLetter(s->result.motor_side),
                   in->motor_angle_passed ? "PASS" : "FAIL");
        } else {
          snprintf(text, sizeof(text), "%c Cal %02u/25",
                   MotorLetter(s->result.motor_side),
                   (unsigned)(in->motor_angle_completed > 25U
                                  ? 25U
                                  : in->motor_angle_completed));
        }
        char footer[11];
        if (in->motor_fault != 0U) {
          snprintf(footer, sizeof(footer), "E%03u L:<",
                   (unsigned)(in->motor_fault > 999U ? 999U : in->motor_fault));
        } else {
          snprintf(footer, sizeof(footer), "Q%03u L:<",
                   (unsigned)(in->motor_angle_quality > 999U
                                  ? 999U
                                  : in->motor_angle_quality));
        }
        Rows(s, text,
             in->motor_active ? "Press:Stop"
             : in->motor_angle_passed &&
                     in->maintenance.dirty[s->result.motor_side]
                 ? "Save inSet"
                 : footer);
      } else {
        snprintf(text, sizeof(text), "%c %s C%u F%u",
                 MotorLetter(s->result.motor_side),
                 in->motor_phase < 9 ? phases[in->motor_phase] : "?",
                 in->motor_calibrated ? 1U : 0U, in->motor_foc ? 1U : 0U);
        if (s->result.motor_run && in->motor_foc) {
          const bool both = s->result.motor_side == 2U;
          const uint8_t viewed_side =
              both ? (uint8_t)((now / 1000U) % 2U) : s->result.motor_side;
          const bool speed =
              both ? (now / 2000U) % 2U == 0U : (now / 1000U) % 2U == 0U;
          float value = both ? (speed ? in->motor_speed_lr[viewed_side]
                                      : in->motor_iq_lr[viewed_side])
                             : (speed ? in->motor_speed_rad_s : in->motor_iq_a);
          // Published axis-to-body sign is owned by the backend; this is only
          // a display conversion. Calibration/encoder_sign remain untouched.
          const int8_t forward_sign = in->motor_forward_sign[viewed_side];
          if (forward_sign == -1 || forward_sign == 1) {
            value *= (float)forward_sign;
          }
          if (!isfinite(value)) {
            value = 0.0f;
          }
          if (value > (speed ? 999.9f : 99.9f)) {
            value = speed ? 999.9f : 99.9f;
          }
          if (value < (speed ? -999.9f : -99.9f)) {
            value = speed ? -999.9f : -99.9f;
          }
          const int scaled = (int)(value * (speed ? 10.0f : 100.0f));
          const unsigned magnitude = (unsigned)(scaled < 0 ? -scaled : scaled);
          if (speed) {
            snprintf(text, sizeof(text), "%c FOC%c%u.%urad/s",
                     MotorLetter(viewed_side), value < 0 ? '-' : '+',
                     (magnitude / 10U) % 1000U, magnitude % 10U);
          } else {
            snprintf(text, sizeof(text), "%c Iq %c%u.%02uA",
                     MotorLetter(viewed_side), value < 0 ? '-' : '+',
                     (magnitude / 100U) % 100U, magnitude % 100U);
          }
        }
        char footer[11];
        snprintf(footer, sizeof(footer), "E%03u L:<",
                 (unsigned)(in->motor_fault > 999U ? 999U : in->motor_fault));
        Rows(s, text,
             in->motor_fault    ? footer
             : in->motor_active ? "Press:Stop"
                                : "L:Back");
      }
      break;
    }
    case kOperationSensorTest: {
      char channel[4];
      if (s->result.sensor_channel < 16) {
        snprintf(channel, sizeof(channel), "L%02u",
                 (unsigned)s->result.sensor_channel + 1U);
      } else {
        snprintf(channel, sizeof(channel), "%s",
                 kMarkerPoints[s->result.sensor_channel - 16U]);
      }
      const bool shown =
          in->optical_valid &&
          (in->optical_saturated >> s->result.sensor_channel & 1U) == 0U;
      if (shown && in->optical_normalized) {
        const uint16_t level = in->optical_level[s->result.sensor_channel];
        snprintf(text, sizeof(text), "%s %u/200", channel,
                 (unsigned)(level > 200U ? 200U : level));
      } else if (shown) {
        // The ADC pair is 12 bit. Clamp the presentation defensively so even
        // malformed input cannot truncate the channel or signed value.
        int32_t delta = in->optical_delta[s->result.sensor_channel];
        if (delta > 4095) {
          delta = 4095;
        } else if (delta < -4095) {
          delta = -4095;
        }
        snprintf(text, sizeof(text), "%s Raw %ld", channel, (long)delta);
      } else {
        snprintf(text, sizeof(text), "%s No data", channel);
      }
      Rows(s, text, "S:> L:<");
      break;
    }
    case kOperationFanTest:
      Rows(s,
           s->fan_started && !s->fan_interrupted ? "Fan 3% running"
                                                 : "Fan test 3%",
           !s->fan_armed || s->fan_interrupted ? "Release"
           : s->fan_started                    ? "Rel:Off"
                                               : "Hold:On");
      break;
    case kOperationCourseLogDummy:
      Rows(s, "Log dummy no I/O", "S:Back");
      break;
    case kOperationRecord:
      RenderRecord(s, in, now);
      break;
    case kOperationRecordConfirm:
      Rows(s, "Overwrite RAM?", "L:Yes S:No");
      break;
    case kOperationStartSettle:
      if (in->raw_pressed || s->stable_pressed) {
        Rows(s, "Release switch", "L:<");
      } else {
        Countdown(s, "Gyro in", kStartSettleMs, now, "Still L:<");
      }
      break;
    case kOperationGyroCal:
      Rows(s, "Gyro calibration", "Keep still");
      break;
  }
  // Show the selected mode only while choosing it; keep other states dark.
  s->result.led_bits = s->result.state == kOperationMenu ? s->result.mode : 0;
  s->result.calibration_capture = s->result.state == kOperationLineCollect;
  s->result.motor_dummy = s->result.state == kOperationMotorDummy;
  s->result.drive_enabled = (s->result.state == kOperationMotorBench
#if HUIYA_TUNING_ENABLED
                             || s->result.state == kOperationTuningArm ||
                             s->result.state == kOperationTuningMove
#endif
                             ) &&
                            in->motor_active && !s->result.motor_stop;
  s->result.optical_test = s->result.state == kOperationSensorTest;
  s->result.suction_test = s->result.state == kOperationFanTest &&
                           s->fan_started && !s->fan_interrupted &&
                           in->raw_pressed && s->stable_pressed &&
                           in->peripheral_ready && !in->peripheral_fault;
}

void OperationInit(Operation* s, uint32_t now, bool initial_button) {
  if (s == NULL) {
    return;
  }
  memset(s, 0, sizeof(*s));
  s->raw_pressed = s->stable_pressed = initial_button;
  s->armed = !initial_button;
  s->raw_changed_ms = s->pressed_ms = s->entered_ms = now;
  const OperationInput input = {0};
  Render(s, &input, now);
}

const OperationResult* OperationStep(Operation* s, const OperationInput* in,
                                     uint32_t now) {
  if (s == NULL || in == NULL) {
    return NULL;
  }
  s->result.beep = s->result.line_begin = s->result.line_finish = false;
  s->result.line_cancel = s->result.gyro_restart = false;
  s->result.line_accept = false;
  s->result.line_backup = s->result.line_restore = false;
  s->result.mirror_toggle = false;
  s->result.motor_save = s->result.motor_restore = false;
  s->result.run_stop = false;
  s->result.run_request = s->result.record_discard = false;
  s->result.plan_request = s->result.plan_cancel = false;
  s->result.second_request = false;
  s->result.record_load = false;
  s->result.sound_request = kSoundNone;
  s->result.motor_request = s->result.motor_request_foc = s->result.motor_stop =
      false;
#if HUIYA_TUNING_ENABLED
  s->result.tune_request = s->result.tune_stop = s->result.tune_discard = false;
#endif
  bool short_action = false, long_action = false, released = false;
  if (in->raw_pressed != s->raw_pressed) {
    s->raw_pressed = in->raw_pressed;
    s->raw_changed_ms = now;
  }
  if (s->stable_pressed != s->raw_pressed &&
      (uint32_t)(now - s->raw_changed_ms) >= kDebounceMs) {
    s->stable_pressed = s->raw_pressed;
    if (s->stable_pressed) {
      s->pressed_ms = now;
      s->long_consumed = false;
    } else {
      released = true;
      short_action = s->armed && !s->long_consumed;
      s->armed = true;
    }
  }
  if (s->armed && s->stable_pressed && !s->long_consumed &&
      (uint32_t)(now - s->pressed_ms) >= kLongMs) {
    long_action = true;
    s->long_consumed = true;
  }
  OperationState state = s->result.state;
  // an external motor or maintenance adoption (ui.c) can move
  // the screen out of the Settings "Line cal"; keep the held calibration.
  if (s->line_recal && state != kOperationLineWait &&
      state != kOperationLineCollect && state != kOperationLineRetry &&
      state != kOperationLineLow) {
    s->result.line_cancel = true;
    LineRecalAbort(s);
  }
  s->result.beep = short_action || long_action;
  s->result.sound_request = short_action  ? kSoundSelect
                            : long_action ? kSoundConfirm
                                          : kSoundNone;
  // the stop signal once per run, as soon as the
  // Goal stop is fully still; the wheels stay braked while it sounds. A
  // request lost to a motor or battery warning is made again in a later
  // period, after Off and on the result screen too.
  if (s->goal_requested && in->sound_dropped) {
    s->goal_sounded = false;
  }
  s->goal_requested = false;
  if (!in->primary.goal_stopped) {
    s->goal_sounded = false;
  } else if (!s->goal_sounded && s->result.sound_request == kSoundNone) {
    s->result.sound_request = kSoundConfirm;
    s->goal_sounded = s->goal_requested = true;
  }
  const bool primary_result =
      in->primary.enabled &&
      (in->run_active || state == kOperationRunArm || state == kOperationRun ||
       state == kOperationRunStop || state == kOperationRunResult);
  if ((in->peripheral_fault && !primary_result) ||
      ((state == kOperationRunDummy ||
        (state == kOperationGyroCal && !in->raw_pressed &&
         s->gyro_seen_not_ready)) &&
       in->gyro_failed)) {
    if (state == kOperationLineCollect) {
      s->result.line_cancel = true;
    }
    if (s->line_recal) {
      LineRecalAbort(s);
    }
    if (state == kOperationMotorBench || state == kOperationMotorMaintenance) {
      s->result.motor_stop = true;
    }
#if HUIYA_TUNING_ENABLED
    if (state == kOperationTuningArm || state == kOperationTuningMove) {
      s->result.motor_stop = s->result.tune_stop = true;
    }
#endif
    Enter(s, kOperationError, now);
  } else if (in->primary.enabled &&
             (in->run_active || state == kOperationRunArm ||
              state == kOperationRun || state == kOperationRunStop)) {
    s->result.run_stop = short_action || long_action;
    if (state != kOperationRunArm && state != kOperationRun &&
        state != kOperationRunStop) {
      s->second_run = false;  // Armed from UART, not from "Second 1".
    }
    if ((in->primary.done && in->primary.reject != 7U) ||
        (state == kOperationRunArm && !in->run_active &&
         in->primary.reject != 0U && in->primary.reject != 7U)) {
      Enter(s, kOperationRunResult, now);
    } else if (in->primary.running) {
      if (state != kOperationRun && state != kOperationRunStop) {
        Enter(s, kOperationRun, now);
      }
      if (in->primary.braking && s->result.state != kOperationRunStop) {
        Enter(s, kOperationRunStop, now);
      }
    } else if (state != kOperationRunArm) {
      Enter(s, kOperationRunArm, now);
    }
  } else if (in->primary.enabled && state == kOperationUnsaved) {
    if (short_action) {
      Enter(s, kOperationMenu, now);
    } else if (long_action && !in->primary.reading && !in->primary.blocked) {
      s->result.record_discard = true;
      // Wait for the adapter's successful discard before Prepare.
    }
    if (s->result.state == kOperationUnsaved && in->primary.phase == 5U) {
      Enter(s, kOperationPrepare, now);
    }
  } else if (in->primary.enabled && state == kOperationRunResult) {
    if (short_action || long_action) {
      s->second_run = false;  // A later arm from UART is not the menu's.
      Enter(s, kOperationMenu, now);
    }
  } else if (in->run_active) {
    // Both button gestures stop the first run through RunStop. Keep the
    // current menu and never turn a gesture into another motor request.
    s->result.run_stop = short_action || long_action;
  } else if (!BothMotorsReady(in) &&
             (state == kOperationPrepare || state == kOperationStartWait ||
              state == kOperationStartSettle || state == kOperationGyroCal ||
              state == kOperationRunDummy)) {
    s->startup_restore = true;
    Enter(s, kOperationMotorWait, now);
  } else if (long_action && state != kOperationMenu &&
             state != kOperationBoot && state != kOperationError &&
             state != kOperationFunctionMenu && state != kOperationSensorTest &&
             state != kOperationFanTest && state != kOperationMotorBench &&
             state != kOperationMotorMaintenance &&
             state != kOperationMotorWait && state != kOperationSettingsMenu &&
             state != kOperationRecord && state != kOperationRecordConfirm &&
             state != kOperationLineLow
#if HUIYA_TUNING_ENABLED
             && state != kOperationTuningMenu && state != kOperationTuningArm &&
             state != kOperationTuningMove && state != kOperationTuningResult
#endif
  ) {
    if (state == kOperationLineCollect) {
      s->result.line_cancel = true;
    }
    if (s->second_pending) {
      // a build in progress stops; a Ready plan is kept for the
      // next "Second 1" of the same record.
      s->second_pending = false;
      s->result.plan_cancel = true;
    }
    if (s->line_recal) {
      // back to Settings with the calibration held before.
      LineRecalAbort(s);
      Enter(s, kOperationSettingsMenu, now);
    } else {
#if HUIYA_TUNING_ENABLED
      if (s->tune_line_cal) {
        // Aborting "T:Line cal" goes back to the tuning menu uncalibrated.
        s->line_calibrated = false;
        s->result.line_cancel = true;
        Enter(s, kOperationTuningMenu, now);
      } else {
        // Through the motor restore as before "T:Line cal" existed, whether
        // or not a line calibration is held.
        Enter(s, kOperationLineWait, now);
      }
#else
      Enter(s,
            state == kOperationLineWait || state == kOperationLineRetry ||
                    (s->line_calibrated && state >= kOperationMenu)
                ? kOperationMenu
                : kOperationLineWait,
            now);
#endif
    }
  } else {
    const uint32_t elapsed = now - s->entered_ms;
    switch (state) {
      case kOperationBoot:
        if (elapsed >= kBootMs && in->peripheral_ready) {
          Enter(s, kOperationMotorWait, now);
        }
        break;
      case kOperationLineWait:
      case kOperationLineRetry:
        if (short_action && in->peripheral_ready) {
          s->line_calibrated = false;
          s->result.line_begin = true;
          Enter(s, kOperationLineCollect, now);
        }
        break;
      case kOperationLineCollect:
        if (short_action) {
          s->result.line_finish = true;
          if (in->line_usable && in->line_low_mask != 0U) {
            // never a refusal; the operator
            // chooses on the next screen, as often as needed.
            s->result.sound_request = kSoundCross;
            Enter(s, kOperationLineLow, now);
          } else if (in->line_ready && in->line_valid_count == 20 &&
                     in->line_samples >= kMinimumPairs) {
            LineCalDone(s, in, now);
          } else {
            Enter(s, kOperationLineRetry, now);
          }
        }
        break;
      case kOperationLineLow:
        if (long_action) {
          s->result.line_accept = true;
          LineCalDone(s, in, now);
        } else if (short_action && in->peripheral_ready) {
          s->result.line_begin = true;
          Enter(s, kOperationLineCollect, now);
        }
        break;
      case kOperationMotorWait:
        if (BothMotorsReady(in)) {
          s->startup_restore = false;
#if HUIYA_TUNING_ENABLED
          Enter(s, kOperationMenu, now);
#else
          Enter(s, s->line_calibrated ? kOperationMenu : kOperationLineWait,
                now);
#endif
        } else if (long_action) {
          // a long press skips the hand restore and
          // goes on as after it, never into Settings "Full cal". No run can
          // start meanwhile: every start path sends a not-ready side back here
          // (menu long press, Prepare..RunDummy guard, StartWait, tuning).
          s->startup_restore = false;
          s->hand_skipped = true;
#if HUIYA_TUNING_ENABLED
          Enter(s, kOperationMenu, now);
#else
          Enter(s, s->line_calibrated ? kOperationMenu : kOperationLineWait,
                now);
#endif
        } else if (short_action && !in->maintenance.busy) {
          const uint8_t side = in->maintenance.restored_ready[0] ? 1U : 0U;
          if (in->maintenance.stored_available[side]) {
            s->startup_restore = true;
            s->settings_context = false;
            BeginMaintenance(s, in, 8U, side, now, true);
          } else {
            s->settings_context = true;
            s->startup_restore = false;
            s->settings_index = side;
            Enter(s, kOperationSettingsMenu, now);
          }
        }
        break;
      case kOperationMotorDummy:  // Retained numeric value; startup never
                                  // enters it.
        Enter(s, kOperationMotorWait, now);
        break;
      case kOperationMenu:
        if (short_action) {
          s->result.mode = (uint8_t)((s->result.mode + 1U) % kMenuCount);
        }
        if (long_action) {
          if (s->result.mode == kMenuRecord) {
            s->record_back = false;
            s->record_asked = false;
            Enter(s,
                  in->primary.enabled ? kOperationRecord
                                      : kOperationCourseLogDummy,
                  now);
          } else if (s->result.mode == kMenuFunction) {
            s->function_index = 0;
            Enter(s, kOperationFunctionMenu, now);
          } else if (s->result.mode == kMenuSettings) {
            s->settings_context = true;
            s->startup_restore = false;
            s->settings_index = 0;
            Enter(s, kOperationSettingsMenu, now);
          } else if (!BothMotorsReady(in)) {
            s->startup_restore = true;
            Enter(s, kOperationMotorWait, now);
          } else if (!s->line_calibrated) {
            Enter(s, kOperationLineWait, now);
          } else {
            if (in->primary.enabled) {
              // an arm is refused while a Flash op runs or waits.
              if (in->primary.reading || in->primary.blocked ||
                  in->primary.flash_busy || in->primary.save_pending) {
                break;
              }
              if (s->result.mode != 0U && in->primary.readable) {
                s->primary_pending = false;
                s->second_pending = true;
                s->result.plan_request = true;
                Enter(s, kOperationPrepare, now);
                break;
              }
              if (s->result.mode != 0U) {
                Enter(s, kOperationNoData, now);
                break;
              }
              // A record not returned (or expired) does not refuse the start:
              // the run drives without a record and says so.
              s->second_pending = false;
              s->primary_pending = true;
              Enter(
                  s,
                  in->primary.readable ? kOperationUnsaved : kOperationPrepare,
                  now);
              break;
            }
            Enter(s,
                  s->result.mode && !s->result.dummy_record_available
                      ? kOperationNoData
                      : kOperationPrepare,
                  now);
          }
        }
        break;
      case kOperationPrepare:
        if (elapsed >= kPrepareMs && in->peripheral_ready &&
            (!in->primary.enabled ||
             (in->primary.start_ready && !in->primary.blocked &&
              !in->primary.reading && !in->primary.flash_busy &&
              !in->primary.save_pending &&
              (!s->second_pending ||
               (in->primary.plan_state == kOperationPlanReady &&
                in->primary.plan_slot == s->result.mode))))) {
          s->second_path = s->second_pending && in->primary.plan_path;
          Enter(s, kOperationStartWait, now);
        }
        break;
      case kOperationStartWait:
        if (short_action && (!in->primary.enabled || (in->primary.start_ready &&
                                                      !in->primary.blocked))) {
          Enter(
              s,
              BothMotorsReady(in) ? kOperationStartSettle : kOperationMotorWait,
              now);
        }
        break;
      case kOperationRunDummy:
        if (short_action) {
          Enter(s, kOperationStopDummy, now);
        }
        break;
      case kOperationStopDummy:
        if (elapsed >= kStopMs) {
          Enter(s, s->result.mode == 0 ? kOperationSaveDummy : kOperationMenu,
                now);
        }
        break;
      case kOperationSaveDummy:
        if (elapsed >= kSaveMs) {
          s->result.dummy_record_available = true;
          Enter(s, kOperationMenu, now);
        }
        break;
      case kOperationNoData:
        if (short_action) {
          Enter(s, kOperationMenu, now);
        }
        break;
      case kOperationError:
        if (short_action && in->peripheral_ready) {
#if HUIYA_TUNING_ENABLED
          s->tune_pending = false;
          // As before "T:Line cal" existed: back through the motor restore.
          Enter(s, kOperationLineWait, now);
#else
          if (in->primary.enabled) {
            s->primary_pending = s->second_pending = false;
            Enter(s, kOperationMenu, now);
            break;
          }
          Enter(s,
                !BothMotorsReady(in) ? kOperationMotorWait
                : s->line_calibrated ? kOperationStartSettle
                                     : kOperationLineWait,
                now);
#endif
        }
        break;
      case kOperationFunctionMenu:
        if (short_action) {
          s->function_index = (uint8_t)((s->function_index + 1U) % 10U);
        }
        if (long_action) {
          if (s->function_index == 0) {
            s->result.sensor_channel = 0;
            Enter(s, kOperationSensorTest, now);
          } else if (s->function_index >= 2U && s->function_index <= 5U) {
            static const SoundId sounds[] = {kSoundSelect, kSoundConfirm,
                                             kSoundMarker, kSoundCross};
            s->result.sound_request = sounds[s->function_index - 2U];
          } else if (s->function_index >= 6U && s->function_index <= 8U) {
            s->settings_context = s->startup_restore = false;
            s->result.motor_side = (uint8_t)(s->function_index - 6U);
            s->result.motor_run = true;
            Enter(s, kOperationMotorBench, now);
          } else {
            Enter(s,
                  s->function_index == 1U ? kOperationFanTest : kOperationMenu,
                  now);
          }
        }
        break;
      case kOperationSettingsMenu:
        if (short_action) {
          s->settings_index = (uint8_t)((s->settings_index + 1U) % 9U);
        }
        if (long_action) {
          s->settings_context = true;
          s->startup_restore = false;
          if (s->settings_index < 2U) {
            s->result.motor_side = s->settings_index;
            s->result.motor_run = false;
            Enter(s, kOperationMotorBench, now);
          } else if (s->settings_index < 5U) {
            BeginMaintenance(s, in, s->settings_index == 2U ? 7U : 8U,
                             s->settings_index == 2U
                                 ? 2U
                                 : (uint8_t)(s->settings_index - 3U),
                             now, false);
          } else if (s->settings_index == 5U) {
            if (!in->motor_active && !in->maintenance.busy) {
              s->result.black_line = !s->result.black_line;
            }
          } else if (s->settings_index == 6U) {
            // the boot line calibration again, entered when
            // the line colour may change; the held one stays until a new one
            // passes.
            if (!in->motor_active && !in->maintenance.busy) {
              s->line_recal = true;
              s->line_recal_held = s->line_calibrated;
              s->result.line_backup = true;
              Enter(s, kOperationLineWait, now);
            }
          } else if (s->settings_index == 7U) {
            // only while nothing moves; the board
            // writes marker.mirror (refused there while a run or UART owns
            // the settings).
            if (!in->motor_active && !in->maintenance.busy && !in->run_active) {
              s->result.mirror_toggle = true;
            }
          } else {
            s->settings_context = false;
            Enter(s, kOperationMenu, now);
          }
        }
        break;
      case kOperationMotorMaintenance:
        if (s->motor_started && !s->maintenance_seen &&
            in->maintenance.command_nonce != s->maintenance_before_nonce &&
            in->maintenance.operation == s->result.motor_maintenance_action &&
            in->maintenance.side == s->result.motor_side) {
          s->maintenance_seen = true;
          s->maintenance_nonce = in->maintenance.command_nonce;
        }
        if (s->startup_restore && s->result.motor_maintenance_action == 8U &&
            s->result.motor_side < 2U && !s->motor_stopped &&
            s->maintenance_seen &&
            in->maintenance.command_nonce == s->maintenance_nonce &&
            !in->maintenance.busy && in->maintenance.phase == 5U &&
            in->maintenance.restored_ready[s->result.motor_side]) {
          Enter(s, kOperationMotorWait, now);
        } else if (long_action) {
          s->result.motor_stop = true;
          Enter(s, MotorReturn(s), now);
        } else if (s->motor_started) {
          if (s->startup_restore && short_action && !in->maintenance.busy) {
            Enter(s, kOperationMotorWait, now);
          }
          if (in->raw_pressed &&
              (in->maintenance.busy || !s->maintenance_seen)) {
            s->result.motor_stop = true;
            s->motor_stopped = true;
          }
        } else if (!in->raw_pressed && !s->stable_pressed) {
          const bool save = s->result.motor_maintenance_action == 7U;
          if (short_action && s->motor_armed && !in->maintenance.busy &&
              (save ||
               in->maintenance.stored_available[s->result.motor_side])) {
            s->result.motor_save = save;
            s->result.motor_restore = !save;
            s->motor_started = true;
            s->maintenance_before_nonce = in->maintenance.command_nonce;
            s->maintenance_seen = false;
          }
          s->motor_armed = true;
        }
        break;
      case kOperationMotorBench:
        if (long_action) {
          s->result.motor_stop = true;
          Enter(s, MotorReturn(s), now);
        } else if (s->motor_started) {
          if (in->raw_pressed || !in->peripheral_ready) {
            s->result.motor_stop = true;
            s->motor_stopped = true;
          }
        } else if (!in->raw_pressed && !s->stable_pressed) {
          if (short_action && s->motor_armed && in->peripheral_ready &&
              !FlashHolds(in) &&
              (!s->result.motor_run || MotorCalibrationReady(s, in))) {
            s->result.motor_request = !s->result.motor_run;
            s->result.motor_request_foc = s->result.motor_run;
            s->motor_started = true;
          }
          s->motor_armed = true;
        }
        break;
      case kOperationSensorTest:
        if (short_action) {
          s->result.sensor_channel =
              (uint8_t)((s->result.sensor_channel + 1U) % 20U);
        }
        if (long_action) {
          Enter(s, kOperationFunctionMenu, now);
        }
        break;
      case kOperationFanTest:
        if ((s->fan_started || (s->fan_armed && in->raw_pressed)) &&
            !in->peripheral_ready) {
          s->fan_interrupted = true;
        }
        if (!in->raw_pressed) {
          if (s->fan_started || s->fan_interrupted) {
            Enter(s, kOperationFunctionMenu, now);
          } else if (!s->stable_pressed) {
            s->fan_armed = true;
          }
        } else if (s->fan_armed && s->stable_pressed && !s->fan_started &&
                   !s->fan_interrupted && in->peripheral_ready) {
          s->fan_started = true;
        }
        break;
      case kOperationCourseLogDummy:
        if (short_action) {
          Enter(s, kOperationMenu, now);
        }
        break;
      case kOperationRecord:
        if (short_action) {
          s->record_back = !s->record_back;
          s->record_asked = false;
        }
        if (long_action) {
          if (s->record_back) {
            Enter(s, kOperationMenu, now);
          } else if (in->primary.readable && !in->primary.ram_in_flash &&
                     in->primary.flash_content == kOperationFlashValid) {
            // an unsaved RAM record is overwritten only
            // after a long press here; a short press cancels.
            Enter(s, kOperationRecordConfirm, now);
          } else {
            RequestRecordLoad(s, in);
          }
        }
        break;
      case kOperationRecordConfirm:
        if (long_action) {
          Enter(s, kOperationRecord, now);
          RequestRecordLoad(s, in);
        } else if (short_action) {
          s->record_asked = false;
          Enter(s, kOperationRecord, now);
        }
        break;
      case kOperationStartSettle:
        if (in->raw_pressed || s->stable_pressed || released) {
          s->entered_ms = now;
        } else if ((uint32_t)(now - s->entered_ms) >= kStartSettleMs) {
          Enter(s, kOperationGyroCal, now);
        }
        break;
      case kOperationGyroCal:
        if (in->raw_pressed) {
          Enter(s, kOperationStartSettle, now);
          break;
        }
        if (!in->gyro_ready && !in->gyro_failed) {
          s->gyro_seen_not_ready = true;
        }
        if (elapsed >= kGyroTimeoutMs) {
          Enter(s, kOperationError, now);
        } else if (s->gyro_seen_not_ready && in->gyro_ready &&
                   in->peripheral_ready) {
#if HUIYA_TUNING_ENABLED
          // Only a menu entry leads here with a start pending; recovering from
          // an error goes back to the menu without moving.
          if (s->tune_pending) {
            s->tune_pending = false;
            s->result.tune_request = true;
            Enter(s, kOperationTuningArm, now);
          } else {
            Enter(s, kOperationTuningMenu, now);
          }
#else
          if (in->primary.enabled) {
            if (s->second_pending && in->primary.start_ready &&
                !in->primary.blocked && !in->primary.reading &&
                in->primary.readable) {
              // the board checks the plan against the record.
              s->second_pending = false;
              s->second_run = s->result.second_request = true;
              Enter(s, kOperationRunArm, now);
            } else if (s->primary_pending && in->primary.start_ready &&
                       !in->primary.blocked && !in->primary.reading &&
                       !in->primary.readable) {
              s->primary_pending = s->second_run = false;
              s->result.run_request = true;
              Enter(s, kOperationRunArm, now);
            } else {
              s->primary_pending = s->second_pending = false;
              Enter(s, kOperationMenu, now);
            }
          } else {
            Enter(s, kOperationRunDummy, now);
          }
#endif
        }
        break;
#if HUIYA_TUNING_ENABLED
      case kOperationTuningMenu:
      case kOperationTuningArm:
      case kOperationTuningMove:
      case kOperationTuningResult:
        StepTuning(s, in, short_action, long_action, now);
        break;
#endif
      case kOperationUnsaved:
      case kOperationRunArm:
      case kOperationRun:
      case kOperationRunStop:
      case kOperationRunResult:
        break;
    }
  }
  if (in->primary.enabled && s->result.state == kOperationMenu &&
      (in->primary.reading || in->primary.blocked)) {
    Render(s, in, now);
    Rows(s, "UART reading", "Wait");
    return &s->result;
  }
  if (in->primary.enabled && s->result.state == kOperationMenu &&
      in->primary.flash_available &&
      (in->primary.flash_busy || in->primary.save_pending)) {
    // a start waits for the Flash op; say which.
    Render(s, in, now);
    char line[48];
    FlashProgress(&in->primary, line, sizeof(line));
    Rows(s, line, "Wait");
    return &s->result;
  }
  Render(s, in, now);
  return &s->result;
}
