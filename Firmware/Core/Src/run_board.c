#include "run_board.h"

#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

#include "crc32.h"
#include "fast_code.h"
#include "firmware_id.h"
#include "imu_body_frame.h"
#include "line_config.h"
#include "load_probe.h"
#include "main.h"
#include "motor_board.h"
#include "motor_heat.h"
#include "planner_job.h"
#include "record_flash_board.h"
#include "route_memory.h"
#include "route_store.h"
#include "run_input_board.h"
#include "run_markers.h"
#include "run_policy.h"
#include "run_record.h"
#include "second_plan.h"
#include "timing_probe.h"
#if HUIYA_RUNLOG_ENABLED
#include "run_log.h"
#endif
#include "uart_runtime.h"
#include "ui_board.h"

/* Who touches what:
   - The control task alone: the arm itself (run_record_state.h puts Prepare,
     Off, Finalize and Watch on the control task, and the run clock below has
     one writer), RunStep, RunStop, the handover, the motion history and the
     ring's producer side.
   - The background (record) task: the ring's consumer, the RunRecord while
     run_record_state lets it write, and the return.
   - Any task: the requests (arm, stop, supervisor brake) as volatile words. */

enum {
  kCyclesPerUs = 280,
  kFreshCycles = 560000,  // 2 ms: wheels and IMU, as tune_run.
  kLatePeriodUs = 2000,   // A control period over 2 ms is counted.
  kEncoderCountsPerTurn = 4096,
  kMaxCountStep = 256,  // Per 1 ms since the previous count.
  // a count step above the rate stops only
  // when it repeats this many periods in a row (3 ms).
  kCountJumpStop = 3,
  // the narrowed reach never falls below the last step plus
  // this, so the true count after a refused read still passes at speed
  // (5 m/s is about 236 counts a millisecond; 1 G adds about 0.5 a period).
  // Why: without it, above 128 counts a millisecond (half of kMaxCountStep)
  // the true read after one bad read falls outside allowed less the carried
  // step, is refused again, and the third refusal stops the run.
  kCountReachSlack = 16
};

volatile RunBoardSwd gRunBoardSwd = {.reject = kRunBoardSwdIdle};

// Requests from other tasks: written there, taken here.
static volatile bool arm_request, arm_inhibit;
static volatile bool arm_second; // the request is a second run.
static volatile uint32_t arm_result;
static bool swd_arm_pending;  // defaultTask only: copy arm_result to reject.
static volatile bool stop_request, supervisor_brake;
static volatile uint8_t stop_presses;
static bool wheel_brake;
static volatile RunBoardState board_state;
// volatile like tune_run's: the store must not move past
// board_state, or the demand stays open after the run.
static volatile uint32_t line_session;

static bool configured;
static RunBoardConfig config;         // Written only while Idle or Done.
static RunBoardConfig active_config;  // Control task's immutable arm snapshot.

// The control task's run clock (us since boot), the one clock of RunStep,
// RunStop's T0 offset and run_record_state.
static RunInputClock run_clock;
static _Atomic uint32_t reader_clock_ms;
static uint64_t NowUs(uint32_t cycles) {
  const uint64_t now_us = RunInputClockNow(&run_clock, cycles, kCyclesPerUs);
  atomic_store(&reader_clock_ms, (uint32_t)(now_us / 1000U));
  return now_us;
}
// The run clock at a moment age_cycles before the period's begin (its
// NowUs): floor of the same cycle count NowUs floors, so one
// moment maps to one us in every later period.
static uint64_t CyclesAgoUs(uint32_t age_cycles) {
  return RunInputClockAgo(&run_clock, age_cycles, kCyclesPerUs);
}

static uint32_t SampleAgeCycles(uint32_t begin, uint32_t received) {
  const uint32_t age = begin - received;
  return (int32_t)age < 0 ? 0U : age;
}
static uint32_t StepClock(void) { return DWT->CYCCNT; }

// RunStep is large and stepped every period: DTCM. The record's own storage
// lives in AXI SRAM; the record ring also belongs in DTCM (section 1.1).
static RunStep step;
static RunStepConfig step_config;
static RunStepSecondSetup second_setup;
static _Atomic uint32_t corner_plan_revision;
static RunBoardReasonView reason_snapshot;
static volatile uint32_t reasons_generation;
#if HUIYA_ANCHOR_BEEP || HUIYA_SLOW_BEEP
// Payload-free mailbox: control only stores true, background takes and clears.
_Static_assert(ATOMIC_BOOL_LOCK_FREE == 2, "run sounds require lock-free bool");
#endif
#if HUIYA_ANCHOR_BEEP
static atomic_bool anchor_sound;
#endif
#if HUIYA_SLOW_BEEP
static atomic_bool slow_sound;
#endif
static SpeedEstimate alternate_speed_estimator;
static RunBoardFusionView fusion_view;
static uint32_t fusion_accel_generation, fusion_accel_cycles;
// Control owner writes. Publish the cacheable SRAM to SWD after drive-off.
static SecondRunCrossLog advanced_cross_log HUIYA_SLOW_BSS
    __attribute__((aligned(32)));
static RouteMatchAnchorHistory anchor_history HUIYA_SLOW_BSS;
static RunPoseTrack pose_track HUIYA_SLOW_BSS; // control owner only.
_Static_assert(sizeof(RouteCrossMatch) == 36 &&
                   offsetof(SecondRunCrossLog, entries) == 12,
               "advanced_cross_log layout used by plan_view_decode.py");
static LineProcessConfig line_config;
static RunStop stop;
static RunPolicy policy;
static RunInputLineHandover handover;
static RunInputMotion motion;
// The last whole IMU sample: a read that meets the sensor task
// mid-write keeps it, and its receipt age decides if it is still fresh.
static RunInputImu imu;
// 's IMU hand-over (run_input_board.h): the weight w of the
// wheel-speed yaw, and the yaw time last given to RunStep with its IMU
// generation.
static RunInputImuHandover imu_handover;
// the IMU gap of this run (run_stop.h). Reset at
// each run's start with imu_handover.
_Static_assert((uint32_t)kRunStopImuBackUs ==
                   (uint32_t)kRunInputImuWeightRampUs,
               "the gap closes when the hand-over is back on the gyro");
static bool imu_gap, imu_good_run;
static uint64_t imu_gap_since_us, imu_good_since_us;
static RunRecordState record_state;
static LineCalSummary configured_cal, record_cal, second_cal;
static bool have_configured_cal, have_second_cal;
static uint32_t record_cal_generation;
static uint32_t record_generation;
static uint32_t record_view_generation;
// The generation of the last arm that recorded and started:
// only it publishes its result. A refused arm leaves it, a run without a
// record does not clear it.
static uint32_t armed_record_generation;
// The record task's result, tagged with its generation and published
// last: RunBoardRead shows it only for the run that recorded
// that generation, so a run without a record that arms
// while the earlier generation is being finished never shows its fields.
typedef struct {
  uint32_t generation;
  uint32_t points, events, intervals, record_id, record_fault;
  float start_goal_m; // 0 unless complete.
  RouteExclusionGaps gaps;
  bool record_complete, exclusions_complete;
} RecordResult;
static RecordResult record_result;
// The wheel radius of the generation being recorded, for its RAM export:
// a later arm without a record may change step_config.
static float record_wheel_radius_m;
// The firmware id of the image that made this record: a
// record loaded from Flash keeps its creator's id, 0 included, on export.
static uint32_t record_firmware_id;
static volatile RunBoardArmResult record_arm;
static volatile bool record_started;
static RunRecordQueue queue;
#if HUIYA_LOAD_PROBE
static uint32_t probe_queue_cycles[kRunRecordQueueSlots];
static uint32_t probe_repeats, probe_skips;
_Static_assert((unsigned)kLoadProbeStages == (unsigned)kRunStepStageCount,
               "F5 stage count");
#endif
static RunRecordMessage run_board_queue_slots[kRunRecordQueueSlots];
static RunRecord record HUIYA_SLOW_BSS;
static RouteStoreWriter ram_writer HUIYA_SLOW_BSS;
static volatile uint32_t ram_generation;
static uint32_t ram_crc, held_generation;
static bool ram_held;
static uint32_t ram_build_generation, ram_build_offset, ram_build_crc;
static volatile bool ram_building;

static uint64_t ReaderNow(void) {
  return (uint64_t)atomic_load(&reader_clock_ms) * 1000U;
}
bool RunBoardRecordReading(void) {
  return RunRecordStateReading(&record_state, ReaderNow());
}
bool RunBoardRecordDiscard(void) {
  return !arm_request && !RunBoardOwnsMotor() &&
         !RunBoardRecordFlashBusy() &&  // a save reads the record.
         RunRecordStateDiscard(&record_state, ReaderNow());
}
bool RunBoardRecordHold(uint32_t generation) {
  const RunRecordStateView v = RunRecordStateRead(&record_state);
  if (!v.readable || v.generation != generation ||
      generation != ram_generation || !ram_writer.sealed) {
    return false;
  }
  uint32_t g;
  if (RunRecordStateLease(&record_state, ReaderNow(), &g) !=
      kRecordLeaseGranted) {
    return false;
  }
  if (g != generation) {
    RunRecordStateLeaseEnd(&record_state, g);
    return false;
  }
  held_generation = g;
  ram_held = true;
  return true;
}
void RunBoardRecordRelease(void) {
  if (ram_held) {
    RunRecordStateLeaseEnd(&record_state, held_generation);
  }
  ram_held = false;
}
bool RunBoardRecordInfo(uint32_t* generation, uint32_t* size, uint32_t* crc) {
  if (generation == NULL || size == NULL || crc == NULL) {
    return false;
  }
  const RunRecordStateView v = RunRecordStateRead(&record_state);
  if (!v.readable || v.generation != ram_generation || !ram_writer.sealed ||
      ram_building) {
    return false;
  }
  const RunRecordStateView after = RunRecordStateRead(&record_state);
  if (!after.readable || after.generation != v.generation) {
    return false;
  }
  *generation = ram_generation;
  *size = kRouteStoreCommitOffset + kRouteStoreCommitBytes;
  *crc = ram_crc;
  return true;
}
bool RunBoardRecordData(uint32_t offset, uint8_t* data, size_t size) {
  if (size == 0 || size > kRouteStoreIoBytes) {
    return false;
  }
  // Expired handles cannot renew themselves and read a newer generation.
  if (!ram_held ||
      !RunRecordStateLeaseHeld(&record_state, held_generation, ReaderNow())) {
    return false;
  }
  uint32_t g;
  if (RunRecordStateLease(&record_state, ReaderNow(), &g) !=
          kRecordLeaseGranted ||
      g != held_generation) {
    return false;
  }
  return RouteStoreWriterRead(&ram_writer, offset, data, size) &&
         RunRecordStateLeaseHeld(&record_state, g, ReaderNow());
}

// The info section of the record in RAM: the RAM export and the Flash save
// write the same one.
static RouteStoreInfo RecordInfo(void) {
  const RunRecordLineIdentity* id = &record.record_identity;
  return (RouteStoreInfo){.record_id = record.fingerprint,
                          .line = {.geometry_id = id->geometry_id,
                                   .calibration_id = id->calibration_id,
                                   .black_line = id->black_line,
                                   .polarity_known = id->polarity_known,
                                   .known = id->known},
                          .wheel_radius_m = record_wheel_radius_m,
                          .firmware_id = record_firmware_id};
}

static bool BeginRam(uint32_t generation) {
  const RouteContract contract = {1, 1, kRouteMarkerQuietMm};
  const RouteStoreInfo info = RecordInfo();
  if (RouteStoreWriterInit(&ram_writer, &record.record, &record.exclusions,
                           &contract, &info, generation,
                           NULL) != kRouteStoreOk) {
    return false;
  }
  ram_build_generation = generation;
  ram_build_offset = 0;
  ram_build_crc = UINT32_MAX;
  ram_building = true;
  return true;
}

// At most 480 generated bytes per background pass. A short lease protects
// each read from a control-task Prepare; no lease is kept between passes.
static void PrepareRamStep(void) {
  const RunRecordStateView v = RunRecordStateRead(&record_state);
  if (!v.readable ||
      (v.generation == ram_generation && ram_writer.sealed && !ram_building)) {
    return;
  }
  uint32_t g;
  if (RunRecordStateLease(&record_state, ReaderNow(), &g) !=
      kRecordLeaseGranted) {
    return;
  }
  if (g != v.generation) {
    RunRecordStateLeaseEnd(&record_state, g);
    return;
  }
  if (!ram_building || ram_build_generation != g) {
    (void)BeginRam(g);
    RunRecordStateLeaseEnd(&record_state, g);
    return;
  }
  uint8_t bytes[kRouteStoreIoBytes];
  if (!ram_writer.sealed) {
    (void)RouteStoreWriterNext(&ram_writer, bytes, sizeof(bytes));
  } else {
    const uint32_t left =
        kRouteStoreCommitOffset + kRouteStoreCommitBytes - ram_build_offset;
    const size_t n = left < sizeof(bytes) ? left : sizeof(bytes);
    if (RouteStoreWriterRead(&ram_writer, ram_build_offset, bytes, n)) {
      ram_build_crc = Crc32Update(ram_build_crc, bytes, n);
      ram_build_offset += (uint32_t)n;
      if (n == left) {
        ram_crc = ram_build_crc ^ UINT32_MAX;
        ram_generation = g;
        ram_building = false;
      }
    }
  }
  RunRecordStateLeaseEnd(&record_state, g);
}
static RouteExclusionInterval
    intervals[kRouteExclusionMaxIntervals] HUIYA_SLOW_BSS;

/* ---- The first-run record in Flash ----
   defaultTask only: the background pass, the menu, UART and every arm (Post)
   run on it, so an arm or a discard never meets a save or load half-way.
   The save reads the sealed RAM record; the load owns the storage through
   RunRecordStateLoadBegin (Recording(g+1): not readable, Prepare Busy) and
   returns it Sealed or Discarded. A failure is only shown. */
enum {
  kFlashStepBudgetUs = 3000,  // Per background pass while an op runs.
  // The startup check's retry, and how long a pending save waits for the
  // outputs off before it is dropped (an arm is refused meanwhile).
  kFlashWaitUs = 1000000,
};
static uint32_t flash_save_generation;  // A complete first run to save.
static uint64_t flash_save_since_us;
// The save is reserved when the Done of a first run that stopped normally at
// the Goal is published (no automatic save after an abnormal stop), so
// an arm right after the stop cannot overtake it. Written
// by Finish (controlTask) only while no run can start, cleared here.
static volatile uint32_t flash_save_reserved;
static uint32_t flash_load_generation;  // Nonzero while a load owns it.
static RouteStoreInfo flash_load_info;
static uint64_t flash_inspect_us;
static bool flash_inspect_tried;

static bool FlashStopped(void) {
  return !arm_request && !RunBoardOwnsMotor() && RecordFlashBoardOutputsOff();
}

// The post-run save hook: a first run's record that came back complete.
static void FlashSaveAfterRun(uint32_t generation) {
  flash_save_generation = generation;
  flash_save_since_us = RecordFlashBoardNowUs();
}

bool RunBoardRecordFlashBusy(void) {
  RecordFlash* f = RecordFlashBoard();
  return f != NULL && (RecordFlashBusy(f) || flash_save_generation != 0U ||
                       flash_save_reserved != 0U);
}

void RunBoardRecordFlashRead(RunBoardRecordFlashView* out) {
  if (out == NULL) {
    return;
  }
  RecordFlash* f = RecordFlashBoard();
  const RunRecordStateView v = RunRecordStateRead(&record_state);
  *out = (RunBoardRecordFlashView){
      .available = f != NULL,
      .ram_readable = v.readable,
      .ram_record_id = v.readable ? record.fingerprint : 0U,
      .ram_calibration_id =
          v.readable ? record.record_identity.calibration_id : 0U,
      .save_pending = flash_save_generation != 0U || flash_save_reserved != 0U};
  if (f != NULL) {
    out->flash = RecordFlashRead(f);
  }
  out->ram_in_flash = out->ram_readable &&
                      out->flash.content == kRecordFlashValid &&
                      out->flash.summary.record_id == out->ram_record_id;
}

static RouteStoreReason FlashStartSave(RecordFlash* f) {
  const RouteStoreInfo info = RecordInfo();
  // The Begin checks the whole record unmasked in this pass: timed for
  // STATUS TIMING FLASH.
  const uint32_t t = RecordFlashBoardCycles();
  const RouteStoreReason r =
      RecordFlashBeginSave(f, &record.record, &record.exclusions, &info,
                           RecordFlashBoardOutputsOff());
  RecordFlashBoardNoteBegin(t);
  return r;
}

// The load ended (or was refused): the storage goes back Sealed with the
// loaded record, or Discarded ("no record" in RAM).
static void FlashFinishLoad(bool loaded, bool exclusions) {
  const uint32_t g = flash_load_generation;
  if (loaded) {
    const RouteStoreLineIdentity* line = &flash_load_info.line;
    const RunRecordLineIdentity id = {.geometry_id = line->geometry_id,
                                      .calibration_id = line->calibration_id,
                                      .black_line = line->black_line,
                                      .polarity_known = line->polarity_known,
                                      .known = line->known};
    record.fingerprint = flash_load_info.record_id;
    RunRecordSetLoadedIdentity(&record, &id);
    record.exclusions_present = exclusions;
    record_wheel_radius_m = flash_load_info.wheel_radius_m;
    record_firmware_id = flash_load_info.firmware_id;
  }
  flash_load_generation = 0U;
  (void)RunRecordStateLoadEnd(&record_state, g, loaded);
  RunRecordStateReturn(&record_state, g);  // PrepareRamStep exports it.
}

static void FlashEnded(RecordFlash* f) {
  const RecordFlashView v = RecordFlashRead(f);
  if (v.changed) {
    UartRuntimeStorageChanged();  // The raw catalog revision (object 2).
  }
  if (v.op == kRecordFlashOpLoad && flash_load_generation != 0U) {
    FlashFinishLoad(v.reason == kRouteStoreOk, v.exclusions_attached);
  }
}

// One background pass: step the running op, else start the pending save or
// the startup check. Nothing starts while an arm waits or a run drives.
static void FlashPass(void) {
  RecordFlash* f = RecordFlashBoard();
  if (f == NULL) {
    flash_save_generation = 0U;
    flash_save_reserved = 0U;
    return;
  }
  const uint32_t reserved = flash_save_reserved;
  if (reserved != 0U) {
    // Released once its record cannot be sealed any more: another
    // generation, Failed (the record watch, Off + 1 s), Discarded, or an
    // expired return. Sealed hands it over in RunBoardBackground.
    const RunRecordStateView v = RunRecordStateRead(&record_state);
    if (v.generation != reserved || v.return_expired ||
        (v.phase != kRecordRecording && v.phase != kRecordFinalizing &&
         v.phase != kRecordSealed)) {
      flash_save_reserved = 0U;
    }
  }
  if (RecordFlashBusy(f)) {
    flash_save_since_us = RecordFlashBoardNowUs();  // Waits behind the op.
    if (RecordFlashBoardStep(kFlashStepBudgetUs)) {
      FlashEnded(f);
    }
    return;
  }
  const uint64_t now_us = RecordFlashBoardNowUs();
  if (flash_save_generation != 0U) {
    const RunRecordStateView v = RunRecordStateRead(&record_state);
    if (!v.readable || v.generation != flash_save_generation ||
        now_us - flash_save_since_us >= kFlashWaitUs) {
      flash_save_generation = 0U;  // Discarded, replaced, or never stopped.
    } else if (FlashStopped() && FlashStartSave(f) != kRouteStoreBusy) {
      flash_save_generation = 0U;  // Started, or refused (shown).
    }
    return;
  }
  if (FlashStopped() && RecordFlashRead(f).content == kRecordFlashUnknown &&
      (!flash_inspect_tried || now_us - flash_inspect_us >= kFlashWaitUs)) {
    flash_inspect_tried = true;
    flash_inspect_us = now_us;
    (void)RecordFlashBeginInspect(f, RecordFlashBoardOutputsOff());
  }
}

RunBoardRecordFlashResult RunBoardRecordLoad(void) {
  RecordFlash* f = RecordFlashBoard();
  if (f == NULL || RunBoardRecordFlashBusy() || !FlashStopped()) {
    return kRunBoardRecordFlashBusy;
  }
  const RecordFlashView fv = RecordFlashRead(f);
  if (fv.content != kRecordFlashValid) {
    return kRunBoardRecordFlashNoRecord;
  }
  const RunRecordStateView v = RunRecordStateRead(&record_state);
  if (v.readable && record.fingerprint == fv.summary.record_id) {
    return kRunBoardRecordFlashSame;
  }
  // the store first, then the record state; the RAM record
  // and its plan change only once both are ours. A refusal changes nothing.
  // The plan steps on this task (PlanStep), so it is dropped in time below.
  const RouteStoreReason reserved = RecordFlashReserveLoad(f);
  if (reserved != kRouteStoreOk) {
    // Bank 2 held elsewhere (motor maintenance, the UART Flash window).
    return reserved == kRouteStoreBusy ? kRunBoardRecordFlashBusy
                                       : kRunBoardRecordFlashRefused;
  }
  uint32_t g;
  if (RunRecordStateLoadBegin(&record_state, ReaderNow(), &g) !=
      kRecordPrepared) {
    RecordFlashUnreserve(f);
    return kRunBoardRecordFlashBusy;  // A UART read or the last run's return.
  }
  RunBoardPlanCancel();  // Its plan reads the record being replaced.
  record_generation = g;
  record_cal_generation = 0U;  // This Flash record has no RAM optical summary.
  ram_generation = 0U;  // As an arm: the old export is gone.
  ram_building = false;
  flash_load_generation = g;
  const RunRecordStorage storage = {
      .points = gRouteRecordMemory.primary,
      .point_capacity = HUIYA_ROUTE_POINTS,
      .events = gRouteRecordMemory.events,
      .event_capacity = HUIYA_ROUTE_EVENTS,
      .intervals = intervals,
      .interval_capacity = kRouteExclusionMaxIntervals};
  const RouteStoreStorage destination = {
      .points = storage.points,
      .point_capacity = storage.point_capacity,
      .events = storage.events,
      .event_capacity = storage.event_capacity,
      .intervals = storage.intervals,
      .interval_capacity = storage.interval_capacity};
  if (!RunRecordInit(&record, &storage, kRouteRecordIntervalMm,
                     kRunRecordPollMs)) {
    // -: the Begin below never ran, so the reservation is ours
    // to give back (a refused Begin gives it back itself). Shown as the
    // load's result.
    RecordFlashRefuseLoad(f, kRouteStoreInput);
    FlashFinishLoad(false, false);
    return kRunBoardRecordFlashRefused;
  }
  if (RecordFlashBeginLoad(f, &destination, &record.record, &record.exclusions,
                           &flash_load_info,
                           RecordFlashBoardOutputsOff()) != kRouteStoreOk) {
    FlashFinishLoad(false, false);
    return kRunBoardRecordFlashRefused;
  }
  return kRunBoardRecordFlashStarted;
}

RunBoardRecordFlashResult RunBoardRecordSave(void) {
  RecordFlash* f = RecordFlashBoard();
  if (f == NULL || RunBoardRecordFlashBusy() || !FlashStopped()) {
    return kRunBoardRecordFlashBusy;
  }
  if (!RunRecordStateRead(&record_state).readable) {
    return kRunBoardRecordFlashNoRecord;
  }
  // Flash already holds this record: no erase.
  const RecordFlashView fv = RecordFlashRead(f);
  if (fv.content == kRecordFlashValid &&
      fv.summary.record_id == record.fingerprint) {
    return kRunBoardRecordFlashSame;
  }
  const RouteStoreReason r = FlashStartSave(f);
  return r == kRouteStoreOk     ? kRunBoardRecordFlashStarted
         : r == kRouteStoreBusy ? kRunBoardRecordFlashBusy
                                : kRunBoardRecordFlashRefused;
}

static uint32_t run_id, publish_generation;
// The last accepted request: its heat is taken even after a refused re-arm.
static uint32_t heat_id;
static uint64_t t0_us;
static uint32_t last_begin;
static bool have_last_begin;
static uint32_t last_count_cycles;  // read_cycles of last_count.
static bool have_last_count;
static uint16_t last_count[2];
// each wheel's last accepted step (counts), carried over
// a period whose step is above the rate; the counts so carried since
// last_count; and the run of such periods, per wheel.
static int32_t last_step_counts[2];
static int32_t carried_counts[2];
static uint32_t count_jump_run[2];
static double distance_m;
static uint32_t last_pair_generation;
static bool record_end_sent;
static bool record_stop_before_goal;
// the first run accepted the correct Goal marker (the
// gate's second gate while nothing had asked for a stop yet). From then on
// the record is finished and saved whatever stops the run afterwards (a lift,
// a course-out, a stall, a spin, the button, the bridges). Only a record that
// is broken itself (the record task's own Goal, capacity, drops) is not.
static bool record_goal_reached;
// This run drives without a record: the arm found the
// storage not free (not returned, expired, leased). The control task then
// never touches the queue, the record or record_state's phase, which still
// belong to the earlier generation and its record task.
static bool no_record;
static MotorHeat heat;
static MotorBoardHeatWindow heat_window;
static uint64_t heat_us;
static uint64_t heat_off_us;
static bool heat_followup;

static RunBoardView view;  // Control task; read with RunBoardRead.
static RunBoardLapView laps;
static uint32_t lap_event_id;

// A line strength 0..1 as n/200.
static uint8_t Strength200(float v) {
  return v > 0.0f ? v < 1.0f ? (uint8_t)(v * 200.0f + .5f) : 200U : 0U;
}

// the classifier state after the previous step, for the
// transitions counted in the view. Set at arm (MarkerWatchArm).
static struct {
  uint32_t discards, event_id;
  bool pending, blocked;
} marker_watch;

// A marker distance in mm, rounded; -1 if there is no frame.
static int32_t MarkerMm(const Marker* m) {
  if (!m->have_frame) {
    return -1;
  }
  const float v = m->furthest_m * 1000.0f;
  return v > 9999999.0f    ? 9999999
         : v < -9999999.0f ? -9999999
         : v >= 0.0f       ? (int32_t)(v + .5f)
                           : (int32_t)(v - .5f);
}

static void MarkerWatchArm(void) {
  const Marker* m = &step.markers.marker;
  marker_watch.discards = step.line_context_discards;
  marker_watch.event_id = m->event_id;
  marker_watch.pending = m->pending;
  marker_watch.blocked = m->blocked;
  view.marker_first_frame_mm = -1;
  view.marker_first_unblock_mm = -1;
  view.marker_peak_both_mm = -1;
  view.marker_end_mm = MarkerMm(m);
}

// the run's marker evidence for RAM status (display only).
static void ViewMarkers(const float reflection[4], bool valid) {
  const Marker* mk = &step.markers.marker;
  const int32_t mm = MarkerMm(mk);
  view.marker_context_discards =
      step.line_context_discards - marker_watch.discards;
  if (marker_watch.pending && !mk->pending &&
      mk->event_id == marker_watch.event_id) {
    ++view.marker_dropped_pending;
  }
  if (!marker_watch.blocked && mk->blocked) {
    ++view.marker_block_entries;
  }
  if (marker_watch.blocked && !mk->blocked &&
      view.marker_first_unblock_mm < 0) {
    view.marker_first_unblock_mm = mm;
  }
  if (mk->have_frame && view.marker_first_frame_mm < 0) {
    view.marker_first_frame_mm = mm;
  }
  view.marker_end_mm = mm;
  marker_watch.event_id = mk->event_id;
  marker_watch.pending = mk->pending;
  marker_watch.blocked = mk->blocked;
  if (valid) {
    uint8_t q[4];
    for (unsigned i = 0; i < 4U; ++i) {
      q[i] = Strength200(reflection[i]);
      if (q[i] > view.peak_marker[i]) {
        view.peak_marker[i] = q[i];
      }
    }
    const uint8_t both = q[2] < q[3] ? q[2] : q[3];
    if (both > view.peak_gi_go_both) {
      view.peak_gi_go_both = both;
      view.marker_peak_both_mm = mm;
      // Bit 4 (the former resume) has no counterpart now: 0.
      view.marker_peak_both_state =
          (uint8_t)((mk->blocked ? 1U : 0U) | (mk->pending ? 2U : 0U));
    }
  }
  const RunMarkers* m = &step.markers;
  view.marker_rejected = m->rejected;
  view.marker_crosses_before_start = m->crosses_before_start;
  view.marker_crosses = m->crosses;
  view.marker_corners = m->corners;
  view.marker_last_width_m = m->last_width_m;
  view.marker_last_sides = m->last_sides;
  view.marker_last_left_pairs = m->last_left_pairs;
  view.marker_last_right_pairs = m->last_right_pairs;
  // has no main-line-lost or straightness condition: these
  // tokens keep their place in the response and read 0.
  view.marker_last_lost_line = false;
  view.marker_last_post_straight = false;
  view.marker_last_wide = m->last_wide;
  view.marker_last_pre_straight = false;
}

static bool IsBrakingState(RunStopState s) {
  return s == kRunStopBraking || s == kRunStopHolding;
}

// the normal Goal stop is fully still (or done).
static bool GoalStopped(void) {
  return stop.normal &&
         (stop.state == kRunStopHolding ||
          (stop.state == kRunStopOff && stop.off_reason == kRunStopHoldDone));
}

bool RunBoardConfigure(const RunBoardConfig* c) {
  if (c == NULL || !(c->v_max_m_s > 0.0f) || !isfinite(c->v_max_m_s) ||
      !(c->a_decel_m_s2 > 0.0f) || !isfinite(c->a_decel_m_s2) ||
      !(c->step.wheel_radius_m > 0.0) || !isfinite(c->step.wheel_radius_m)) {
    return false;
  }
  const RunBoardState s = board_state;
  if (s == kRunBoardArmed || s == kRunBoardRunning || arm_request) {
    return false;
  }
  config = *c;
  have_configured_cal = LineCalSummarize(&c->cal, &configured_cal);
  configured = true;
  return true;
}

static RunBoardArmResult Post(bool inhibit_output, bool second) {
  if (!configured) {
    return kRunBoardArmNoConfig;
  }
  const RunBoardState s = board_state;
  if (s == kRunBoardArmed || s == kRunBoardRunning || arm_request ||
      RunBoardRecordFlashBusy()) {  // the store reads or writes it.
    return kRunBoardArmBusy;
  }
  if (!second) {
    // A first run prepares a new record: a build reading the old one stops
    // here, on defaultTask, before the control task can reset the record.
    RunBoardPlanCancel();
  }
  arm_inhibit = inhibit_output;
  arm_second = second;
  arm_result = (uint32_t)kRunBoardArmPending;
  stop_request = false;
  stop_presses = 0;
  wheel_brake = false;
  supervisor_brake = false;
  arm_request = true;  // Taken by the next control period.
  return kRunBoardArmOk;
}

RunBoardArmResult RunBoardArm(bool inhibit_output) {
  return Post(inhibit_output, false);
}

bool RunBoardOwnsMotor(void) {
  const RunBoardState s = board_state;
  return s == kRunBoardArmed || s == kRunBoardRunning;
}

// defaultTask: the menu calibration and the UART values as one RunBoardConfig
// (the first run's; a second run takes its own slot settings below).
// Large configuration is background-owned storage, not a stack object.
static RunBoardConfig ui_config;
static RunBoardArmResult UiConfig(void) {
  RunBoardConfig* const c = &ui_config;
  *c = (RunBoardConfig){
      .step = {.speed_source = kRunSpeedWheel,
               .steer = kLineSteerConfig,
               .marker_correction = true,
               .correction = kRouteFollowDefaultCorrectionConfig,
               .forward_uncertainty_m = .02f},
      .profile = {.max_step_s = .002f}};
  if (!UiBoardRunCalibration(&c->cal, &c->black_line)) {
    return kRunBoardArmNoCalibration;
  }
  VelocityConfig* v = &c->step.velocity;
  // Both radii come from wheel.radius below.
  *v = (VelocityConfig){.left_kt_nm_a = .00746378438f,
                        .right_kt_nm_a = .00746378438f,
                        .antiwindup_per_s = 30,
                        .period_us = 1000,
                        .max_step_us = 2000,
                        .max_sample_age_us = 2000,
                        .allocation = kVelocityPreserveYaw,
                        .stop_settle_m_s = .08f,
                        .stop_hold_m_s = .003f,
                        .stop_hold_rad_s = .03f};
  // Same UART sources as T:Line. The first-run policy still rejects speeds
  // below 0.5 m/s and Iq above 1.8 A; tuning time/distance limits
  // are not used.
  if (!UartRuntimeParamF32("tune.speed", &c->v_max_m_s) ||
      !UartRuntimeParamF32("tune.accel", &c->profile.accel_m_s2) ||
      !UartRuntimeParamF32("tune.decel", &c->profile.decel_m_s2) ||
      !UartRuntimeParamF32("tune.track", &v->track_m) ||
      !UartRuntimeParamF32("wheel.radius", &v->left_radius_m) ||
      !UartRuntimeParamF32("motor.iq_limit", &v->current_limit_a) ||
      !UartRuntimeParamF32("body.speed_kp", &v->speed_kp) ||
      !UartRuntimeParamF32("body.speed_ki", &v->speed_ki) ||
      !UartRuntimeParamF32("body.yaw_kp", &v->yaw_kp) ||
      !UartRuntimeParamF32("body.yaw_ki", &v->yaw_ki) ||
      !UartRuntimeParamF32("body.ff_mass", &v->mass_kg) ||
      !UartRuntimeParamF32("body.ff_drag", &v->drag_n_s_m) ||
      !UartRuntimeParamF32("body.ff_gain", &v->feedforward_gain) ||
      !UartRuntimeParamF32("body.ff_friction", &v->friction_n) ||
      !UartRuntimeParamF32("body.ff_yaw_inertia", &v->yaw_inertia_kg_m2) ||
      !UartRuntimeParamF32("line.lookahead_min",
                           &c->step.steer.follow.min_lookahead_m) ||
      !UartRuntimeParamF32("line.max_curvature",
                           &c->step.steer.follow.max_curvature_per_m) ||
      !UartRuntimeParamF32("line.max_yaw",
                           &c->step.steer.follow.max_yaw_rad_s) ||
      !UartRuntimeParamF32("line.lead_time",
                           &c->step.steer.response.lead_time_s) ||
      !UartRuntimeParamF32("line.filter_time",
                           &c->step.steer.response.filter_time_s) ||
      !UartRuntimeParamF32("line.lead_limit",
                           &c->step.steer.response.max_lead_per_m)) {
    return kRunBoardArmParams;
  }
  // One radius for both wheels, the distance and the record: the
  // run counts and records with the value it controls with.
  v->right_radius_m = v->left_radius_m;
  c->step.wheel_radius_m = (double)v->left_radius_m;
  c->a_decel_m_s2 = c->profile.decel_m_s2;
  return kRunBoardArmOk;
}

RunBoardArmResult RunBoardArmFromUi(bool inhibit_output) {
  if (RunBoardOwnsMotor() || arm_request) {
    return kRunBoardArmBusy;
  }
  RunBoardArmResult r = UiConfig();
  ui_config.step.first_goal_skip = UartRuntimeGoalSkip(false);
  ui_config.step.speed_source = (RunSpeedSource)UartRuntimeSpeedSource();
  (void)UartRuntimeParamF32("speed.jerk_max",
                            &ui_config.step.speed_jerk_max_m_s3);
  ui_config.step.marker_mirror = UartRuntimeMarkerMirror();
  ui_config.step.cross_fit_relaxed = UartRuntimeCrossFitRelaxed();
  ui_config.step.body_sat_hold = UartRuntimeBodySatHold();
  if (r == kRunBoardArmOk && !RunBoardConfigure(&ui_config)) {
    r = kRunBoardArmParams;
  }
  if (r != kRunBoardArmOk) {
    arm_result = r;
    return r;
  }
  r = RunBoardArm(inhibit_output);
  if (r == kRunBoardArmOk) {
    (void)UartRuntimeGoalSkip(true);
  }
  return r;
}

// ---- Second-run planning ----
enum {
  // One background pass (10 ms) gives the build at most 4 ms, in steps of
  // 64 work units; the UI and UART of the same pass still run.
  kPlanSliceCycles = 4000U * kCyclesPerUs,
  // with the motor outputs off (the robot waits for
  // its plan) the build may use 7 ms of the 10 ms pass. The UI (the cancel
  // long press) and UART keep their share of the same pass.
  kPlanSliceStoppedCycles = 7000U * kCyclesPerUs,
  kPlanStepBudget = 64U
};
// The plan's state: defaultTask moves it between every state but InUse; the
// control task alone takes Ready -> InUse at the arm and gives it back at
// Off. The plan and plan_view are written only by defaultTask and only while
// it holds Building (the control task reads them only while InUse).
static _Atomic uint32_t plan_state;
static RoutePlan second_plan;
static RoutePlanBuilder plan_builder;
// (Second 2): the coordinate path, built after the speed table in
// the same slices, then its density check (as planner_job.c GeometricStep).
typedef enum {
  kPlanPhaseSpeed = 0,
  kPlanPhasePath,
  kPlanPhaseDensityBegin,
  kPlanPhaseDensity
} PlanPhase;
static PlanPhase plan_phase;
static RoutePath second_path;
static RoutePathBuilder path_builder;
static RouteFollowBudgetCheck path_density;
static PlannerJob advanced_job HUIYA_SLOW_BSS;
static RouteOptResult advanced_result;
static RouteGuardPlan advanced_guard;
// the Corners the advanced plan lets re-anchor
// (RouteCornerUse), written before Ready like the plan, read by the run.
// A resumable stage after the planner job, run for every advanced plan
// whatever second.marker_anchor is, so the plan's time does not depend on it.
static uint32_t advanced_corner_use[(HUIYA_ROUTE_EVENTS + 31) / 32];
static RouteCornerUseBuilder advanced_corner_job;
static bool advanced_corner_stage;
static RunInputClock plan_clock;
// 3 KiB with the force summaries: AXI SRAM like the plan's rows
// it summarizes, not DTCM (the trace image's DTCM budget).
static float second_query_index[kRoutePlanQueryIndexPerBlock *
                                kRoutePlanQueryMaxBlocks] HUIYA_SLOW_BSS;
static RunBoardConfig plan_board_config;  // The values of the plan's arm.
static RoutePlanConfig plan_route_config;
static RouteForceModel plan_route_force HUIYA_SLOW_BSS;
static RouteCornerConfig plan_corner_config;
static float plan_current_override_a;  // Zero keeps the existing FOC limits.
static RunBoardPlanView plan_view;
// The build's time: Begin, the slices and the summary, each measured as wall
// time on defaultTask, so a preemption inside one counts (an upper bound of
// the CPU time; the waits between passes do not count).
static uint64_t plan_cycles;
// approximate attribution by the phase at the start of each
// advanced planner call. Begin is in 0; indexing and summary are total only.
static uint64_t phase_cycles[kPlannerJobPhases];
static bool active_second;  // Control task: this run holds the plan.
// the coordinate run's line-steer gain.
static const float kPathLineGain = .5f;
// second.path_gain of the plan's request (the start value
// kPathLineGain until a request). Written with plan_board_config, read at the
// arm of a coordinate run like plan_current_override_a.
static float plan_path_line_gain = kPathLineGain;
// second.line_fallback of the plan's request, taken like the gain.
static uint8_t plan_line_fallback;
static bool path_was_valid;  // Control task: last period's path_output.valid.
#if HUIYA_RUNLOG_ENABLED
static uint16_t run_log_kind;  // Set at arm for this run's RunLogBegin.
static bool run_log_route; // C with line fallback,: all X runs.
#if !HUIYA_FUSION_LOG_ENABLED
// keep all five values on the same control tick. No changes to the
// speed request, its preview, or the size of the 8000-record ring.
static int16_t PlanLogBus(uint16_t ms, int16_t voltage) {
  static int16_t fields[5];
  const unsigned phase = ms % 6U;
  if (phase != 0U) {
    return fields[phase - 1U];
  }
  for (unsigned i = 0; i < 5U; ++i) {
    fields[i] = INT16_MIN;
  }
  const SecondRun* run = &step.second_run;
  if (!step.view.second_stepped || !step.view.second_ok ||
      !run->target_updated || !step.second_output.valid) {
    return voltage;
  }
  if (step.path_output.valid) {
    fields[0] = TuneLogScale(step.path_output.progress_m, 100.f);
  }
  fields[1] = TuneLogScale(step.second_output.target_m_s, 1000.f);
  // SecondRunStep returns the curvature at the followed centre, or at
  // zero before Start. Read its point speed, not the minimum of the window.
  const float offset = step.view.second_input.progress_offset_m;
  const float progress =
      run->match.anchored
          ? run->match.progress_m + (isfinite(offset) ? offset : 0.f)
          : 0.f;
  float unused, curvature, speed;
  if (RoutePlanQueryWithPointSpeed(run->plan, progress, 0.f, &unused,
                                   &curvature, &speed)) {
    fields[2] = TuneLogScale(progress, 100.f);
    fields[3] = TuneLogScale(speed, 1000.f);
    fields[4] = TuneLogScale(curvature, 100.f);
  }
  return voltage;
}
#endif
#endif
static RunMarkers gate_markers HUIYA_SLOW_BSS;  // The Goal gate's window.

static bool PlanSetState(uint32_t from, RunBoardPlanState to) {
  return atomic_compare_exchange_strong(&plan_state, &from, (uint32_t)to);
}

_Static_assert((unsigned)kRunBoardPlanPhases == (unsigned)kPlannerJobPhases,
               "planner phase_us");

// record only: the boot-wide sensor wake and control wall maxima
// at the request (0) or at the build's end (1).
static void PlanMaxima(unsigned at) {
  plan_view.sensor_wake_max_us[at] = gTimingProbe.boot.sensor.wake_max_us;
  plan_view.control_wall_max_cycles[at] = gLoadProbeControl.wall_max;
}

// The build ends (Ready, Refused or Idle): its total and wall time, and the
// maxima at its end.
static void PlanFinish(RunBoardPlanState result) {
  plan_view.build_us = (uint32_t)(plan_cycles / kCyclesPerUs);
  for (unsigned i = 0; i < kPlannerJobPhases; ++i) {
    plan_view.phase_us[i] = (uint32_t)(phase_cycles[i] / kCyclesPerUs);
  }
  plan_view.wall_us =
      (uint32_t)RunInputClockNow(&plan_clock, DWT->CYCCNT, kCyclesPerUs);
  PlanMaxima(1U);
  plan_view.state = result;
}

// The speed table, and for a coordinate plan also its path, are ready.
static bool PlanUsable(void) {
  return second_plan.ready && (!plan_view.path || second_path.ready) &&
         (!plan_view.advanced || advanced_guard.ready);
}

// The run supervisor's Goal gate window with the Simulator's stop margin and
// delay (second_prepare), so the robot and the Simulator plan alike.
static SecondPlanSettings PlanSettings(const RunBoardConfig* c,
                                       const TuningSecondSlot* slot) {
  (void)RunMarkersInit(&gate_markers);
  float goal_decel_max = 6.f;
  (void)UartRuntimeParamF32("goal.decel_max", &goal_decel_max);
  return (SecondPlanSettings){
      .max_speed_m_s = c->v_max_m_s,
      .lateral_g = slot->lateral_g,
      .accel_m_s2 = c->profile.accel_m_s2,
      .decel_m_s2 = c->profile.decel_m_s2,
      .stop_clear_m = gate_markers.gate.config.clear_goal_m,
      .stop_limit_m = gate_markers.gate.config.stop_limit_m,
      .stop_margin_m = .15f,
      .stop_delay_s = .05f,
      .goal_decel_max_m_s2 = goal_decel_max,
      .start_distance_m = record.record.start_m,
      .planned_start = !slot->advanced,
      .curve_derate =
          slot->advanced && slot->curve_derate ? kSecondPlanCurveDerate : 0,
      .curve_scale = slot->curve_scale,
      .curve_spread_mm = slot->curve_spread_mm};
}

// A request that ends before building: the view shows this request's kind
// and none of the last plan's stage or counts.
static RunBoardPlanState PlanEnd(uint32_t from, RunBoardPlanState to,
                                 uint8_t slot, bool path, bool advanced) {
  if (!PlanSetState(from, to)) {
    return (RunBoardPlanState)atomic_load(&plan_state);
  }
  PlannerJobCancel(&advanced_job);
  plan_view = (RunBoardPlanView){
      .state = to, .slot = slot, .path = path, .advanced = advanced};
  return to;
}

static bool BeginAdvancedPlan(void) {
  const PlannerJobWorkspace workspace = {
      .path_points = gRoutePlanMemory.path,
      .shifts = gRoutePlanMemory.shifts,
      .plan_points = gRoutePlanMemory.plan,
      .event_progress_m = gRoutePlanMemory.event_progress_m,
      .visibility = gRoutePlanMemory.visibility,
      .point_capacity = HUIYA_ROUTE_POINTS,
      .event_capacity = HUIYA_ROUTE_EVENTS};
  const PlannerJobConfig job = {.speed = plan_route_config,
                                .mode = kPlannerJobAdvanced,
                                .work_budget = kPlanStepBudget,
                                .deadline_us = kPlannerJobMaxDeadlineUs};
  const RouteSmoothConfig shape = RouteSmoothHuiyaShape();
  plan_view.phase = 1;
  return PlannerJobBeginWidth(
      &advanced_job, &second_plan, &second_path, &advanced_result,
      &advanced_guard, &record.record, plan_view.record_id, &job, &shape,
      &ui_config.step.steer.track.process, &workspace, 0U, !MotorBoardActive());
}

RunBoardPlanState RunBoardPlanRequest(uint8_t slot) {
  const uint32_t s = atomic_load(&plan_state);
  if (s == kRunBoardPlanInUse || RunBoardOwnsMotor() || arm_request) {
    return (RunBoardPlanState)s;
  }
  TuningSecondSlot values;
  if (!UartRuntimeSecondSlot(slot, &values)) {
    return PlanEnd(s, kRunBoardPlanParams, slot, false, false);
  }
  const bool path = values.path || values.advanced;
  if (UiConfig() != kRunBoardArmOk) {
    return PlanEnd(s, kRunBoardPlanParams, slot, path, values.advanced);
  }
  // UiConfig read the first run's tune.speed; a
  // recovering second run drops to it (the record keeps no set speed).
  ui_config.step.second_slow_m_s = ui_config.v_max_m_s;
  ui_config.v_max_m_s = values.speed_m_s;
  ui_config.profile.accel_m_s2 = values.accel_m_s2;
  ui_config.profile.decel_m_s2 = values.decel_m_s2;
  ui_config.a_decel_m_s2 = values.decel_m_s2;
  ui_config.step.cross_correction = values.advanced && values.cross_correction;
  ui_config.step.cross_total_m = values.cross_total_m;
  ui_config.step.cross_pose = path ? values.cross_pose : 0U;
  // C re-anchors at every Corner, X at those its plan chooses. The
  // line runs (N and C) also with second.line_anchor.
  ui_config.step.marker_anchor =
      values.advanced ? values.marker_anchor
                      : values.line_anchor || (path && values.marker_anchor);
  ui_config.step.line_anchor = !values.advanced && values.line_anchor;
  ui_config.step.corner_use = values.advanced ? advanced_corner_use : NULL;
  ui_config.step.follow_window_m = values.advanced ? values.follow_window_m : 0;
  ui_config.step.speed_margin_per_m = values.speed_margin_per_m;  // N, C, X.
  ui_config.step.speed_window_reduction_pct = values.speed_window_reduction_pct;
  ui_config.step.steer.yaw.max_yaw_rad_s = values.yaw_limit_rad_s;
  ui_config.step.path_curvature_limit_per_m = values.path_curvature_limit_per_m;
  ui_config.step.second_distance_trim_permille = values.distance_trim_permille;
  if (values.current_override_a != 0.0f) {
    ui_config.step.velocity.current_limit_a = values.current_override_a;
  }
  const RunRecordStateView rv = RunRecordStateRead(&record_state);
  if (!rv.readable) {
    return PlanEnd(s, kRunBoardPlanNoRecord, slot, path, values.advanced);
  }
  const SecondPlanSettings settings = PlanSettings(&ui_config, &values);
  RoutePlanConfig route = SecondPlanConfig(&settings, &ui_config.step.velocity);
  RouteForceModel route_force;
  if (values.advanced) {
    route_force =
        SecondPlanForceModel(&ui_config.step.velocity, kSecondPlanNominalBusV);
    // A Ready plan keeps the supply estimate it was built against.
    route_force.voltage_v = plan_route_force.voltage_v;
    route.force_model = &route_force;
  }
  // Compare the scalar settings and X calibration by value.
  _Static_assert(offsetof(RoutePlanConfig, force_model) == 22 * sizeof(float),
                 "RoutePlanConfig settings must stay all float for memcmp");
  _Static_assert(
      sizeof(RouteCornerConfig) == sizeof(uint32_t) + 4 * sizeof(float),
      "RouteCornerConfig must have no padding for memcmp");
  if ((s == kRunBoardPlanReady || s == kRunBoardPlanBuilding) &&
      rv.generation == plan_view.generation &&
      record.fingerprint == plan_view.record_id && plan_view.slot == slot &&
      plan_view.path == path && plan_view.advanced == values.advanced &&
      plan_current_override_a == values.current_override_a &&
      plan_board_config.step.velocity.current_limit_a ==
          ui_config.step.velocity.current_limit_a &&
      memcmp(&plan_corner_config, &values.corner_config,
             sizeof(values.corner_config)) == 0 &&
      memcmp(&route, &plan_route_config,
             offsetof(RoutePlanConfig, force_model)) == 0 &&
      (route.force_model == NULL ||
       memcmp(&route_force, &plan_route_force, sizeof(route_force)) == 0)) {
    // The same record and plan values: kept. The rest of the values (gains,
    // calibration) are taken again for the arm; the plan does not use them.
    // Only defaultTask reads plan_board_config (RunBoardArmSecondFromUi).
    // second.path_gain does not shape the plan: it is taken again too.
    plan_board_config = ui_config;
    plan_path_line_gain = values.path_line_gain;
    plan_line_fallback = values.line_fallback;
    return (RunBoardPlanState)s;
  }
  if (!PlanSetState(s, kRunBoardPlanBuilding)) {
    return (RunBoardPlanState)atomic_load(&plan_state);
  }
  (void)atomic_fetch_add(&corner_plan_revision, 1U);
  plan_board_config = ui_config;
  plan_path_line_gain = values.path_line_gain;
  plan_line_fallback = values.line_fallback;
  PlannerJobCancel(&advanced_job);
  advanced_guard = (RouteGuardPlan){0};
  plan_current_override_a = values.current_override_a;
  if (route.force_model != NULL) {
    MotorBoardSupervisorView supply;
    MotorBoardSupervisorRead(&supply);
    const float bus_v =
        supply.bus_valid && isfinite(supply.bus_v) && supply.bus_v > 0
            ? fminf(supply.bus_v, kSecondPlanNominalBusV)
            : kSecondPlanNominalBusV;
    plan_route_force = SecondPlanForceModel(&ui_config.step.velocity, bus_v);
    route.force_model = &plan_route_force;
  }
  plan_route_config = route;
  plan_corner_config = values.corner_config;
  plan_view = (RunBoardPlanView){.state = kRunBoardPlanBuilding,
                                 .generation = rv.generation,
                                 .record_id = record.fingerprint,
                                 .path = path,
                                 .advanced = values.advanced,
                                 .slot = slot};
  plan_phase = kPlanPhaseSpeed;
  advanced_corner_stage = false;
  second_path.ready = false;
  PlanMaxima(0U);
  const uint32_t begin = DWT->CYCCNT;
  plan_clock = (RunInputClock){.cycles = begin};
  const bool begun =
      values.advanced
          ? BeginAdvancedPlan()
          : RoutePlanBegin(&plan_builder, &second_plan, &record.record,
                           &plan_route_config, gRoutePlanMemory.plan,
                           HUIYA_ROUTE_POINTS);
  plan_cycles = DWT->CYCCNT - begin;
  memset(phase_cycles, 0, sizeof phase_cycles);
  phase_cycles[0] = plan_cycles;
  if (!begun) {
    second_plan.ready = false;
    plan_view.fail =
        values.advanced ? kRunBoardPlanFailPath : kRunBoardPlanFailSpeed;
    PlanFinish(kRunBoardPlanRefused);
    atomic_store(&plan_state, (uint32_t)kRunBoardPlanRefused);
    return kRunBoardPlanRefused;
  }
  return kRunBoardPlanBuilding;
}

void RunBoardPlanCancel(void) {
  if (PlanSetState(kRunBoardPlanBuilding, kRunBoardPlanIdle)) {
    PlannerJobCancel(&advanced_job);
    PlanFinish(kRunBoardPlanIdle);
    second_plan.ready = false;
    second_path.ready = false;
  }
}

void RunBoardPlanRead(RunBoardPlanView* out) {
  if (out == NULL) {
    return;
  }
  *out = plan_view;  // defaultTask's own; a torn copy is a display matter.
  out->state = (RunBoardPlanState)atomic_load(&plan_state);
}

// Start -> Goal at the speeds the plan reaches, and the highest of them
// (display and only).
static float PlanPredictedS(const RoutePlan* p, float* top_m_s) {
  double t = 0;
  float before = RoutePlanReach(p, 0, 0);
  *top_m_s = before;
  for (size_t i = 1; i < p->count; ++i) {
    const RoutePlanPoint* a = &p->points[i - 1];
    const RoutePlanPoint* b = &p->points[i];
    const double ds = (double)b->distance_m - (double)a->distance_m;
    const float reached = RoutePlanReach(p, i, before);
    const double v = ((double)before + (double)reached) * .5;
    before = reached;
    *top_m_s = fmaxf(*top_m_s, reached);
    if (a->distance_m >= 0 && b->distance_m <= p->length_m && ds > 0 && v > 0) {
      t += ds / v;
    }
  }
  return (float)t;
}

// defaultTask, every pass. The record storage is written by this same task
// (the record ring's consumer) and only for a newer generation, so a build
// that finds its generation still readable reads an unchanged record; one
// that finds it gone is abandoned (a first run armed meanwhile).
static void PlanStep(void) {
  if (atomic_load(&plan_state) != kRunBoardPlanBuilding) {
    return;
  }
  const RunRecordStateView rv = RunRecordStateRead(&record_state);
  if (!rv.readable || rv.generation != plan_view.generation) {
    PlannerJobCancel(&advanced_job);
    second_plan.ready = false;
    if (PlanSetState(kRunBoardPlanBuilding, kRunBoardPlanNoRecord)) {
      PlanFinish(kRunBoardPlanNoRecord);
    }
    return;
  }
  const uint32_t begin = DWT->CYCCNT;
  // Every pass, so the clock never misses a DWT wrap (wall_us).
  (void)RunInputClockNow(&plan_clock, begin, kCyclesPerUs);
  RunBoardPlanFail fail = kRunBoardPlanFailNone;
  bool done = false;
  const uint32_t slice =
      MotorBoardActive() ? kPlanSliceCycles : kPlanSliceStoppedCycles;
  while (!done && fail == kRunBoardPlanFailNone &&
         DWT->CYCCNT - begin < slice) {
    if (plan_view.advanced && advanced_corner_stage) {
      // Counted in the last planner phase, like the closing summary.
      const uint32_t step_begin = DWT->CYCCNT;
      done = !RouteCornerUseStep(&advanced_corner_job, kPlanStepBudget);
      phase_cycles[kPlannerJobPhases - 1U] += DWT->CYCCNT - step_begin;
      continue;
    }
    if (plan_view.advanced) {
      const uint32_t step_begin = DWT->CYCCNT;
      const uint64_t now_us =
          RunInputClockNow(&plan_clock, step_begin, kCyclesPerUs);
      const unsigned step_phase = advanced_job.phase;
      const PlannerJobStatus status =
          PlannerJobStep(&advanced_job, now_us, !MotorBoardActive());
      // The closing summary step (past the last phase) counts in the last.
      phase_cycles[step_phase < kPlannerJobPhases ? step_phase
                                                  : kPlannerJobPhases - 1U] +=
          DWT->CYCCNT - step_begin;
      // Publication follows the last planner step and keeps its number.
      const unsigned phase = advanced_job.phase + 1U;
      plan_view.phase = phase > kPlannerJobPhases ? kPlannerJobPhases : phase;
      if (status == kPlannerJobDone) {
        if (!RoutePlanPrepareQueryIndex(&second_plan, second_query_index,
                                        kRoutePlanQueryMaxBlocks)) {
          fail = kRunBoardPlanFailSpeed;
        } else {
          // None chosen leaves X on crossings only; never a refusal.
          advanced_corner_stage = RouteCornerUseBegin(
              &advanced_corner_job, &second_plan, &second_path,
              advanced_corner_use, (HUIYA_ROUTE_EVENTS + 31) / 32);
          done = !advanced_corner_stage;
        }
      } else if (status != kPlannerJobRunning) {
        fail = advanced_job.reason == kPlannerJobDensity
                   ? kRunBoardPlanFailDensity
                   : kRunBoardPlanFailPath;
      }
      continue;
    }
    switch (plan_phase) {
      case kPlanPhaseSpeed: {
        const RoutePlanBuildStatus status =
            RoutePlanStep(&plan_builder, kPlanStepBudget);
        if (status == kRoutePlanBuildRunning) {
          break;
        }
        if (status != kRoutePlanBuildDone ||
            !RoutePlanPrepareQueryIndex(&second_plan, second_query_index,
                                        kRoutePlanQueryMaxBlocks)) {
          fail = kRunBoardPlanFailSpeed;
        } else if (!plan_view.path) {
          done = true;
        } else if (RoutePathBegin(&path_builder, &second_path, &record.record,
                                  gRoutePlanMemory.path, HUIYA_ROUTE_POINTS)) {
          plan_phase = kPlanPhasePath;
        } else {
          fail = kRunBoardPlanFailPath;
        }
        break;
      }
      case kPlanPhasePath: {
        const RoutePathStatus status =
            RoutePathStep(&path_builder, kPlanStepBudget);
        if (status == kRoutePathDone && second_path.ready) {
          plan_phase = kPlanPhaseDensityBegin;
        } else if (status != kRoutePathRunning) {
          fail = kRunBoardPlanFailPath;
        }
        break;
      }
      case kPlanPhaseDensityBegin:
        if (RouteFollowBudgetBegin(&path_density, &second_path)) {
          plan_phase = kPlanPhaseDensity;
        } else {
          fail = kRunBoardPlanFailDensity;
        }
        break;
      case kPlanPhaseDensity: {
        const RouteFollowBudgetStatus status =
            RouteFollowBudgetStep(&path_density, kPlanStepBudget);
        if (status == kRouteFollowBudgetPassed) {
          done = true;
        } else if (status != kRouteFollowBudgetRunning) {
          fail = kRunBoardPlanFailDensity;
        }
        break;
      }
      default:
        fail = kRunBoardPlanFailSpeed;
        break;
    }
  }
  ++plan_view.passes;
  if (!done && fail == kRunBoardPlanFailNone) {
    plan_cycles += DWT->CYCCNT - begin;
    return;
  }
  if (done) {
    // All table and record scans belong to the background plan, before
    // Ready publishes immutable data for the control task's arm.
    static RunStepConfig setup = {.plan = &second_plan,
                                  .record = &record.record,
                                  .exclusions = &record.exclusions,
                                  .path = &second_path};
    setup.kind = plan_view.advanced ? kRunAdvanced
                 : plan_view.path   ? kRunPath
                                    : kRunBasic;
    setup.corner_use = plan_board_config.step.corner_use;
    if (!RunStepPrepareSecond(&setup, &second_setup, &plan_corner_config)) {
      fail = plan_view.path ? kRunBoardPlanFailPath : kRunBoardPlanFailSpeed;
    }
  }
  if (fail != kRunBoardPlanFailNone) {
    // A path that cannot be built refuses this plan only: Second 1 plans
    // again on its own request (7, no new stop).
    second_plan.ready = false;
    second_path.ready = false;
    plan_view.fail = fail;
    plan_cycles += DWT->CYCCNT - begin;
    PlanFinish(kRunBoardPlanRefused);
    (void)PlanSetState(kRunBoardPlanBuilding, kRunBoardPlanRefused);
    return;
  }
  plan_view.work =
      (uint32_t)(plan_view.advanced
                     ? advanced_job.total_work + advanced_corner_job.total_work
                     : plan_builder.total_work);
  if (plan_view.path) {
    if (!plan_view.advanced) {
      plan_view.work +=
          (uint32_t)(path_builder.total_work + path_density.total_work);
    }
    plan_view.path_points = (uint32_t)second_path.count;
  }
  plan_view.length_m = second_plan.length_m;
  plan_view.predicted_s =
      PlanPredictedS(&second_plan, &plan_view.max_speed_m_s);
  plan_cycles += DWT->CYCCNT - begin;  // The summary above included.
  PlanFinish(kRunBoardPlanReady);
  (void)PlanSetState(kRunBoardPlanBuilding, kRunBoardPlanReady);
}

RunBoardArmResult RunBoardArmSecondFromUi(bool inhibit_output, uint8_t slot) {
  if (RunBoardOwnsMotor() || arm_request) {
    return kRunBoardArmBusy;
  }
  // The slot and its captured kind belong to this Ready plan.
  if (atomic_load(&plan_state) != kRunBoardPlanReady ||
      plan_view.slot != slot) {
    arm_result = kRunBoardArmPlan;
    return kRunBoardArmPlan;
  }
  ui_config = plan_board_config;
  ui_config.step.goal_brake_now = UartRuntimeGoalBrakeNow();
  ui_config.step.speed_source = (RunSpeedSource)UartRuntimeSpeedSource();
  (void)UartRuntimeParamF32("speed.jerk_max",
                            &ui_config.step.speed_jerk_max_m_s3);
  // the direction the second run runs; the record
  // must have been taken the same way (the operator's setting, not checked).
  ui_config.step.marker_mirror = UartRuntimeMarkerMirror();
  ui_config.step.cross_fit_relaxed = UartRuntimeCrossFitRelaxed();
  ui_config.step.body_sat_hold = UartRuntimeBodySatHold();
  if (!RunBoardConfigure(&ui_config)) {
    arm_result = kRunBoardArmParams;
    return kRunBoardArmParams;
  }
  return Post(inhibit_output, true);
}

void RunBoardRequestStop(void) {
  stop_request = true;
  if (stop_presses != UINT8_MAX) {
    ++stop_presses;
  }
}

bool RunBoardSupervisorBrake(void) {
  const RunBoardState s = board_state;
  if (s != kRunBoardArmed && s != kRunBoardRunning) {
    return false;
  }
  supervisor_brake = true;
  // A board that turned Done meanwhile no longer brakes: the caller cuts.
  return board_state == kRunBoardArmed || board_state == kRunBoardRunning;
}

bool RunBoardRecordFatal(void) { return RunRecordStateFatal(&record_state); }

void RunBoardReadAnchor(RunBoardAnchorView* out) {
  if (out == NULL) {
    return;
  }
  const RouteMatch* m = &step.second_run.match;
  const RunMarkers* k = &step.markers;
  *out = (RunBoardAnchorView){.on = m->marker_anchor,
                              .log = m->anchor_log,
                              .accepted = m->accepted,
                              .crosses = k->crosses,
                              .cross_anchors = k->cross_anchors,
                              .speed_window_m = step.second_run.speed_window_m,
                              .pose = step.cross_pose};
  memcpy(out->marker_rejected_by_reason, k->rejected_by_reason,
         sizeof out->marker_rejected_by_reason);
}

bool RunBoardReadCorners(bool advanced, uint32_t index,
                         RunBoardCornerView* out) {
  const uint32_t revision = atomic_load(&corner_plan_revision);
  const uint32_t state = atomic_load(&plan_state);
  const RunRecordStateView rv = RunRecordStateRead(&record_state);
  if (out == NULL ||
      (state != kRunBoardPlanReady && state != kRunBoardPlanInUse) ||
      !rv.readable || rv.generation != plan_view.generation ||
      advanced != second_setup.corners.advanced) {
    return false;
  }
  const RouteCornerMask* mask = &second_setup.corners.masks[advanced];
  *out = (RunBoardCornerView){.chosen = mask->chosen};
  memcpy(out->skipped, mask->skipped, sizeof out->skipped);
  if (index < mask->chosen) {
    // The backing array stays allocated even if a newer plan or record
    // replaces this view. Do not dereference the rebuildable matching state.
    const size_t events = record.record.event_count;
    const float start = record.record.start_m;
    for (size_t i = 0; i < events && i < HUIYA_ROUTE_EVENTS; ++i) {
      if (RouteCornerSelected(mask, i) && index-- == 0U) {
        out->position_m = gRouteRecordMemory.events[i].position_m - start;
        out->have_position = true;
        break;
      }
    }
  }
  return atomic_load(&plan_state) == state &&
         atomic_load(&corner_plan_revision) == revision &&
         RunRecordStateRead(&record_state).generation == rv.generation;
}

bool RunBoardReadCorrection(uint32_t index, RunBoardCorrectionView* out) {
  if (out == NULL || board_state != kRunBoardDone || arm_request ||
      !record_started || !view.second) {
    return false;
  }
  const uint64_t started = t0_us;
  const RouteMatch* m = &step.second_run.match;
  *out = (RunBoardCorrectionView){
      .mode = view.second_advanced ? 'X'
              : view.second_path   ? 'C'
                                   : 'N',
      .run_us = (uint32_t)started,
      .accepted = m->accepted,
      .accepted_cross = m->accepted_cross,
      .target_m = m->target_offset_m - m->anchor_offset_m,
      .applied_m = m->offset_m - m->anchor_offset_m};
  if (view.second_advanced && !m->marker_anchor) {
    out->count = advanced_cross_log.count;
    out->omitted = advanced_cross_log.dropped;
    if (index < out->count) {
      out->have_entry = true;
      out->kind = kRouteCrossAnchor;
      out->entry = advanced_cross_log.entries[index];
    }
  } else if (m->anchor_log.history != NULL) {
    const RunRecordStateView state = RunRecordStateRead(&record_state);
    if (state.readable && laps.generation == state.generation &&
        laps.record_id == record.fingerprint) {
      out->count = m->accepted < kRouteMatchAnchorHistory
                       ? m->accepted
                       : kRouteMatchAnchorHistory;
    }
    out->omitted = m->accepted - out->count;
    if (index < out->count) {
      const uint32_t at = (out->omitted + index) % kRouteMatchAnchorHistory;
      const RouteMatchAnchorPosition* h = &anchor_history.positions[at];
      const RouteEvent* event = &m->route->events[h->event_index];
      out->have_entry = true;
      out->kind = event->kind;
      out->entry = (RouteCrossMatch){
          .primary_id = event->id,
          .primary_m = event->position_m - m->route->start_m,
          .observed_m = h->detected_m + m->anchor_offset_m,
          .residual_m = (float)anchor_history.correction_mm[at] * .001f,
          .reason = kRouteMatchNoRejection};
    }
  }
  return board_state == kRunBoardDone && !arm_request && t0_us == started;
}

uint32_t RunBoardRecordCalibration(LineCalSummary* summary) {
  const RunRecordStateView state = RunRecordStateRead(&record_state);
  if (summary == NULL || !state.readable || state.generation == 0 ||
      state.generation != record_cal_generation || arm_request) {
    return 0;
  }
  RUN_RECORD_PUBLISH_BARRIER();
  *summary = record_cal;
  RUN_RECORD_PUBLISH_BARRIER();
  return RunRecordStateRead(&record_state).generation == state.generation &&
                 !arm_request
             ? state.generation
             : 0U;
}

bool RunBoardReadSecondCalibration(LineCalSummary* summary) {
  if (summary == NULL || arm_request || !have_second_cal) {
    return false;
  }
  RUN_RECORD_PUBLISH_BARRIER();
  *summary = second_cal;
  RUN_RECORD_PUBLISH_BARRIER();
  return !arm_request;
}

bool RunBoardReadReasons(RunBoardReasonView* out) {
  if (board_state != kRunBoardDone || arm_request) {
    return false;
  }
  const uint32_t generation = reasons_generation;
  RUN_RECORD_PUBLISH_BARRIER();
  *out = reason_snapshot;
  RUN_RECORD_PUBLISH_BARRIER();
  return board_state == kRunBoardDone && !arm_request &&
         generation == reasons_generation;
}

void RunBoardRead(RunBoardView* out) {
  if (out == NULL) {
    return;
  }
  // The control task preempts the reader; a torn view is a display matter.
  *out = view;
  const uint32_t shown = record_view_generation;
  if (shown != 0U && record_result.generation == shown) {
    RUN_RECORD_PUBLISH_BARRIER();
    out->points = record_result.points;
    out->events = record_result.events;
    out->intervals = record_result.intervals;
    out->record_id = record_result.record_id;
    out->record_fault = record_result.record_fault;
    out->record_start_goal_m = record_result.start_goal_m;
    out->record_complete = record_result.record_complete;
    out->exclusions_complete = record_result.exclusions_complete;
  }
  out->state = board_state;
  out->last_arm = (RunBoardArmResult)arm_result;
  out->record_arm = record_arm;
  out->record_started = record_started;
  out->record = RunRecordStateRead(&record_state);
  // The record the reply names may be the earlier generation (a run without
  // a record): its id, not this run's empty result.
  const uint32_t published = record_result.generation;
  RUN_RECORD_PUBLISH_BARRIER();
  if (published != 0U) {  // Also during and after a second run.
    out->record_gaps = record_result.gaps.count;
    out->record_gap_m = record_result.gaps.distance_m;
    out->record_gap_max_m = record_result.gaps.max_m;
  }
  const uint32_t id = record_result.record_id;
  RUN_RECORD_PUBLISH_BARRIER();
  out->readable_record_id = published != 0U &&
                                    published == out->record.generation &&
                                    record_result.generation == published
                                ? id
                                : 0U;
}

bool RunBoardReadLaps(RunBoardLapView* out) {
  if (board_state != kRunBoardDone || arm_request ||
      arm_result != kRunBoardArmOk || !view.second || !record_started) {
    return false;
  }
  *out = laps;
  return true;
}

bool RunBoardReadFusion(RunBoardFusionView* out) {
  if (out == NULL || board_state != kRunBoardDone || arm_request ||
      arm_result != kRunBoardArmOk || !record_started) {
    return false;
  }
  const uint32_t generation = gTimingProbe.generation;
  RUN_RECORD_PUBLISH_BARRIER();
  *out = fusion_view;
  RUN_RECORD_PUBLISH_BARRIER();
  return board_state == kRunBoardDone && !arm_request &&
         arm_result == kRunBoardArmOk && out->samples != 0U &&
         out->generation == generation && gTimingProbe.generation == generation;
}

#if HUIYA_ANCHOR_BEEP
bool RunBoardTakeAnchorSound(void) {
  return atomic_exchange_explicit(&anchor_sound, false, memory_order_relaxed);
}
#endif
#if HUIYA_SLOW_BEEP
bool RunBoardTakeSlowSound(void) {
  return atomic_exchange_explicit(&slow_sound, false, memory_order_relaxed);
}
#endif

void RunBoardInit(void) {
#if HUIYA_RUNLOG_ENABLED
  RunLogInit();
#endif
  RunRecordStateInit(&record_state);
  record_cal_generation = 0U;
  have_second_cal = false;
  reason_snapshot = (RunBoardReasonView){0};
  reasons_generation = 0;
#if HUIYA_ANCHOR_BEEP
  atomic_store_explicit(&anchor_sound, false, memory_order_relaxed);
#endif
#if HUIYA_SLOW_BEEP
  atomic_store_explicit(&slow_sound, false, memory_order_relaxed);
#endif
  board_state = kRunBoardIdle;
  run_clock.cycles = DWT->CYCCNT;
}

static void CloseOptics(void) {
  const uint32_t session = line_session;
  line_session = 0U;
  if (session != 0U) {
    RunInputOpticsEnd(session);
  }
}

// The one reader of the heat sums (section 4.5.5): at Off and again before
// the next request. motor_board refuses a new request while a sample of the
// last run is untaken, so a re-arm without this take is refused for good.
static void TakeHeat(void) {
  MotorBoardHeatWindow window = {{0}, {0}};
  if (heat_id != 0U && MotorBoardExternalHeatTake(heat_id, &window)) {
    for (unsigned side = 0; side < 2; ++side) {
      view.heat_sum_sq_a2[side] += window.sum_sq_a2[side];
      view.heat_count[side] += window.count[side];
      heat_window.sum_sq_a2[side] += window.sum_sq_a2[side];
      heat_window.count[side] += window.count[side];
    }
  }
}

static bool RecordEndEligible(void) {
  if (stop.state != kRunStopOff) {
    return false;
  }
  if (record_goal_reached) {
    return true; //.
  }
  if (record_stop_before_goal) {
    return false;
  }
  if (GoalStopped()) {
    return true;
  }
  const uint32_t allowed = RUN_STOP_BIT(kRunStopButton) |
                           RUN_STOP_BIT(kRunStopWheelStale) |
                           RUN_STOP_BIT(kRunStopImuStale);
  // The record task still needs its own accepted and frozen Goal after
  // draining the queue. The stop result and its display are independent.
  return step.markers.gate.gates == 2U && stop_presses < 2U &&
         stop.fault_reasons != 0U && (stop.fault_reasons & ~allowed) == 0U;
}

// Every stop of the drive ends here once: bridges off, RunStep disabled, the
// record's watches started and its end published, the optics demand closed.
// record only, the largest own time of one part (gLoadProbeBoard).
#if HUIYA_LOAD_PROBE
static inline LoadProbeStamp BoardProbeBegin(void) {
  return LoadProbeStampRead(&DWT->CYCCNT);
}
static inline uint32_t BoardProbeEnd(volatile uint32_t* maximum,
                                     LoadProbeStamp begin) {
  const uint32_t own = LoadProbeOwn(begin, LoadProbeStampRead(&DWT->CYCCNT));
  LoadProbeBegin(&gLoadProbeBoard.sequence);
  LoadProbeMax(maximum, own);
  LoadProbeEnd(&gLoadProbeBoard.sequence);
  return own;
}
static const uint32_t kBoardProbeLongCycles = 500U * kCyclesPerUs;
#endif

static void FinishParts(uint64_t now_us, bool started);
static void Finish(uint64_t now_us, bool started) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = BoardProbeBegin();
  FinishParts(now_us, started);
  BoardProbeEnd(&gLoadProbeBoard.finish_max, probe);
#else
  FinishParts(now_us, started);
#endif
}
static void FinishParts(uint64_t now_us, bool started) {
  MotorBoardStop();
  TakeHeat();
  heat_off_us = now_us;
  heat_followup = true;
  RunStepDisable(&step, now_us);
  if (no_record) {
    // Nothing was prepared: the earlier generation stays with its record task.
  } else if (started) {
    (void)RunRecordStateOff(&record_state, now_us);
    if (!record_end_sent) {
      RunRecordEnd end = RunStepRecordEnd(&step);
      end.may_finalize = RecordEndEligible();
      (void)RunRecordQueueEnd(&queue, &end);
      record_end_sent = true;
    }
  } else {
    // Not started: nothing was produced; the empty run is finalized as lost.
    const RunRecordEnd end = {.run = step.record_run};
    (void)RunRecordQueueEnd(&queue, &end);
    (void)RunRecordStateOff(&record_state, now_us);
    record_end_sent = true;
  }
  if (!no_record) {
    (void)RunRecordStateFinalize(&record_state);
  }
  view.stop_state = stop.state;
  view.request_reason = stop.request_reason;
  view.fault_reason = stop.fault_reason;
  view.off_reason = stop.off_reason;
  view.normal = stop.normal;
  view.goal_stopped = view.goal_stopped || GoalStopped();
  // reserved before Done.: also after any stop
  // once the correct Goal was accepted.
  if (!no_record && started &&
      (GoalStopped() || (record_goal_reached && stop.state == kRunStopOff))) {
    flash_save_reserved = record_generation;
  }
  view.step_fault = step.fault;
  if (view.second && started) {
    view.second_gate_distances = RunGateDistancesMm(&step.markers.gate);
  }
  if (view.second_path && started) {
    view.steering_record = step.steering_record;
  }
  if (view.second_advanced) {
    SCB_CleanDCache_by_Addr((uint32_t*)&advanced_cross_log,
                            sizeof(advanced_cross_log));
  }
#if HUIYA_RUNLOG_ENABLED
  // T0で即OFFになった場合も、物理出力を止めた後に空の世代を残す。
  // 通常のT0はIq公開後に開始済み。T0前の中断は旧ログを保持する。
  if (started && now_us == t0_us) {
    RunLogBeginRoute(run_log_kind, run_log_route);
  }
  const RunStopReason reason = stop.fault_reason != kRunStopNone
                                   ? stop.fault_reason
                                   : stop.request_reason;
  RunLogEnd((uint16_t)reason);
#endif
  TimingWindowEnd();
  if (started && step_config.course) {
    if (active_second) {
      memcpy(reason_snapshot.second_fit, step.markers.marker.anchor_fit,
             sizeof reason_snapshot.second_fit);
      memcpy(reason_snapshot.slow_periods, step.second_run.slow_periods,
             sizeof reason_snapshot.slow_periods);
      memcpy(reason_snapshot.slow_hold, step.slow_hold,
             sizeof reason_snapshot.slow_hold);
      reason_snapshot.second_kind = step_config.kind;
      reason_snapshot.have_second = true;
      reason_snapshot.second_speed_source = (uint8_t)step_config.speed_source;
    } else {
      memcpy(reason_snapshot.primary_fit, step.markers.marker.anchor_fit,
             sizeof reason_snapshot.primary_fit);
      reason_snapshot.have_primary = true;
      reason_snapshot.primary_speed_source = (uint8_t)step_config.speed_source;
    }
    RUN_RECORD_PUBLISH_BARRIER();
    ++reasons_generation;
  }
  if (active_second) {
    const RunGate* gate = &step.markers.gate;
    laps.have_start = gate->gates >= 1;
    laps.have_goal = gate->gates >= 2;
    laps.start_m = gate->start_m;
    laps.goal_m = gate->goal_m;
    // The record was not touched: the same plan serves the next second run.
    active_second = false;
    atomic_store(&plan_state, (uint32_t)(PlanUsable() ? kRunBoardPlanReady
                                                      : kRunBoardPlanRefused));
  }
  CloseOptics();
  board_state = kRunBoardDone;
}

// Control task, at a second run's arm: takes the Ready plan (Ready -> InUse)
// if it was built from the record that is still readable. The record and
// its storage stay as they are for the whole run (no Prepare), so the plan
// and the run read the same record.
static bool TakePlan(void) {
  if (!PlanSetState(kRunBoardPlanReady, kRunBoardPlanInUse)) {
    return false;
  }
  const RunRecordStateView rv = RunRecordStateRead(&record_state);
  if (!rv.readable || rv.generation != plan_view.generation ||
      record.fingerprint != plan_view.record_id || !PlanUsable()) {
    atomic_store(&plan_state, (uint32_t)kRunBoardPlanIdle);
    return false;
  }
  return true;
}

// the decel RunStop counts the second run's still deadline at. The
// slot decel takes up to 30 m/s^2, more than the current can
// brake, so the deadline uses the plan's turn cap (route_plan.c Caps; the
// Goal area may curve). Without the current model the plan has no cap; the
// slot range before (5 m/s^2) bounds it instead. The result never drops
// below what RunPolicy needs to arm, v / (B max - B fixed), so a setting
// that armed before still arms. A real decel below this rate is absorbed by
// the 0.55 s margin, as before.
static const float kSecondStopDecelNoModel = 5.0f;
// v / a of the floor: B's ceiling before (5 s) less its fixed 3.1 s.
static const float kSecondStopFloorS = (float)1900000 * 1e-6f;
_Static_assert(kRunPolicyBrakeMaxUs - kRunPolicyBrakeFixedUs >= 1900000,
               "the floor's 1.9 s still arms");
static float SecondStopDecel(const RoutePlan* plan, float slot_decel,
                             float v_max) {
  float decel = slot_decel;
  if (plan->config.motor_force_accel_m_s2 > 0) {
    if (isfinite(plan->turn_decel_m_s2) && plan->turn_decel_m_s2 > 0 &&
        plan->turn_decel_m_s2 < decel) {
      decel = plan->turn_decel_m_s2;
    }
  } else if (decel > kSecondStopDecelNoModel) {
    decel = kSecondStopDecelNoModel;
  }
  // 1e-4 above the bound keeps ceil(v / a) in RunPolicy at or below it. The
  // floor stays at the 1.9 s of B's ceiling before, so every setting
  // that armed before keeps its decel and B; a slot whose own v / a is longer
  // (up to RunPolicy's 3.5 s) arms at its own rate (fminf with slot_decel).
  const float brake_s = kSecondStopFloorS;
  const float arm_floor = fminf(slot_decel, v_max / brake_s * 1.0001f);
  return fmaxf(decel, arm_floor);
}

static RunBoardArmResult DoArm(uint32_t begin, uint64_t now_us,
                               bool inhibit_output, bool second) {
  active_config = config;
  if (second) {
    if (!TakePlan()) {
      return kRunBoardArmPlan;
    }
    // v_max is the selected slot's top speed (PlanSettings); a_decel the
    // plan's decel. RunStop measures uncorrected wheel distance; convert
    // the plan length before RunPolicyArmSecond adds the fixed margin.
    // An advanced run counts at least the line.
    const float plan_m = SecondPlanDistanceM(&second_plan, plan_view.advanced);
    const float trim = active_config.step.second_distance_trim_permille;
    const float wheel_plan_m =
        trim == 0.0f ? plan_m : plan_m * (1.0f + trim * .001f);
    const float stop_decel = SecondStopDecel(
        &second_plan, active_config.a_decel_m_s2, active_config.v_max_m_s);
    if (!RunPolicyArmSecond(active_config.v_max_m_s, stop_decel,
                            active_config.step.velocity.current_limit_a,
                            wheel_plan_m, &policy)) {
      atomic_store(&plan_state, (uint32_t)kRunBoardPlanReady);
      return kRunBoardArmPolicy;
    }
    active_second = true;  // Finish gives the plan back.
  } else if (!RunPolicyArm(kFocRunKindFirst, active_config.v_max_m_s,
                           active_config.a_decel_m_s2,
                           active_config.step.velocity.current_limit_a,
                           &policy)) {
    return kRunBoardArmPolicy;
  }
  uint32_t generation = 0;
  // A storage that is not free (the last record not returned, expired, or
  // leased) does not refuse the run: it drives without a record. The earlier generation, its record and its RAM export
  // stay untouched for its record task and its readers. A second run never
  // records: it drives on the first run's record.
  no_record = second || RunRecordStatePrepare(&record_state, now_us,
                                              &generation) != kRecordPrepared;
  static RunBoardView previous_view;
  TakeHeat();  // Preserve the last run's late samples even if this arm fails.
  previous_view = view;
  const uint32_t previous_view_generation = record_view_generation;
  record_arm = kRunBoardArmPending;
  record_started = false;
  record_view_generation = 0;  // Refused arms must not publish empty results.
  if (!no_record) {
    // The generation is Recording from here: every refusal below finalizes
    // it as lost through Finish(…, false) so the record task returns it.
    record_generation = generation;
    record_cal = configured_cal;
    record_cal_generation = have_configured_cal ? generation : 0U;
    // Prepare won against every live reader. Invalidate even if the 24-bit
    // generation wrapped to the same value as an old exported record.
    ram_generation = 0;
    ram_building = false;
  }
  // From here this arm owns the view, including any failed arm below.
  // A second run's kind follows its plan (InUse: plan_view is stable).
  const bool path_run = second && plan_view.path;
  const bool advanced_run = second && plan_view.advanced;
  view = (RunBoardView){0};
  view.no_record = no_record;
  view.second = second;
  view.second_path = path_run;
  view.second_advanced = advanced_run;
  view.second_slot = second ? plan_view.slot : 0U;
  view.marker_missing = active_config.cal.missing_mask;
  view.marker_typical = active_config.cal.typical_mask;
#if HUIYA_RUNLOG_ENABLED
  // the log header names the kind and the slot.
  run_log_kind = TuneRunLogKind(!second        ? kTuneRunPrimary
                                : advanced_run ? kTuneRunSecondAdvanced
                                : path_run     ? kTuneRunSecondPath
                                               : kTuneRunSecondBasic,
                                view.second_slot);
  run_log_route =
      second && (advanced_run || (path_run && plan_line_fallback != 0U));
#endif
  path_was_valid = false;
  if (second) {
    laps = (RunBoardLapView){.generation = plan_view.generation,
                             .record_id = plan_view.record_id};
    lap_event_id = 0;
  }
  TimingWindowBegin();  // Record only: to this run's Off.
  line_config = active_config.step.steer.track.process;
  line_config.black_line = active_config.black_line;
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    line_config.channel[i].black_delta =
        (float)active_config.cal.black_delta[i];
    line_config.channel[i].white_delta =
        (float)active_config.cal.white_delta[i];
  }
  step_config = active_config.step;
  // the points chosen at this run's calibration.
  step_config.marker_missing = active_config.cal.missing_mask;
  step_config.steer.track.process = line_config;
  step_config.kind = advanced_run ? kRunAdvanced
                     : path_run   ? kRunPath
                     : second     ? kRunBasic
                                  : kRunPrimary;
  step_config.course = true;
  step_config.brake_input = true;
  step_config.line = &line_config;
  // The background planner publishes the immutable speed table and its
  // index together. No control-cycle reindexing is needed at arm/start.
  step_config.plan_query_index = NULL;
  step_config.plan_query_blocks = 0U;
  step_config.second_setup = second ? &second_setup : NULL;
  step_config.path = NULL;
  step_config.guard_plan = NULL;
  step_config.cross_log = NULL;
  step_config.pose_track = second ? &pose_track : NULL;
  if (second) {
    // The basic second run: line following at the plan's speeds, no corner
    // marker correction.
    step_config.marker_correction = false;
    step_config.plan = &second_plan;
    step_config.record = &record.record;
    step_config.exclusions = &record.exclusions;
    if (advanced_run) {
      step_config.cross_log = &advanced_cross_log;
      step_config.secondary_steering = true;
      step_config.path = &second_path;
      step_config.guard_plan = &advanced_guard;
    } else if (path_run) {
      // The coordinate second run: path following
      // with LineFollow's secondary correction at the line-steer gain of
      // second.path_gain, 0.5 by default. The
      // correction and the forward uncertainty stay UiConfig's. brake_input
      // is 's.
      step_config.secondary_steering = true;
      step_config.steer.yaw.line_gain = plan_path_line_gain;
      step_config.line_fallback = plan_line_fallback; // 0 = off.
      step_config.path = &second_path;
    }
  } else {
    // A primary run reads no plan and no earlier record (second runs only).
    step_config.plan = NULL;
    step_config.record = NULL;
    step_config.exclusions = NULL;
  }
  step_config.clock = StepClock;
  if (!no_record) {
    record_wheel_radius_m = (float)step_config.wheel_radius_m;
    record_firmware_id = kFirmwareId;
  }
  const RunRecordStorage storage = {
      .points = gRouteRecordMemory.primary,
      .point_capacity = HUIYA_ROUTE_POINTS,
      .events = gRouteRecordMemory.events,
      .event_capacity = HUIYA_ROUTE_EVENTS,
      .intervals = intervals,
      .interval_capacity = kRouteExclusionMaxIntervals};
  record_end_sent = false;
  record_stop_before_goal = false;
  record_goal_reached = false;
  bool ok = true;
  if (!no_record) {
    (void)RunRecordQueueInit(&queue, run_board_queue_slots,
                             kRunRecordQueueSlots);
    ok = RunRecordInit(&record, &storage, kRouteRecordIntervalMm,
                       kRunRecordPollMs) &&
         RunRecordLineConfigure(&record, &line_config);
  }
  ok = ok && RunStepInit(&step, &step_config, &active_config.profile) &&
       RunStopInit(&stop, &policy);
  // No sample of an earlier run is held over into this one: if this read and
  // the first period's both meet a write, the run has no IMU.
  imu = (RunInputImu){0};
  imu_handover = (RunInputImuHandover){0};
  imu_gap = imu_good_run = false;
  // Use gravity averaged over this run's accepted stationary calibration.
  RunBoardFusionCalibration fusion_calibration =
      kRunBoardFusionCalibrationSkipped;
  if (ok && RunInputImuRead(&imu) && imu.ready) {
    float gravity_m_s2[3];
    memcpy(gravity_m_s2, imu.stationary_gravity_m_s2, sizeof(gravity_m_s2));
    ImuSensorToBody(gravity_m_s2);
    fusion_calibration =
        RunStepCalibrateGravity(&step, (uint32_t)now_us, gravity_m_s2)
            ? kRunBoardFusionCalibrationAccepted
            : kRunBoardFusionCalibrationRejected;
  }
  ok = ok && RunStepStart(&step) == kRunStepStarted;
  if (!ok) {
    record_arm = kRunBoardArmStep;
    Finish(now_us, false);
    view = previous_view;
    record_view_generation = previous_view_generation;
    return kRunBoardArmStep;
  }
  if (second && (!advanced_run || step.second_run.match.marker_anchor)) {
    step.second_run.match.anchor_log.history = &anchor_history;
  }
  MarkerWatchArm();
  if (!no_record) {
    RunRecordBeginRun(&record, step.record_run);
  }
#if HUIYA_LOAD_PROBE
  probe_repeats = probe_skips = 0;
#endif
  RunInputLineHandoverStart(&handover, begin);
  RunInputMotionReset(&motion);
  const MotorBoardExternalRequest request = {
      .kind = second ? kFocRunKindSecond : kFocRunKindFirst,
      .run_us = policy.foc.run_us,
      .trip_wheel_mm_s = policy.foc.trip_wheel_mm_s,
      .current_override_a = second ? plan_current_override_a : 0.0f,
      .inhibit_output = inhibit_output};
  TakeHeat();  // The last run's samples after its Off period.
  run_id = MotorBoardRequestExternal(&request);
  if (run_id == 0U) {
    record_arm = kRunBoardArmMotor;
    Finish(now_us, false);
    view = previous_view;
    record_view_generation = previous_view_generation;
    return kRunBoardArmMotor;
  }
  heat_id = run_id;
  record_arm = kRunBoardArmOk;
  if (second) {
    second_cal = configured_cal;
    RUN_RECORD_PUBLISH_BARRIER();
    have_second_cal = have_configured_cal;
  }
  if (!no_record) {
    // The storage was free, so no record task is publishing; an old result
    // whose 24-bit generation wrapped to this one is not shown.
    record_result.generation = 0U;
    armed_record_generation = generation;
  }
  record_view_generation = no_record ? 0U : generation;
  view.inhibit_output = inhibit_output;
  MotorHeatResetMax(&heat);
  publish_generation = 0U;
  fusion_view = (RunBoardFusionView){.generation = gTimingProbe.generation,
                                     .second_slot = view.second_slot,
                                     .calibration = fusion_calibration};
  if (fusion_calibration != kRunBoardFusionCalibrationSkipped) {
    memcpy(fusion_view.initial_accel_m_s2, imu.stationary_gravity_m_s2,
           sizeof(fusion_view.initial_accel_m_s2));
  }
  fusion_accel_generation = fusion_accel_cycles = 0U;
  last_pair_generation = 0U;
  distance_m = 0.0;
  for (unsigned side = 0; side < 2U; ++side) {
    last_step_counts[side] = carried_counts[side] = 0;
    count_jump_run[side] = 0U;
  }
  have_last_begin = false;
  have_last_count = false;
  // The 1 ms pairs from the arm on: the sensor task sees the session.
  line_session = RunInputOpticsBegin();
  board_state = kRunBoardArmed;
  return kRunBoardArmOk;
}

// The end of the external run as RunStop's reason (section 4.2): no permit
// is the supervisor's cut; a FOC deadline or a stale input is the deadline;
// a trip or a body fault is the protection.
static RunStopReason MotorEndReason(MotorBoardExternalEnd end) {
  switch (end) {
    case kMotorBoardExternalEndPermitLost:
      return kRunStopSupervisorCut;
    case kMotorBoardExternalEndInputStale:
    case kMotorBoardExternalEndTimeLimit:
    case kMotorBoardExternalEndRunDeadline:
      return kRunStopFocDeadline;
    case kMotorBoardExternalEndCurrentTrip:
    case kMotorBoardExternalEndBodyFault:
    case kMotorBoardExternalEndImuStale:  // As before.
    default:
      return kRunStopFocProtection;
  }
}

// The counts allowed since the previous count: 256 per 1 ms of the DWT time
// between the two count reads, never less than one period's 256.
// 
static int32_t CountStepAllowed(uint32_t read_cycles) {
  if (!have_last_count) {
    return kMaxCountStep;
  }
  const uint64_t allowed = (uint64_t)kMaxCountStep *
                           (uint32_t)(read_cycles - last_count_cycles) /
                           (1000U * kCyclesPerUs);
  if (allowed < (uint64_t)kMaxCountStep) {
    return kMaxCountStep;
  }
  return allowed > 32767U ? 32767 : (int32_t)allowed;
}

// One wheel's step this period (m). A step above the allowed counts is not
// used: the wheel's last accepted step stands in. The
// reference stays at the last accepted count, and the next read is taken
// against it less the counts carried, so a bad read never enters the
// distance and a read that stays off is refused each period. False is a
// refused read.
static bool CountStep(const MotorBoardExternalSample* s, unsigned side,
                      int32_t allowed, double meters_per_count, double* m) {
  const uint16_t raw = (uint16_t)(s->encoder_count[side] - last_count[side]);
  const int32_t total = raw < 32768U ? (int32_t)raw : (int32_t)raw - 65536;
  const int32_t delta = total - carried_counts[side];
  // While counts are carried the reach narrows by them: a read
  // stuck just past the limit is not let in by the carried advance. It stays
  // at least the last step plus kCountReachSlack (and at most allowed), so
  // the wheel's true count is still taken at a high speed.
  const int32_t carried = carried_counts[side];
  const int32_t last = last_step_counts[side];
  const int32_t floor_reach = (last < 0 ? -last : last) + kCountReachSlack;
  int32_t reach = allowed - (carried < 0 ? -carried : carried);
  if (reach < floor_reach) {
    reach = floor_reach < allowed ? floor_reach : allowed;
  }
  bool ok = true;
  int32_t used = delta;
  if (delta > reach || delta < -reach) {
    ok = false;
    used = last_step_counts[side];
    carried_counts[side] += used;
  } else {
    last_count[side] = s->encoder_count[side];
    carried_counts[side] = 0;
    last_step_counts[side] = delta;
  }
  *m = (double)(used * s->body_sign[side]) * meters_per_count;
  return ok;
}

static void BuildFrame(LineFrame* frame) {
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    frame->off[i] = handover.pair.off[i];
    frame->on[i] = handover.pair.on[i];
  }
  frame->off_mask = frame->on_mask =
      (uint16_t)((1U << HUIYA_LINE_CHANNELS) - 1U);
  frame->off_id = frame->on_id = handover.pair.generation;
  // From the pair's cycle stamp on the run clock, as the IMU's:
  // a pair re-used over periods with a sub-microsecond part keeps its time,
  // so RunStep sees it as a repeat, not a disorder.
  frame->captured_us =
      RunInputLineHandoverCapturedUs(&handover, &run_clock, kCyclesPerUs);
  frame->off_before_on = true;
  frame->all_channels_complete = true;
}

// RunStep's pair state before the step, for ViewPairs.
typedef struct {
  uint64_t us;
  uint32_t id, discards;
  bool seen;
} PairBefore;

static uint32_t SaturateUs(uint64_t us) {
  return us > UINT32_MAX ? UINT32_MAX : (uint32_t)us;
}

static void RecordFusionEstimate(RunBoardFusionEstimate* result,
                                 const SpeedEstimateOutput* estimate,
                                 const RunStepInput* in, bool goal_seen) {
  if (estimate->valid && in->wheel_valid && isfinite(in->wheel_speed_m_s)) {
    ++result->speed_delta_samples;
    result->speed_delta_sum_m_s +=
        (double)estimate->speed_m_s - (double)in->wheel_speed_m_s;
  }
  const bool goal_pending = goal_seen && !result->goal_valid;
  if (!estimate->valid || estimate->quality == kSpeedEstimateUnavailable) {
    ++result->unavailable;
    result->step_failed += !estimate->valid;
    result->wheel_rejected += estimate->valid && estimate->inertial_fallback;
    result->goal_wait_periods += goal_pending;
    return;
  }
  result->accel_samples += estimate->accel_used;
  const float delta_m = (float)(estimate->distance_m - in->wheel_distance_m);
  result->max_abs_delta_m = fmaxf(result->max_abs_delta_m, fabsf(delta_m));
  if (goal_pending) {
    result->goal_delta_m = delta_m;
    result->goal_valid = true;
  }
}

static void RecordFusion(const RunStepInput* in, uint32_t begin,
                         bool gyro_fresh, float wheel_yaw_rad_s,
                         const float wheel_m_s[2]) {
  const bool control_fixed = step_config.speed_source == kRunSpeedFixed;
  if (fusion_view.samples++ == 0U) {
    fusion_view.configured_source = step_config.speed_source;
    SpeedEstimateConfig alternate_config = SpeedEstimateDefaultConfig();
    alternate_config.mode =
        control_fixed ? kSpeedEstimateKalman : kSpeedEstimateFixed;
    (void)SpeedEstimateInit(&alternate_speed_estimator, &alternate_config,
                            step.speed_source_started_us, 0.f);
  }
  if (!fusion_view.fallback_period && step.speed_source.fallback_latched) {
    fusion_view.fallback_period = fusion_view.samples;
    fusion_view.fallback_reason = step.speed_source.fallback_reason;
  }
  const SpeedEstimateInput input = {
      .timestamp_us = (uint32_t)in->now_us,
      .accel_timestamp_us = in->accel_us,
      .encoder_timestamp_us = (uint32_t)in->wheel_us,
      .accel_m_s2 = step.accel_corrected.forward_m_s2,
      .encoder_m_s = in->wheel_speed_m_s,
      .accel_valid = step.accel_corrected.valid,
      .encoder_valid = in->wheel_valid,
  };
  SpeedEstimateOutput alternate;
  (void)SpeedEstimateStep(&alternate_speed_estimator, &input, &alternate);
  const SpeedEstimateOutput* kalman =
      control_fixed ? &alternate : &step.speed_estimated;
  const SpeedEstimateOutput* fixed =
      control_fixed ? &step.speed_estimated : &alternate;
  fusion_view.goal_seen |= step.markers.gate.gates == 2U;
  RecordFusionEstimate(&fusion_view.kalman, kalman, in, fusion_view.goal_seen);
  RecordFusionEstimate(&fusion_view.fixed, fixed, in, fusion_view.goal_seen);
  if (imu.accel_valid && imu.accel_generation != fusion_accel_generation) {
    if (fusion_view.accel_samples_seen++ != 0U) {
      const uint32_t gap =
          (imu.accel_cycles - fusion_accel_cycles) / kCyclesPerUs;
      if (gap > fusion_view.accel_max_gap_us) {
        fusion_view.accel_max_gap_us = gap;
      }
    }
    fusion_accel_generation = imu.accel_generation;
    fusion_accel_cycles = imu.accel_cycles;
    fusion_view.accel_after_wake += (int32_t)(begin - imu.accel_cycles) < 0;
  }
  // AccelForward clears the output (diagnostic Good but valid false) on error.
  if (step.accel_corrected.diagnostic == kAccelForwardGood &&
      !step.accel_corrected.valid) {
    ++fusion_view.accel_step_failed;
  } else {
    ++fusion_view.accel_diagnostic[step.accel_corrected.diagnostic];
  }
  if (gyro_fresh && in->wheel_valid && isfinite(wheel_yaw_rad_s)) {
    ++fusion_view.yaw_samples;
    fusion_view.peak_yaw_delta_rad_s =
        fmaxf(fusion_view.peak_yaw_delta_rad_s,
              fabsf(wheel_yaw_rad_s - in->imu_yaw_rad_s));
    // Use the estimator's inertial reference, which is slowly corrected by
    // the wheels. The instantaneous mean would force equal residuals.
    if (kalman->valid && kalman->accel_used) {
      const float yaw_term =
          .5f * step_config.velocity.track_m * in->imu_yaw_rad_s;
      const float center = kalman->inertial_speed_m_s;
      const float left_delta = fabsf(wheel_m_s[0] - (center - yaw_term));
      const float right_delta = fabsf(wheel_m_s[1] - (center + yaw_term));
      ++fusion_view.wheel_reference_samples;
      fusion_view.peak_wheel_delta_m_s[0] =
          fmaxf(fusion_view.peak_wheel_delta_m_s[0], left_delta);
      fusion_view.peak_wheel_delta_m_s[1] =
          fmaxf(fusion_view.peak_wheel_delta_m_s[1], right_delta);
    }
  }
}

// (record only, nothing here decides): the coordinate run's
// path-following share, its returns to line following before braking, and
// the Start alignment with its progress. The share counts only the periods
// after the Start mark and before braking; braking includes this
// period's RunStop update.
static void ViewPath(bool braking, bool start_seen) {
  const bool valid = step.path_output.valid;
  if (start_seen && !braking) {
    ++view.path_counted_periods;
    if (valid) {
      ++view.path_valid_periods;
    }
  }
  if (!valid && path_was_valid && !braking) {
    ++view.path_fallbacks;
  }
  path_was_valid = valid;
  const Odometry* pose = &step.path_odometry;
  view.path_pose_fault =
      (uint32_t)(pose->fault != kOdometryNoFault ? pose->fault
                                                 : pose->last_skip);
  view.path_pose_skips = pose->skipped_samples;
  if (step.route_start.aligned && !view.start_aligned) {
    view.start_aligned = true;
    const float mm = step.second_output.source_progress_m * 1000.f;
    view.start_aligned_mm =
        isfinite(mm) ? (uint32_t)fminf(fmaxf(mm, 0.f), 1e6f) : 0U;
    const RouteStart* a = &step.route_start;
    view.start_align = (RunStartAlignRecord){
        .angle_rad = a->angle_rad,
        .reference_heading_rad = a->reference_heading_rad,
        .reference_residual_m = a->reference_residual_m,
        .observation_residual_m = a->observation_residual_m,
        .fitted = a->fitted,
        .reference_fitted = a->reference_fitted};
  }
}

// The Core supplies stillness and completion for the normal Goal.
// Board protections and deadlines still run in every driving period.
static RunStopState UpdateStop(RunStopInput* in, const RunStepResult* res) {
  uint32_t reasons = res->stop_reasons;
  if (view.second_advanced) {
    reasons &= ~RUN_STOP_BIT(kRunStopGoal);
    if (step.line_loss_stop) {
      reasons &= ~RUN_STOP_BIT(kRunStopLineLost);
    }
    if (step.guard_output.stop || step.line_loss_stop) {
      in->core_reason =
          step.guard_output.stop ? kRunStopGateFault : kRunStopLineLost;
    } else if (step.markers.gate.stop_requested &&
               step.markers.gate.fault == kGateNoFault) {
      in->core_reason = kRunStopGoal;
      in->core_still =
          res->gate_phase == kGateHolding || res->gate_phase == kGateDone;
      in->core_done =
          res->gate_phase == kGateDone && step.output.fault == kVelocityNoFault;
    }
  }
  in->reasons |= reasons;
  return RunStopStep(&stop, in);
}

// why this step discarded the optical context, the gap between
// accepted pairs and a used pair's age, into the view (display only; from
// RunStep's own verdict, nothing here decides).
static void ViewPairs(const PairBefore* before, const LineFrame* frame,
                      uint64_t now_us) {
  const RunPairVerdict verdict = step.line_pair_verdict;
  if (frame == NULL ||
      (verdict != kRunPairAccepted && verdict != kRunPairRepeat &&
       verdict != kRunPairDisordered)) {
    return;
  }
  const bool discarded = step.line_context_discards != before->discards;
  const bool later = frame->captured_us > before->us;
  const uint64_t gap = later ? frame->captured_us - before->us : 0U;
  if (verdict == kRunPairDisordered) {
    if (discarded) {
      ++view.line_discard_disordered;
      if (frame->on_id == before->id && frame->captured_us != before->us) {
        ++view.line_discard_same_id;
      }
    }
    return;
  }
  if (frame->captured_us <= now_us) {
    const uint32_t age = SaturateUs(now_us - frame->captured_us);
    if (age > view.pair_age_max_us) {
      view.pair_age_max_us = age;
    }
  }
  if (verdict != kRunPairAccepted) {
    return;
  }
  if (step.line_pair_accepted || step.line_tracked.held_uncertain) {
    const uint16_t saturated = step.line_observation.saturation_mask;
    view.line_saturated_pairs += saturated != 0;
    for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
      view.line_saturated[i] += (saturated >> i) & 1U;
      if (frame->on[i] > view.line_on_max[i]) {
        view.line_on_max[i] = frame->on[i];
      }
    }
  }
  if (discarded && !before->seen) {
    ++view.line_discard_first;
  } else if (discarded && later && gap > kLineMaxPairGapUs) {
    ++view.line_discard_gap;
  }
  if (!before->seen || !later) {
    return;
  }
  ++*(gap <= 1100U   ? &view.pair_gap_le_1100
      : gap <= 2000U ? &view.pair_gap_le_2000
      : gap <= 4000U ? &view.pair_gap_le_4000
                     : &view.pair_gap_over_4000);
  if (SaturateUs(gap) > view.pair_gap_max_us) {
    view.pair_gap_max_us = SaturateUs(gap);
  }
}

static void RunPeriodParts(uint32_t begin, uint64_t now_us,
                           const MotorBoardExternalSample* sample);
static void RunPeriod(uint32_t begin, uint64_t now_us,
                      const MotorBoardExternalSample* sample) {
#if HUIYA_LOAD_PROBE
  const LoadProbeStamp probe = BoardProbeBegin();
  RunPeriodParts(begin, now_us, sample);
  if (BoardProbeEnd(&gLoadProbeBoard.period_max, probe) >
      kBoardProbeLongCycles) {
    ++gLoadProbeBoard.periods_long;
  }
#else
  RunPeriodParts(begin, now_us, sample);
#endif
}
static void RunPeriodParts(uint32_t begin, uint64_t now_us,
                           const MotorBoardExternalSample* sample) {
  uint32_t reasons = 0U;
  // A late period is counted, not a stop:
  // Velocity holds that period's command.
  if (have_last_begin) {
    const uint32_t period_us = (begin - last_begin) / kCyclesPerUs;
    if (period_us > view.period_max_us) {
      view.period_max_us = period_us;
    }
    if (period_us > kLatePeriodUs) {
      ++view.late_periods;
    }
  }
  const bool wheel_fresh = sample->wheel_age_cycles <= kFreshCycles;
  // A read that meets the sensor task mid-write keeps the last whole sample
  // (as tune_run); only its age from receipt, not the read, decides freshness.
  // 
  // A notice that the IMU is not ready (a 10 ms stall restarts the driver)
  // keeps this run's last ready sample too: it is used and aged like a
  // missed read, and the motor-side check cuts an IMU that stays stopped.
  // 
  RunInputImu latest = imu;
  if (!RunInputImuRead(&latest)) {
    ++view.imu_read_misses;
  } else if ((latest.generation != 0U && latest.ready) ||
             imu.generation == 0U || !imu.ready) {
    imu = latest;
  }
  // a sample older than 2 ms
  // is used as it is and only recorded (the age bins below); it does not
  // brake at once. No sample of this run at all, or a non-finite one, brakes
  // as ImuStale; a gap of kRunStopImuGraceUs brakes too.
  const bool imu_sampled =
      imu.generation != 0U && imu.ready && isfinite(imu.gyro_rad_s[2]);
  // A sample received after begin is the newest, age 0.
  const uint32_t imu_age_cycles = SampleAgeCycles(begin, imu.gyro_cycles);
  const float imu_weight = RunInputImuWeightStep(
      &imu_handover, now_us,
      imu_sampled ? imu_age_cycles / kCyclesPerUs : UINT64_MAX);
  // 's one switch point is the gap below: the run keeps
  // going on the hand-over, and only a gap of kRunStopImuGraceUs brakes.
  const bool imu_have = imu_sampled;
  const bool imu_fresh = imu_have && imu_age_cycles <= kFreshCycles;
  // B3 (replacing 's open switch point): the
  // run keeps going through an IMU gap on the hand-over above, and a gap of
  // kRunStopImuGraceUs brakes it on wheel speed (wheel_brake below: held
  // until Off, a returning IMU does not resume line following). One good
  // sample does not close the gap; kRunStopImuBackUs of them in a row do.
  if (imu_sampled &&
      imu_age_cycles / kCyclesPerUs < (uint32_t)kRunInputImuStaleUs) {
    if (!imu_good_run) {
      imu_good_run = true;
      imu_good_since_us = now_us;
    }
    if (imu_gap && now_us - imu_good_since_us >= (uint64_t)kRunStopImuBackUs) {
      imu_gap = false;
    }
  } else {
    imu_good_run = false;
    if (!imu_gap) {
      imu_gap = true;
      imu_gap_since_us = now_us;
    }
  }
  const bool imu_gap_over =
      imu_gap && now_us - imu_gap_since_us >= (uint64_t)kRunStopImuGraceUs;
  // Record only: the ages this period uses, from receipt. A
  // sample received after begin records 0, not a wrapped ~15 s.
  TimingControlAges(imu.generation != 0U && imu.ready,
                    TimingWakeDelayUs(begin, imu.gyro_cycles, kCyclesPerUs),
                    sample->wheel_age_cycles / kCyclesPerUs);
  if (!wheel_fresh) {
    reasons |= RUN_STOP_BIT(kRunStopWheelStale);
  }
  if (!imu_have || imu_gap_over) {
    reasons |= RUN_STOP_BIT(kRunStopImuStale);
  }
  if (stop_request) {
    reasons |= RUN_STOP_BIT(kRunStopButton);
  }
  if (supervisor_brake) {
    reasons |= RUN_STOP_BIT(kRunStopSupervisorBrake);
  }
  const double radius = step_config.wheel_radius_m;
  const double meters_per_count =
      6.283185307179586 * radius / (double)kEncoderCountsPerTurn;
  const int32_t allowed = CountStepAllowed(sample->read_cycles);
  double wheel_m[2];
  for (unsigned side = 0; side < 2U; ++side) {
    // one or two such periods of a wheel are
    // carried and counted; the third in a row of the same wheel stops as
    // before.
    if (CountStep(sample, side, allowed, meters_per_count, &wheel_m[side])) {
      count_jump_run[side] = 0U;
    } else if (++count_jump_run[side] >= kCountJumpStop) {
      reasons |= RUN_STOP_BIT(kRunStopInvalidInput);
    } else {
      ++view.count_jumps_held;
    }
  }
  last_count_cycles = sample->read_cycles;
  have_last_count = true;
  distance_m += 0.5 * (wheel_m[0] + wheel_m[1]);
  // Body input loss may brake while wheel feedback is usable. Latch this
  // choice until Off; recovering IMU samples cannot resume line following.
  wheel_brake = wheel_brake || !imu_have || imu_gap_over;
  const float wheel_yaw = (sample->speed_rad_s[1] - sample->speed_rad_s[0]) *
                          (float)radius / step_config.velocity.track_m;
  // also while braking on line loss or at the Goal. w = 0 gives
  // the gyro value bit for bit.
  const float gyro_z =
      wheel_brake ? wheel_yaw
                  : RunInputImuYaw(imu_weight, imu.gyro_rad_s[2], wheel_yaw);
  if (imu_weight > 0.f) {
    ++view.imu_weight_periods;
  }
  const uint32_t weight_permille = (uint32_t)(imu_weight * 1000.f + .5f);
  if (weight_permille > view.imu_weight_max_permille) {
    view.imu_weight_max_permille = weight_permille;
  }
  RunInputMotionPush(&motion, now_us, distance_m, gyro_z);
  // An old sample is shown 2 ms old, so the consumers' age checks keep
  // using it; its real age is in the record. A newer sample
  // whose shown time is not after the last one's moves 1 us past it; that
  // period gives no acceleration, so the 1 us is not taken as the sample
  // interval for the angular acceleration.
  bool gyro_time_moved = false;
  const uint64_t gyro_us = RunInputImuShownTime(
      &imu_handover, now_us,
      wheel_brake ? now_us
                  : CyclesAgoUs(imu_fresh ? imu_age_cycles : kFreshCycles),
      imu.generation, !wheel_brake, &gyro_time_moved);

  const bool was_braking = IsBrakingState(stop.state);
  RunStopInput stop_in = {
      .now_us = now_us - t0_us,
      .wheel_m_s = {(float)((double)sample->speed_rad_s[0] * radius),
                    (float)((double)sample->speed_rad_s[1] * radius)},
      .distance_m = (float)distance_m,
      .second_press = was_braking && stop_presses >= 2U,
      .reasons = reasons};
  RunStepInput in = {
      .now_us = now_us,
      .enable = true,
      .left_rad_s = sample->speed_rad_s[0],
      .right_rad_s = sample->speed_rad_s[1],
      .actuator_limited = sample->limited,
      .wheel_distance_m = distance_m,
      .wheel_speed_m_s = (float)(0.5 *
                                 ((double)sample->speed_rad_s[0] +
                                  (double)sample->speed_rad_s[1]) *
                                 radius),
      .wheel_us = now_us - sample->wheel_age_cycles / kCyclesPerUs,
      .wheel_valid = wheel_fresh,
      .gyro_us = gyro_us,
      .gyro_valid = wheel_brake ? wheel_fresh : imu_have,
      .accel_valid =
          !wheel_brake && imu_fresh && imu.accel_valid && !gyro_time_moved,
      .fusion_sensor_frame = true,
      .imu_wheel_brake = wheel_brake,
      .speed_m_s = active_config.v_max_m_s,
      .profile = active_config.profile,
      .brake = wheel_brake || (was_braking && !stop.core_stop),
      .run_stop = &stop,
      .stop_input = &stop_in};
  for (unsigned i = 0; i < 3U; ++i) {
    in.gyro_rad_s[i] = imu.gyro_rad_s[i];
    in.accel_m_s2[i] = imu.accel_m_s2[i];
  }
  if (wheel_brake) {
    in.gyro_rad_s[0] = in.gyro_rad_s[1] = 0;
  }
  in.gyro_rad_s[2] = gyro_z;  // The imu's own value while w = 0.
  // AccelForward keeps the sample's own yaw.
  in.yaw_blended = !wheel_brake && imu_weight > 0.f;
  in.imu_yaw_rad_s = imu.gyro_rad_s[2];
  in.accel_us = (uint32_t)CyclesAgoUs(SampleAgeCycles(begin, imu.accel_cycles));
  LineFrame frame;
  if (handover.held && handover.age_us >= 0) {
    BuildFrame(&frame);
    in.frame = &frame;
    in.frame_new = handover.pair.generation != last_pair_generation;
    last_pair_generation = handover.pair.generation;
    double at_m = distance_m;
    float at_gyro = gyro_z;
    (void)RunInputMotionAt(&motion, frame.captured_us, &at_m, &at_gyro);
    in.frame_wheel_distance_m = at_m;
    in.frame_gyro_rad_s = at_gyro;
    in.marker_valid =
        RunInputMarkerReflection(&active_config.cal, line_config.black_line,
                                 kRunMarkerConfig.on_threshold, &handover.pair,
                                 &handover.marker, in.marker_reflection);
    in.marker_missing = !in.marker_valid; // no observation.
  }
  RunRecordMessage message;
  const PairBefore pair_before = {.us = step.line_pair_us,
                                  .id = step.line_pair_id,
                                  .discards = step.line_context_discards,
                                  .seen = step.line_pair_seen};
#if HUIYA_FUSION_LOG_ENABLED
  const uint32_t previous_marker_id = step.markers.latest.id;
  const unsigned previous_gates = step.markers.gate.gates;
#endif
  const RunStepResult res = RunStepStep(&step, &in, &message);
  if (step.markers.gate.gates == 2U && stop.state == kRunStopRunning) {
    record_goal_reached = true; // before any stop request.
  }
#if HUIYA_ANCHOR_BEEP
  if (res.anchor_accepted) {
    atomic_store_explicit(&anchor_sound, true, memory_order_relaxed);
  }
#endif
#if HUIYA_SLOW_BEEP
  if (res.slowdown_started) {
    atomic_store_explicit(&slow_sound, true, memory_order_relaxed);
  }
#endif
  const MarkerEvent* marker = &step.markers.latest;
  if (active_second && marker->id != lap_event_id &&
      marker->reason == kMarkerReasonGoalEarly) {
    lap_event_id = marker->id;
    if (laps.count < kRunGoalSkipMax) {
      laps.passed_m[laps.count++] = marker->position_m;
    } else {
      laps.overflow = true;
    }
  }
  ViewPairs(&pair_before, in.frame, now_us);
  view.pair_repeats = res.pair_repeats;
  view.pair_skips = res.pair_skips;
  view.line_dropped_frames = step.line_steer.track.dropped_frames;
  view.velocity_held_steps = step.controller.held_steps;
  view.route_backs_held = step.second_run.backs_held;
  ViewMarkers(in.marker_reflection, in.marker_valid);
#if HUIYA_LOAD_PROBE
  LoadProbeBegin(&gLoadProbeRun.sequence);
  ++gLoadProbeRun.steps;
  LoadProbeMax(&gLoadProbeRun.total_max, res.total_ticks);
  for (unsigned i = 0; i < kLoadProbeStages; ++i) {
    LoadProbeMax(&gLoadProbeRun.stage_max[i], res.stage_ticks[i]);
  }
  gLoadProbeRun.pair_repeats += res.pair_repeats - probe_repeats;
  gLoadProbeRun.pair_skips += res.pair_skips - probe_skips;
  probe_repeats = res.pair_repeats;
  probe_skips = res.pair_skips;
  if (!no_record && res.record_ready &&
      queue.written - queue.read < kRunRecordQueueSlots) {
    probe_queue_cycles[queue.written % kRunRecordQueueSlots] = DWT->CYCCNT;
  }
#endif
  // A run without a record neither writes nor reads the queue
  // the record task may still be finishing for the earlier generation.
  // The run log (run-log image) is separate and still recorded.
  if (!no_record) {
    if (res.record_ready && !RunRecordQueuePush(&queue, &message)) {
      ++view.record_pushes_refused;
    }
    const uint32_t occupied = queue.written - *(volatile uint32_t*)&queue.read;
    if (occupied > view.queue_high) {
      view.queue_high = occupied;
    }
  }
#if HUIYA_LOAD_PROBE
  if (!no_record) {
    LoadProbeMax(&gLoadProbeRun.queue_max, queue.written - queue.read);
  }
  LoadProbeEnd(&gLoadProbeRun.sequence);
#endif
  view.distance_m = (float)distance_m;

  stop_in.second_press = was_braking && stop_presses >= 2U;
  RunStepObserveStop(&step, &stop_in);
  const RunStopState state = UpdateStop(&stop_in, &res);
  if (stop.fault_reason != kRunStopNone && step.markers.gate.gates < 2U) {
    record_stop_before_goal = true;
  }
  view.stop_state = state;
  view.goal_stopped = view.goal_stopped || GoalStopped();
  if (view.second_path) {
    ViewPath(was_braking || IsBrakingState(state) || res.braking,
             stop_in.start_seen);
  }
  if (state == kRunStopOff) {
    Finish(now_us, true);
    return;
  }
  ++publish_generation;
  const bool published = MotorBoardExternalPublish(
      run_id, publish_generation, res.left_iq_a, res.right_iq_a);
#if HUIYA_LOAD_PROBE
  LoadProbePublished(DWT->CYCCNT - gLoadProbeReleaseCycles, published);
#endif
  if (!published) {
    ++view.publish_refused;
  }
  // RunStep has already compensated acceleration and run the primary estimate.
  // Run the other estimate and collect both results after publishing Iq.
  RecordFusion(&in, begin, imu_fresh, wheel_yaw, stop_in.wheel_m_s);
#if HUIYA_RUNLOG_ENABLED
  // Iq公開の後だけ。停止判定・即OFFの経路をログの変換で遅らせない。
  if (now_us == t0_us) {
    RunLogBeginRoute(run_log_kind, run_log_route);
  }
#if HUIYA_FUSION_LOG_ENABLED
  FusionLogMarker logged_marker = kFusionMarkerNone;
  const RunGate* gate = &step.markers.gate;
  if (marker->id != previous_marker_id && marker->id == gate->last_event_id) {
    if (gate->gates != previous_gates) {
      logged_marker =
          gate->gates == 1U ? kFusionMarkerStart : kFusionMarkerGoal;
    } else if (gate->last_event_passed_gate) {
      logged_marker = kFusionMarkerPassedGate;
    } else if (active_second && marker->reason == kMarkerReasonGoalEarly) {
      logged_marker = kFusionMarkerEarlyGate;
    } else if (marker->kind == kMarkerCorner) {
      logged_marker = kFusionMarkerCorner;
    } else if (marker->kind == kMarkerCross) {
      logged_marker = kFusionMarkerCross;
    }
  }
  const float default_gravity[3] = {0, 0, 9.80665f};
  RunLogFusionAppend(
      &in, stop_in.wheel_m_s, &step.accel_corrected, wheel_brake, logged_marker,
      step.speed_source_started_us, fusion_view.generation,
      fusion_view.calibration == kRunBoardFusionCalibrationAccepted
          ? fusion_view.initial_accel_m_s2
          : default_gravity);
#else
  const uint64_t elapsed_ms = (now_us - t0_us) / 1000U;
  // ：C は奇数の ms の電圧の欄に、
  // 経路の進みと目標速度を交互に入れる。
  int16_t bus_field = TuneLogScale(sample->bus_v, 1000.f);
  if (run_log_route && (run_log_kind & 0xFFU) == kTuneRunSecondAdvanced) {
    bus_field = PlanLogBus((uint16_t)elapsed_ms, bus_field);
  } else if (run_log_route && (elapsed_ms & 1U) != 0U) {
    bus_field = (elapsed_ms & 2U) != 0U
                    ? TuneLogScale(step.second_output.target_m_s, 1000.f)
                    : TuneLogScale(step.path_output.progress_m, 100.f);
  }
  const TuneLogRecord row = {
      .t_ms = (uint16_t)elapsed_ms,  // 版7は周回をヘッダのepochで復元。
      .speed_ref_mm_s = TuneLogScale(step.profiled.speed_m_s, 1000.f),
      .speed_meas_mm_s = TuneLogScale(step.output.speed_m_s, 1000.f),
      .left_speed_mm_s = TuneLogScale(stop_in.wheel_m_s[0], 1000.f),
      .right_speed_mm_s = TuneLogScale(stop_in.wheel_m_s[1], 1000.f),
      .yaw_ref_mrad_s = TuneLogScale(step.mixed.yaw_rad_s, 1000.f),
      .yaw_meas_mrad_s = TuneLogScale(gyro_z, 1000.f),
      .left_iq_ma = TuneLogScale(res.left_iq_a, 1000.f),
      .right_iq_ma = TuneLogScale(res.right_iq_a, 1000.f),
      .left_iq_meas_ma = TuneLogScale(sample->iq_a[0], 1000.f),
      .right_iq_meas_ma = TuneLogScale(sample->iq_a[1], 1000.f),
      .bus_mv = bus_field,
      .ff_force_cn =
          step.line_tracked.observation.valid
              ? TuneLogScale(step.line_tracked.observation.y_m, 10000.f)
              : INT16_MIN,
      .fb_force_cn = TuneLogScale(step.line_steering.curvature_per_m, 100.f),
      .flags =
          (uint16_t)((step.output.saturated || sample->limited
                          ? kTuneFlagSaturated
                          : 0U) |
                     (step.output.slip_limited ? kTuneFlagSlipLimited : 0U) |
                     (res.holding ? kTuneFlagHolding : 0U) |
                     (res.fault.code != 0U ? kTuneFlagFault : 0U) |
                     ((unsigned)(state == kRunStopHolding   ? kTunePhaseSettle
                                 : state == kRunStopBraking ? kTunePhaseDecel
                                 : step.profiled.acceleration_m_s2 > 0.0f
                                     ? kTunePhaseAccel
                                     : kTunePhaseCruise)
                      << kTuneFlagPhaseShift) |
                     (((unsigned)step.line_tracked.status & 0xFU)
                      << kTuneFlagTrackShift) |
                     (step.line_pair_accepted ? kTuneFlagLineFrame : 0U) |
                     (step.goal_brake_line_active ? kTuneFlagGoalBrakeLine
                                                  : 0U))};
  RunLogAppend(&row);
  // ：二次の推定の位置と補正（読むだけ、10 ms ごとと補正の時）。
  RunLogPoseStep(&step, &in, (uint32_t)elapsed_ms);
#endif
#endif
}

// a pair of this arm is held and is not older than the limit
// (a pair stamped in the future, age -1, does not count).
HUIYA_FAST_CODE static bool StartPairFresh(void) {
  return handover.held && handover.age_us >= 0 &&
         handover.age_us <= kRunBoardStartPairMaxUs;
}

HUIYA_FAST_CODE void RunBoardControlStep(void) {
  const uint32_t begin = DWT->CYCCNT;
  const uint64_t now_us = NowUs(begin);
  RunBoardState state = board_state;
  if (arm_request && (state == kRunBoardIdle || state == kRunBoardDone)) {
#if HUIYA_LOAD_PROBE
    const LoadProbeStamp probe = BoardProbeBegin();
    arm_result = (uint32_t)DoArm(begin, now_us, arm_inhibit, arm_second);
    BoardProbeEnd(&gLoadProbeBoard.arm_max, probe);
    ++gLoadProbeBoard.arms;
#else
    arm_result = (uint32_t)DoArm(begin, now_us, arm_inhibit, arm_second);
#endif
    arm_request = false;
    state = board_state;
  }
  if (state == kRunBoardArmed || state == kRunBoardRunning) {
    RunInputLineHandoverStep(&handover, begin, kCyclesPerUs);
    MotorBoardExternalSample sample;
    MotorBoardExternalRead(&sample);
    if (!sample.pending) {
      view.start_imu_wait_count = sample.start_imu_wait_count;
      view.start_imu_wait_max_us = sample.start_imu_wait_max_us;
    }
    view.motor_end = (uint32_t)sample.end;
    if (state == kRunBoardArmed) {
      if (!sample.active && !sample.pending) {
        // Never reached Run: nothing drove; the run ends abnormal.
        stop.fault_reason = MotorEndReason(sample.end);
        Finish(now_us, false);
      } else if (stop_request || supervisor_brake) {
        // Before T0 nothing drove: a button or a battery low (also one that
        // arrives in the T0 period) ends the run without a first period.
        stop.request_reason =
            stop_request ? kRunStopButton : kRunStopSupervisorBrake;
        stop.off_reason = stop.request_reason;
        stop.state = kRunStopOff;
        Finish(now_us, false);
      } else if (sample.run) {
        // both wheels in Run. Starts more than RunPolicy allows apart
        // never drive (section 4.4).
        if (!RunPolicyStartAligned(sample.run_elapsed_us)) {
          stop.fault_reason = kRunStopInvalidInput;
          Finish(now_us, false);
        } else if (!StartPairFresh()) {
          // a run that starts and then stops is a retirement, so
          // an unread line sensor refuses the start before the first Iq. The
          // pairs are only asked for from the arm on, so this
          // is the first place that can tell.
          stop.fault_reason = kRunStopOptics;
          stop.off_reason = kRunStopOptics;
          stop.state = kRunStopOff;
          record_arm = kRunBoardArmOptics;
          arm_result = (uint32_t)kRunBoardArmOptics;
          Finish(now_us, false);
        } else {
          t0_us = now_us;
          // The orientation sampled while stationary belongs to this run.
          // Rebase the integration clock after the drive-inhibited wait.
          step.accel_forward.timestamp_us = (uint32_t)now_us - 1000U;
          last_count[0] = sample.encoder_count[0];
          last_count[1] = sample.encoder_count[1];
          carried_counts[0] = carried_counts[1] = 0;
          board_state = kRunBoardRunning;
          record_started = true;
          // Keep the previous run's log until this run reaches T0.
          if (view.second_advanced) {
            advanced_cross_log.record_id = plan_view.record_id;
            advanced_cross_log.count = 0;
            advanced_cross_log.dropped = 0;
          }
          RunPeriod(begin, now_us, &sample);
        }
      }
    } else if (!sample.active) {
      // The bridges stopped under us: RunStop takes the reason this period
      // (not brakeable) and turns Off.
      const RunStopInput stop_in = {
          .now_us = now_us - t0_us,
          .distance_m = (float)distance_m,
          .reasons = RUN_STOP_BIT(MotorEndReason(sample.end))};
      (void)RunStopStep(&stop, &stop_in);
      Finish(now_us, true);
    } else {
      RunPeriod(begin, now_us, &sample);
    }
    last_begin = begin;
    have_last_begin = true;
    ++view.periods;
  }
  RunRecordStateWatch(&record_state, now_us);
  // One later period takes the bridges' last in-flight current sample. Once
  // stopped, cooling needs no recurring IRQ-masked heat-window reads.
  if (RunBoardOwnsMotor() || (heat_followup && now_us != heat_off_us)) {
    TakeHeat();
    heat_followup = false;
  }
  const uint64_t heat_elapsed = now_us - heat_us;
  heat_us = now_us;
  if (heat_id != 0U) {
    MotorHeatStep(&heat, heat_window.sum_sq_a2, heat_window.count,
                  (uint32_t)heat_elapsed, RunBoardOwnsMotor());
  }
  heat_window = (MotorBoardHeatWindow){{0}, {0}};
  view.heat_max[0] = heat.h_max[0];
  view.heat_max[1] = heat.h_max[1];
  view.heat_warning = MotorHeatWarning(&heat);
  const uint32_t elapsed_us = (DWT->CYCCNT - begin) / kCyclesPerUs;
  if (elapsed_us > view.control_max_us) {
    view.control_max_us = elapsed_us;
  }
}

// Called only while this background owner still holds the record generation.
// Capture the wait before Finish's all-points hash, and before Return makes
// it possible for the control task to reset the ring for the next run.
static void ProbeDrain(void) {
#if HUIYA_LOAD_PROBE
  const uint32_t begin = DWT->CYCCNT;
  const uint32_t read = queue.read;
  const bool waiting = queue.written != read;
  RUN_RECORD_PUBLISH_BARRIER();
  const uint32_t oldest =
      waiting ? probe_queue_cycles[read % kRunRecordQueueSlots] : begin;
  const uint32_t taken = (uint32_t)RunRecordDrain(&record, &queue);
  LoadProbeBegin(&gLoadProbeBackground.sequence);
  gLoadProbeBackground.drains += taken != 0U ? 1U : 0U;
  LoadProbeMax(&gLoadProbeBackground.drain_batch_max, taken);
  if (taken != 0U) {
    LoadProbeMax(&gLoadProbeBackground.record_wait_max, DWT->CYCCNT - oldest);
  }
  LoadProbeEnd(&gLoadProbeBackground.sequence);
#else
  (void)RunRecordDrain(&record, &queue);
#endif
}

void RunBoardBackground(void) {
#if HUIYA_RUNLOG_ENABLED
  RunLogBackground();
#endif
  if (gRunBoardSwd.nonce != gRunBoardSwd.seen) {
    const uint32_t nonce = gRunBoardSwd.nonce;
    const uint32_t action = gRunBoardSwd.action;
    if (action == kRunBoardSwdActionStop) {
      RunBoardRequestStop();
      gRunBoardSwd.reject = kRunBoardSwdStopAccepted;
    } else if (swd_arm_pending && action == kRunBoardSwdActionArmInhibited) {
      // Consume now: a request seen before the preceding arm's verdict must
      // never become a new run after that run stops and returns its record.
      gRunBoardSwd.reject = kRunBoardArmBusy;
    } else {
      const RunBoardArmResult r = action == kRunBoardSwdActionArmInhibited
                                      ? RunBoardArmFromUi(true)
                                      : kRunBoardSwdUnknownAction;
      gRunBoardSwd.reject =
          (uint32_t)(r == kRunBoardArmOk ? kRunBoardArmPending : r);
    }
    // Completion may update only the mailbox of the accepted arm. Once a
    // later nonce is consumed, that arm's verdict remains in view.last_arm.
    swd_arm_pending = gRunBoardSwd.reject == kRunBoardArmPending;
    gRunBoardSwd.seen = nonce;
  } else if (swd_arm_pending && arm_result != kRunBoardArmPending) {
    gRunBoardSwd.reject = arm_result;
    swd_arm_pending = false;
  }
  FlashPass(); // the Flash record's op, while stopped only.
  PlanStep();   // Before this pass's record writes (the same task).
  const uint32_t g = record_generation;
  if (flash_load_generation != 0U ||  // the load owns the storage.
      !RunRecordStateMayWrite(&record_state, g)) {
    PrepareRamStep();
    return;
  }
  ProbeDrain();
  if (RunRecordStateFinalizing(&record_state, g)) {
    // Include the last producer tail in the drain wait, before timing Finish.
    ProbeDrain();
#if HUIYA_LOAD_PROBE
    const uint32_t probe_finish = DWT->CYCCNT;
#endif
    // Use the verdict published with this generation's end. A later run
    // without a recorder can already be using the board's stop state.
    bool complete =
        RunRecordFinish(&record, &queue, queue.end.may_finalize, true);
#if HUIYA_LOAD_PROBE
    LoadProbeBegin(&gLoadProbeBackground.sequence);
    ++gLoadProbeBackground.finish_count;
    LoadProbeMax(&gLoadProbeBackground.finish_max, DWT->CYCCNT - probe_finish);
    LoadProbeEnd(&gLoadProbeBackground.sequence);
#endif
    // Validate the exporter before publishing Sealed. A refusal is terminal
    // for this generation, rather than retrying every pass until PC timeout.
    if (complete && !BeginRam(g)) {
      complete = false;
      RunRecordAbort(&record);
    }
    if (!RunRecordStateClose(&record_state, g, complete)) {
      RunRecordAbort(&record);
    }
    // Only the last recorded arm that started publishes its result: a
    // refused arm's generation is finished as lost without overwriting the
    // earlier run's result. An earlier generation finished during a run
    // without a record still publishes; the view hides it.
    if (g == armed_record_generation) {
      record_result.generation = 0U;
      RUN_RECORD_PUBLISH_BARRIER();
      record_result.points = (uint32_t)record.record.point_count;
      record_result.events = (uint32_t)record.record.event_count;
      record_result.intervals = (uint32_t)record.exclusions.count;
      record_result.record_id = record.fingerprint;
      record_result.record_fault = record.record.fault;
      // Goal minus Start event, the way the Flash save names it.
      const size_t n = record.record.event_count;
      record_result.start_goal_m =
          record.record.complete && n >= 2U
              ? record.record.events[n - 1U].position_m -
                    record.record.events[0].position_m
              : 0.0f;
      record_result.gaps = record.gaps;
      record_result.record_complete = record.record.complete;
      record_result.exclusions_complete = record.exclusions.complete;
      RUN_RECORD_PUBLISH_BARRIER();
      record_result.generation = g;
    }
    RunRecordStateReturn(&record_state, g);
    if (g == flash_save_reserved) {
      // a normal Goal stop or an accepted Goal
      // reserved it; saved once it is Sealed and the outputs are off. A
      // record that failed releases it.
      if (complete && g == armed_record_generation) {
        FlashSaveAfterRun(g);
      }
      flash_save_reserved = 0U;
    }
  } else if (RunRecordStateMayWrite(&record_state, g) &&
             RunRecordStateRead(&record_state).phase == kRecordFailed) {
    // Failed by the completion watch (Off + 1 s) before this task came back:
    // the late result is thrown away and the storage still returned before
    // Off + 3 s (section 4.3), so the run stays Failed, never Fatal.
    RunRecordAbort(&record);
    RunRecordStateReturn(&record_state, g);
  }
  PrepareRamStep();
}
