#include "runtime_board.h"

#include "motor_board.h"
#include "trace_board.h"
#include "uart_board.h"
#ifdef HUIYA_TIMING_PROFILE
#include "timing_profile.h"
#endif

#include <stdatomic.h>
#include <stddef.h>
#include <string.h>

#include "FreeRTOS.h"
#include "foc_timeline.h"
#include "load_board.h"
#include "main.h"
#include "optics_demand.h"
#include "rtos_status.h"
#include "run_input_board.h"
#include "sensor_board.h"
#include "task.h"
#include "timing_probe.h"

static const uint32_t kServicePeriodUs = 50;
// The shortest wake: TIM7 stops counting at ARR 0. Also the re-poll of an
// optical stop or of a scan past its expected end.
static const uint32_t kShortestWakeUs = 5;
static const uint32_t kLongestSleepUs = 1000;
static const uint32_t kImuFallbackWakeUs = 100;
static const uint32_t kPublishPeriodUs = 1000;
static const uint32_t kBatteryPeriodUs = 100000;
/* The LED of a set is switched by TIM17 and DMA: on 165 us
   per set. kSensorBoardPulseCapUs (520 us) is only the board's last resort,
   forcing the LED off and releasing a set whose LED did not go off by
   itself; sensor.c keeps it for the status. */
enum { kOpticalPulseCapUs = kSensorBoardPulseCapUs };
// sensor.c takes a cap above 100 us and below the period (1 ms is the
// shortest in use).
_Static_assert(kOpticalPulseCapUs > 100 && kOpticalPulseCapUs < 1000,
               "LED pulse cap outside the 1 ms period's valid range");
// A set, start to its overdue time, fits the 1 ms control period of a run.
_Static_assert(kSensorBoardSetOverdueUs < 1000, "an optical set outgrows 1 ms");
/* sensorTask's backup start in a run: only when no control signal came for this long, and then not
   again before the next control signal. */
static const uint32_t kOpticalBackupUs = 2000;
#if UINTPTR_MAX == 0xFFFFFFFFu
/* SWD reads of the Sensor: the
   counters, the causes and the last set's time and length, then the pair. */
_Static_assert(offsetof(Sensor, completed) == 22 * 4 &&
                   offsetof(Sensor, failed) == 23 * 4 &&
                   offsetof(Sensor, scan_refused) == 26 * 4 &&
                   offsetof(Sensor, cut) == 27 * 4 &&
                   offsetof(Sensor, causes) == 28 * 4 &&
                   offsetof(Sensor, stop_errors) == 39 * 4 &&
                   offsetof(Sensor, pair_cycles) == 41 * 4 &&
                   offsetof(Sensor, battery_code) == 44 * 4 + 2 &&
                   offsetof(Sensor, pair) == 45 * 4,
               "Sensor word map for SWD changed: update sensor.h and the spec");
#endif
#ifdef HUIYA_TIMING_FAST_OPTICAL
static const uint32_t kOpticalPeriodUs = 1000;
#else
static const uint32_t kOpticalPeriodUs = 200000;
#endif
static const uint32_t kOpticalPulseUs = kOpticalPulseCapUs;
// The pairs of a run, of either image: the
// period.
static const uint32_t kFastOpticalPeriodUs = 1000;
static const uint32_t kFastOpticalPulseUs = kOpticalPulseCapUs;
static const uint32_t kSensorDeadlineUs = 10000;
static const float kBatteryVoltsPerCode = 3.3f * 11.0f / 4095.0f;
static DeviceRuntime devices;
static DevicePanelState panel_state;
static DevicePanelFrame panel_frame;
static Sensor sensor;
static SensorPair last_pair;
// The longest start→EOT of the sets taken (gRuntimeBoardLed.max_us).
static uint32_t led_max_length_cycles;
static DeviceBoardInputs inputs;
static uint32_t cycles_last, cycles_per_us, time_remainder;
static uint64_t time_total_us, now_us;
static uint64_t imu_token, oled_token;
static size_t imu_size;
static bool imu_active, oled_active, sensor_ready, sensor_failed;
/* Who wants the pairs and which pairs are theirs (optics_demand.h);
   optical_enabled mirrors demand.enabled. ui_optical_session: the UI's
   part, from its last command. */
static OpticsDemand demand;
static bool optical_enabled, optical_valid, battery_valid;
static uint32_t ui_optical_session;
static bool motor_pause_requested, motor_pause_healthy, motor_acquisition_pause;
static bool storage_pause_requested;
typedef struct {
  char rows[2][kPanelRowBytes];
  uint32_t optical_session;  // 0: the UI wants no pairs.
  uint32_t generation, gyro_generation;
} UiCommand;
static UiCommand ui_command;
static uint32_t ui_consumed, gyro_consumed;
static uint32_t optical_last, battery_last, published_last;
static uint32_t service_calls, max_service_cycles, long_service_count;
// Bumped by TIM7 (priority 6) and the IMU handlers (7), which can nest.
static atomic_uint_fast32_t wake_count;
static uint32_t wake_consumed, missed_wakes;
// The first untaken wake's DWT time.
static volatile uint32_t wake_stamp_cycles, wake_stamp_pending;
// Sensor task waits that ended by their bound.
static volatile uint32_t wake_wait_timeouts;
static uint16_t battery_code, encoder_left, encoder_right;
static uint64_t battery_received_us, moved_us;
volatile RuntimeBoardStatus gRuntimeBoardStatus;
/* sample_pc.py reads the five service counters at the end of the status
   (size - 24): new fields go before them. */
_Static_assert(offsetof(RuntimeBoardStatus, service_calls) + 24U ==
                   sizeof(RuntimeBoardStatus),
               "service counters no longer end RuntimeBoardStatus");
volatile RuntimeBoardLedStatus gRuntimeBoardLed;
#ifdef HUIYA_TIMING_PROFILE
// Independent diagnostic ABI, frozen when the timed window stops.
// 0 failed, 1 completed, 2 last pre-failure phase, 3 mark age us,
// 4 pulse age us, 5 gyro state, 6 fault, 7 restarts, 8 samples,
// 9 IMU generation, 10 IMU fault, 11 failures while a set was held,
// 12 unused since (one set, no separate ON scan; 4 is 0
// likewise), 13 other, 14/15 reserved. Abort outside SensorPoll is
// deliberately not an event.
volatile uint32_t gTimingAcquisition[16];
// Max set start→EOT, max set start→take, max gyro sample age at
// publication, reserved, service/optical/pulse us, skips (all us).
volatile uint32_t gTimingRuntimeMetrics[8];
#endif

// A 32-bit difference and remainder instead of dividing a 64-bit total, which
// is a library call on this core.
static uint64_t NowUs(void) {
  const uint32_t cycles = DWT->CYCCNT;
  const uint32_t delta = cycles - cycles_last;
  cycles_last = cycles;
  time_total_us += delta / cycles_per_us;
  time_remainder += delta % cycles_per_us;
  if (time_remainder >= cycles_per_us) {
    time_remainder -= cycles_per_us;
    ++time_total_us;
  }
  return time_total_us;
}
// The time now on the now_us clock without advancing it: the optical arm,
// scan start and LED-off marks and the next optical wake need the time of the
// action, not of the start of this pass. With the carried
// remainder it is the floor of the true time, as now_us is: one rounding rule
// for every reading.
static uint64_t FreshNowUsAt(uint32_t cycles) {
  return now_us + (time_remainder + (cycles - cycles_last)) / cycles_per_us;
}
static uint64_t FreshNowUs64(void) { return FreshNowUsAt(DWT->CYCCNT); }
static uint32_t FreshNowUs(void) { return (uint32_t)FreshNowUs64(); }
static uint32_t SensorClock(void* context) {
  (void)context;
  return FreshNowUs();
}
/* the held set's start on SensorClock's clock, the
   clock and the age from one DWT read (an interrupt between two reads
   would move the start). */
static bool SensorHeldStart(void* context, uint32_t* start_us) {
  (void)context;
  uint32_t cycles, age;
  if (!SensorBoardHeldAge(&cycles, &age)) {
    return false;
  }
  // +1 us, never before the start (two round-downs).
  *start_us = (uint32_t)FreshNowUsAt(cycles) - age + 1U;
  return true;
}

// The battery's age now, not at the start of this step: the supervisor's limit
// counts it, so the time this step already took must not be left out.
static uint32_t BatteryAgeUs(void) {
  if (now_us < battery_received_us) {
    return UINT32_MAX;
  }
  const uint64_t age = (now_us - battery_received_us) +
                       (DWT->CYCCNT - cycles_last) / cycles_per_us;
  return age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
}

static bool ImuSubmit(void* context, const Lsm6dsv16xRequest* request) {
  (void)context;
  if (!DeviceBoardImuStart(now_us, request,
                           devices.config.imu.transfer_timeout_us)) {
    return false;
  }
  imu_active = true;
  imu_token = request->token;
  imu_size = request->size;
  // Start the clocks now: the CS setup is a microsecond, not worth another
  // wake.
  NVIC_ClearPendingIRQ(SPI3_IRQn);
  NVIC_EnableIRQ(SPI3_IRQn);
  if (DeviceBoardImuWaitGuard()) {
    uint8_t unused[sizeof(request->tx)];
    (void)DeviceBoardImuPoll(now_us, unused, imu_size);
  }
  return true;
}
#if HUIYA_FOC_TIMELINE
// Tuning image only, written over SWD: no IMU read completes for this long,
// counted from now, or from the start of a run with gImuInjectInRun set.
volatile uint32_t gImuInjectHoldUs, gImuInjectInRun;
static bool ImuInjectHolding(void) {
  static uint64_t until_us;
  if (gImuInjectHoldUs != 0U &&
      (gImuInjectInRun == 0U || gFocTimelineCollect)) {
    until_us = now_us + gImuInjectHoldUs;
    gImuInjectHoldUs = 0U;
  }
  return now_us < until_us;
}
// Also tuning image only: every OLED transfer fails, and the optical release
// reports failure though it ran, for this long from now.
volatile uint32_t gOledInjectFailUs, gSensorInjectStopFailUs;
static uint64_t oled_inject_until_us, sensor_inject_until_us;
static bool InjectHolding(volatile uint32_t* request, uint64_t* until_us) {
  if (*request != 0U) {
    *until_us = now_us + *request;
    *request = 0U;
  }
  return now_us < *until_us;
}
/* A release still busy (the LED not yet off) stays busy: only its end
   fails.: in the order of a real failed release, the permit is 0 before the board frees the flag, so no controlTask
   start slips in before sensor.c's fault; a release so marked ends in
   Error even if the window closes while it is busy.:
   zeroed again before every real release while so marked: a permit
   written between a Busy and the Done (SensorSetPermit) is not left on. */
static SensorStatus (*injected_release)(void*, bool);
static bool injected_release_fails;
static SensorStatus InjectedRelease(void* context, bool failed) {
  if (!injected_release_fails &&
      InjectHolding(&gSensorInjectStopFailUs, &sensor_inject_until_us)) {
    injected_release_fails = true;
  }
  if (injected_release_fails) {
    SensorBoardSetPermit(0U);
  }
  const SensorStatus status = injected_release(context, failed);
  if (status == kSensorBusy || !injected_release_fails) {
    return status;
  }
  injected_release_fails = false;
  return kSensorError;
}
#endif

static bool ImuTake(void* context, uint64_t* token, bool* ok, uint8_t* rx,
                    size_t* size) {
  (void)context;
  if (!imu_active) {
    return false;
  }
#if HUIYA_FOC_TIMELINE
  if (ImuInjectHolding()) {
    return false;
  }
#endif
  DeviceBoardStatus status = DeviceBoardImuPoll(now_us, rx, imu_size);
  // The transfer may just have ended: finish its 1 us hold in this service.
  if (status == kDeviceBoardBusy && DeviceBoardImuWaitGuard()) {
    status = DeviceBoardImuPoll(now_us, rx, imu_size);
  }
  if (status == kDeviceBoardBusy) {
    return false;
  }
  imu_active = false;
  *token = imu_token;
  *ok = status == kDeviceBoardDone;
  *size = *ok ? imu_size : 0;
  return true;
}
// Background reads: the board's timer and SPI3 interrupts read
// the IMU; this service only takes the newest frame.
static uint32_t imu_stream_seen, imu_stream_errors_seen;
static bool ImuStream(void* context, bool on) {
  (void)context;
  if (!on) {
    DeviceBoardImuStreamStop();
    return true;
  }
  imu_stream_errors_seen = gDeviceBoardImuStream.errors;
  return DeviceBoardImuStreamStart();
}
static bool ImuFrame(void* context, DeviceImuFrame* output) {
  (void)context;
#if HUIYA_FOC_TIMELINE
  if (ImuInjectHolding()) {
    return false;
  }
#endif
  const uint32_t errors = gDeviceBoardImuStream.errors;
  DeviceBoardImuFrame frame;
  const bool has_data = DeviceBoardImuStreamTake(&imu_stream_seen, &frame);
  *output = (DeviceImuFrame){.has_data = has_data,
                             .failed_reads = errors - imu_stream_errors_seen};
  imu_stream_errors_seen = errors;
  if (has_data) {
    // The transfer's end on the now_us clock: now_us stands for cycles_last.
    output->received_us = DeviceBoardImuReceivedUs(
        now_us, cycles_last, frame.done_cycles, cycles_per_us);
    memcpy(output->data, frame.data, sizeof(output->data));
  }
  return has_data || output->failed_reads != 0U;
}
static bool ImuCancel(void* context) {
  (void)context;
  DeviceBoardImuCancel();
  imu_active = false;
  return true;
}
static bool ImuAvailable(void* context) {
  (void)context;
  return DeviceBoardImuAvailable();
}
static void OledReset(void* context, bool released) {
  (void)context;
  DeviceBoardDisplayReset(released);
}
static bool OledSubmit(void* context, uint64_t token, uint8_t address,
                       bool probe, const uint8_t* data, size_t size) {
  (void)context;
  if (!DeviceBoardI2cStart(now_us, address, data, probe ? 0 : size)) {
    return false;
  }
  oled_active = true;
  oled_token = token;
  return true;
}
static bool OledTake(void* context, uint64_t* token, bool* ok) {
  (void)context;
  if (!oled_active) {
    return false;
  }
  const DeviceBoardStatus status = DeviceBoardI2cPoll(now_us);
  if (status == kDeviceBoardBusy) {
    return false;
  }
  oled_active = false;
  *token = oled_token;
  *ok = status == kDeviceBoardDone;
#if HUIYA_FOC_TIMELINE
  if (InjectHolding(&gOledInjectFailUs, &oled_inject_until_us)) {
    *ok = false;
  }
#endif
  return true;
}
static bool OledCancel(void* context) {
  (void)context;
  DeviceBoardI2cCancel();
  oled_active = false;
  return true;
}

bool RuntimeBoardInit(void) {
  if (SystemCoreClock != 280000000U) {
    return false;
  }
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  cycles_last = DWT->CYCCNT;
  cycles_per_us = SystemCoreClock / 1000000U;
  time_total_us = 0;
  time_remainder = 0;
  now_us = 0;
  DeviceBoardInit();
  MotorBoardInit();
  const DeviceConfig config = {
      // Samples arrive every 531 us (1,884 per second measured; nominal ODR
      // 1.92 kHz). The wait runs from receipt and a read takes about 115 us
      // more
      // under FOC load, so the wait plus the read must stay under the period or
      // samples are skipped with no fault: 450 us lost 6 % while running.
      // stream_frames: once ready, TIM12 and SPI3 interrupts read the IMU
      // every 500 us in the background; sample_wait_us is then
      // unused.
      .imu = {4, 2000, 3000, 10000, 100, 300, 2000, 100000, 350, 10000, true},
      .imu_restart_delay_us = 10000,
      .calibration = kGyroCalDefaultConfig,
      .max_imu_age_us = 2000,
      .oled_timeout_us = 20000,
      .oled_restart_delay_us = 50000};
  const DeviceIo io = {.imu_submit = ImuSubmit,
                       .imu_take = ImuTake,
                       .imu_cancel = ImuCancel,
                       .imu_available = ImuAvailable,
                       .imu_stream = ImuStream,
                       .imu_frame = ImuFrame,
                       .oled_reset = OledReset,
                       .oled_submit = OledSubmit,
                       .oled_take = OledTake,
                       .oled_cancel = OledCancel};
  if (!DeviceRuntimeInit(&devices, &config, &io, 0)) {
    return false;
  }
  DeviceRuntimeUseExternalPanel(&devices);
  const SensorConfig sensor_config = {
      kOpticalPeriodUs,  kOpticalPulseUs,     kSensorBoardSetOverdueUs,
      kSensorDeadlineUs, kSensorFaultRetryUs, kSensorBoardSetDoneUs};
  SensorIo sensor_io = SensorBoardIo();
  sensor_io.now = SensorClock;
  sensor_io.held_start = SensorHeldStart;
#if HUIYA_FOC_TIMELINE
  injected_release = sensor_io.release;
  sensor_io.release = InjectedRelease;
#endif
  if (!SensorInit(&sensor, &sensor_config, &sensor_io)) {
    return false;
  }
  // A sensor board that fails (SPI4 not reading back) fails the sensor only:
  // the rest of the runtime runs, and motors stay blocked by its readiness.
  sensor_failed = !SensorBoardInit(SystemCoreClock);
  return true;
}

bool RuntimeBoardPeek(RuntimeBoardPeekView* output) {
  for (unsigned attempt = 0; attempt < 3U; ++attempt) {
    const uint32_t before = gRuntimeBoardStatus.sequence;
    if (before & 1U) {
      continue;
    }
    __DMB();
    const RuntimeBoardPeekView view = {
        .sequence = before,
        .sensor_completed = gRuntimeBoardStatus.sensor_completed,
        .now_us = gRuntimeBoardStatus.now_us,
        .imu_received_us = gRuntimeBoardStatus.device.imu.gyro.received_us,
        .battery_received_us = gRuntimeBoardStatus.battery_received_us,
        .battery_v = gRuntimeBoardStatus.battery_v,
        .imu_ready = gRuntimeBoardStatus.device.imu_status == kLsm6dsv16xReady,
        .acquisition_paused =
            gRuntimeBoardStatus.motor_acquisition_pause_requested ||
            gRuntimeBoardStatus.motor_acquisition_pause,
        .oled_ready =
            gRuntimeBoardStatus.device.oled_status == kDeviceOledReady,
        .battery_valid = gRuntimeBoardStatus.battery_valid,
        .optical_enabled = gRuntimeBoardStatus.optical_enabled,
        .optical_demands = gRuntimeBoardStatus.optical_demands};
    __DMB();
    if (gRuntimeBoardStatus.sequence == before) {
      *output = view;
      return true;
    }
  }
  return false;
}

void RuntimeBoardRead(RuntimeBoardStatus* output) {
  if (output == NULL) {
    return;
  }
  RtosCriticalEnter();
  const FocTimelineCriticalMark critical_begin = FocTimelineCriticalBegin();
  *output = gRuntimeBoardStatus;
  FocTimelineCriticalEnd(critical_begin);
  RtosCriticalExit();
}

void RuntimeBoardSetUi(const char rows[2][kPanelRowBytes], bool optical,
                       bool restart_gyro) {
  if (rows == NULL) {
    return;
  }
  // This producer runs in backgroundTask. Only the final bounded copy masks
  // sensor preemption; attitude and drawing never execute inside that lock.
  RuntimeBoardStatus snapshot;
  RuntimeBoardRead(&snapshot);
  if (restart_gyro || gyro_consumed != ui_command.gyro_generation) {
    memset(&panel_state, 0, sizeof(panel_state));
    snapshot.device.corrected_valid = false;
  }
  DevicePanelCompute(&panel_state, &snapshot.device, 50000U, snapshot.now_us,
                     rows, &panel_frame);
  // A new session each time the UI starts to want the pairs, so a stop and
  // a start between two sensor passes are still two demands.
  static bool optical_before;
  static uint32_t optical_session;
  if (optical && !optical_before && ++optical_session == 0U) {
    optical_session = 1U;
  }
  optical_before = optical;
  RtosCriticalEnter();
  const FocTimelineCriticalMark critical_begin = FocTimelineCriticalBegin();
  DeviceRuntimeSetPanel(&devices, &panel_frame);
  memcpy(ui_command.rows, rows, sizeof(ui_command.rows));
  ui_command.optical_session = optical ? optical_session : 0U;
  if (restart_gyro) {
    ++ui_command.gyro_generation;
  }
  ++ui_command.generation;
  FocTimelineCriticalEnd(critical_begin);
  RtosCriticalExit();
}
void RuntimeBoardWake(void) {
  // Record only: the first wake a pass has not yet taken. A
  // nested handler between the test and the stamp only makes it later.
  if (wake_stamp_pending == 0U) {
    wake_stamp_cycles = DWT->CYCCNT;
    wake_stamp_pending = 1U;
  }
  atomic_fetch_add_explicit(&wake_count, 1U, memory_order_relaxed);
}
void RuntimeBoardWaitTimeout(void) { ++wake_wait_timeouts; }
/* Optics only while a consumer uses the pairs: the UI's screens that
   show or collect them (line calibration, the sensor display, the timing
   profile's measurement) and a run that reads the pairs, armed or running
   (run_input_board.h). Idle menus and motor work alone keep the LED off: no
   motor path reads the pairs, and the motors' readiness needs the sensor
   path, not pairs. The battery read shares the path and goes on either way.

   Who starts a set:
   while a run wants the pairs (and always in the timing image, whose control
   step stands for a run's), controlTask right after its step
   (RuntimeBoardOpticsControlSignal), so the set is in before the next step;
   sensorTask only as a backup, when no control signal came for
   kOpticalBackupUs, and then not again before the next one. Otherwise (a UI
   screen) sensorTask every sensor.config.period_us (200 ms). Every start
   carries the permit sensorTask set for the demand of now: a new one at each
   demand edge and after a motor-exclusive pause, 0 while nothing may start.
   control_permit is the permit when control paces the sets, else 0. */
static uint32_t permit_number;
static volatile uint32_t control_permit;
// Written by controlTask only: its signals and the last one's DWT time.
static volatile uint32_t control_signals, control_signal_cycles;
// The signals seen, from when the backup counts, and whether it was spent.
static uint32_t backup_signals, backup_base_cycles;
static bool backup_spent;
void RuntimeBoardOpticsControlSignal(void) {
  control_signal_cycles = DWT->CYCCNT;
  __DMB();
  control_signals = control_signals + 1U;
  const uint32_t permit = control_permit;
#ifndef HUIYA_TIMING_FAST_OPTICAL
  // The run may have ended since sensorTask set the permit.
  if (RunInputOpticsSession() == 0U) {
    return;
  }
#endif
  if (permit != 0U) {
    // Refused (counted by the board) while a set or a battery read holds
    // the flag, or within the OFF settle of the last set's LED off.
    (void)SensorBoardStart(permit);
  }
}
static bool ControlPaced(void) {
#ifdef HUIYA_TIMING_FAST_OPTICAL
  return true;
#else
  return demand.run != 0U && RunInputOpticsSession() == demand.run;
#endif
}
static void NewPermit(void) {
  if (++permit_number == 0U) {
    permit_number = 1U;
  }
}
static void BackupRebase(uint32_t signals, uint32_t cycles) {
  backup_signals = signals;
  backup_base_cycles = cycles;
  backup_spent = false;
}
// The control signals since the last pass move the backup's count.
static void BackupFollow(void) {
  const uint32_t signals = control_signals;
  __DMB();
  if (signals != backup_signals) {
    BackupRebase(signals, control_signal_cycles);
  }
}
static uint32_t BackupUntilUs(void) {
  const uint32_t elapsed = (DWT->CYCCNT - backup_base_cycles) / cycles_per_us;
  return elapsed >= kOpticalBackupUs ? 0U : kOpticalBackupUs - elapsed;
}
static void UpdatePermit(void) {
  const uint32_t want = sensor_ready && !sensor_failed && optical_enabled &&
                                !motor_pause_requested
                            ? permit_number
                            : 0U;
  if (sensor.permit != want) {
    SensorSetPermit(&sensor, want);
  }
  control_permit = want != 0U && ControlPaced() ? want : 0U;
}

// Time until this service has work, instead of a fixed 20 kHz wake. An IMU
// transfer in flight has a fallback in case its end-of-transfer interrupt does
// not arrive, the motor service keeps the 50 us re-poll while it has work, and
// 1 ms is the longest sleep. An optical set wakes the
// service by its SPI4 end interrupt, and a held set is looked at again at
// its overdue time. Every
// source counts from one reading of the clock taken here, at the end of the
// pass, as the timer starts then, not from the pass's start.
static uint32_t UntilPeriod(uint32_t now, uint32_t last, uint32_t period) {
  const uint32_t elapsed = now - last;
  return elapsed >= period ? 0U : period - elapsed;
}
static uint32_t Earlier(uint32_t a, uint32_t b) { return a < b ? a : b; }
static uint32_t NextWakeUs(void) {
  const uint64_t fresh64 = FreshNowUs64();
  const uint32_t now = (uint32_t)fresh64;
  uint32_t next = kServicePeriodUs;
  // A battery read or a fault times its own looks (SensorNextWakeUs, G3).
  if (sensor_ready && !motor_pause_requested && MotorBoardServiceSettled()) {
    next = DeviceRuntimeNextWakeUs(&devices, fresh64, kLongestSleepUs);
    if (imu_active) {
      next = Earlier(next, kImuFallbackWakeUs);
    }
    if (sensor.phase == kSensorIdle && optical_enabled) {
      if (!ControlPaced()) {
        next = Earlier(next,
                       UntilPeriod(now, optical_last, sensor.config.period_us));
      } else if (!backup_spent) {
        next = Earlier(next, BackupUntilUs());
      }
    }
    const uint32_t battery_period =
        MotorBoardFastVmMonitoring() ? 5000U : kBatteryPeriodUs;
    next = Earlier(next, UntilPeriod(now, battery_last, battery_period));
    next = Earlier(
        next, UntilPeriod(now, (uint32_t)published_last, kPublishPeriodUs));
  }
  if (sensor_ready) {
    next = Earlier(next, SensorNextWakeUs(&sensor, now));
  }
  return next < kShortestWakeUs ? kShortestWakeUs : next;
}
/* One pulse, armed at the end of the pass: the next wake is delay_us after
   this pass, never during it, so a pass longer than the shortest wake cannot
   queue another one behind it. UG restarts
   the prescaler with the counter, so the first microsecond is a whole one;
   URS keeps that update from raising the interrupt (RM0455
   TIMx_CR1 URS, TIMx_EGR UG). */
static void ScheduleWake(uint32_t delay_us) {
  TIM7->CR1 = TIM_CR1_URS;
  TIM7->ARR = delay_us - 1U;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  TIM7->CR1 = TIM_CR1_URS | TIM_CR1_OPM | TIM_CR1_CEN;
}
// Task-level exclusion for the motor board's stop path (motor_board.h).
void MotorBoardTaskLockEnter(void) { RtosCriticalEnter(); }
void MotorBoardTaskLockExit(void) { RtosCriticalExit(); }

void RuntimeBoardStep(void) {
  const uint32_t started = DWT->CYCCNT;
  if (wake_stamp_pending != 0U) {
    // Record only: wake interrupt -> this pass's start.
    // An interrupt between `started` and the test can stamp after the start.
    const uint32_t stamp = wake_stamp_cycles;
    wake_stamp_pending = 0U;
    TimingSensorWake(TimingWakeDelayUs(started, stamp, cycles_per_us));
  }
  const uint32_t wakes =
      (uint32_t)atomic_load_explicit(&wake_count, memory_order_relaxed);
  const uint32_t pending = wakes - wake_consumed;
  const uint32_t missed_now = pending > 1U ? pending - 1U : 0U;
  missed_wakes += missed_now;
  wake_consumed = wakes;
  now_us = NowUs();
  const uint32_t step_cycles = cycles_last;  // The raw count now_us stands for.
  // Extend the board's clock even when optical acquisition is disabled.
  const uint32_t sensor_now = SensorBoardNowUs();
  const uint32_t now = (uint32_t)now_us;
  // The lower-priority producer cannot run while this task executes. Its
  // short critical-section copy prevents preemption halfway through a command.
  if (ui_consumed != ui_command.generation) {
    ui_consumed = ui_command.generation;
    if (gyro_consumed != ui_command.gyro_generation) {
      gyro_consumed = ui_command.gyro_generation;
      (void)DeviceRuntimeRestartGyro(&devices, now_us);
    }
    ui_optical_session = ui_command.optical_session;
  }
  // The pairs follow the demand: none while no consumer wants them, a pair
  // in progress when it ends is aborted, not failed, and pairs from before
  // an edge are never taken.
  // The floor is the board's last set number: a set started before the edge,
  // by either task, is never taken.
  const OpticsDemandEdge edge = OpticsDemandStep(
      &demand, ui_optical_session, RunInputOpticsSession(),
      MotorBoardExclusive(), sensor_ready, SensorBoardSetCount());
  optical_enabled = demand.enabled;
  if (edge.changed) {
    optical_valid = false;
    RunInputLineReset();  // A run reads only pairs of its own demand.
    if (edge.abort) {
      SensorAbort(&sensor, now);
    }
    optical_last = now - kOpticalPeriodUs;
    NewPermit();
    BackupRebase(control_signals, step_cycles);
  }
  DeviceBoardReadInputs(&inputs);
  // Encoder movement invalidates stationary gyro calibration. This quiet
  // gate does not claim a calibrated wheel-speed estimate.
  if (inputs.encoder_left != encoder_left ||
      inputs.encoder_right != encoder_right) {
    moved_us = now_us;
  }
  encoder_left = inputs.encoder_left;
  encoder_right = inputs.encoder_right;
  const bool quiet = now_us >= moved_us && now_us - moved_us >= 200000;
#ifdef HUIYA_TIMING_DETAIL
  const uint32_t device_begin = TimingProfileBegin(3);
#endif
  // Publish the IMU frame already completed by DMA before judging its age
  // for the motor. SPI3 ownership and pauses are still checked by the owners.
  // The gyro receipt is fresh below 5 ms by its receipt time, the same rule
  // as the tuning control step. Only the age failed, or the
  // IMU only stopped sending samples: the motor side names it
  // so a run keeps its bounded brake and ends as input_stale, not as a body
  // fault. A communication or setting fault stays Lost.
  // A driving run keeps its drive through an optical fault, which the sensor
  // retries by itself.
  const RunInputMotorSensors motor_sensors_class = RunInputMotorSensorsStep(
      &devices, now_us, !MotorBoardActive(), quiet ? 0.0f : 1.0f,
      sensor_ready && !sensor_failed &&
          (sensor.phase != kSensorFault || MotorBoardOpticsFaultTolerated()),
      MotorBoardImuStallTolerated());
#ifdef HUIYA_TIMING_DETAIL
  TimingProfileEnd(3, device_begin);
#endif
  const bool normal_motor_sensors_ready =
      motor_sensors_class == kRunInputMotorReady;
  const bool motor_imu_stale_only =
      motor_sensors_class == kRunInputMotorImuStale;
  const bool motor_sensors_ready =
      motor_pause_requested
          ? motor_pause_healthy && sensor.phase != kSensorFault &&
                devices.imu.status != kLsm6dsv16xFaulted &&
                devices.imu.fault == kLsm6dsv16xNoFault
          : normal_motor_sensors_ready;
  const bool defer_resume_start =
      !MotorBoardExclusive() && !MotorBoardMaintenanceRequested() &&
      !motor_pause_requested &&
      // A held SPI3 lock stops the IMU; only the motor service returns it.
      !DeviceBoardDriverLocked() &&
      (gMotorBoardCommand.action == 3U || gMotorBoardCommand.action == 4U ||
       gMotorBoardCommand.action == 5U ||
       (gMotorBoardCommand.action == 6U ||
        (gMotorBoardCommand.action == 9U ||
         gMotorBoardCommand.action == 10U))) &&
      !normal_motor_sensors_ready && devices.imu.status != kLsm6dsv16xFaulted &&
      devices.imu.fault == kLsm6dsv16xNoFault && !sensor_failed &&
      sensor.phase != kSensorFault;
  // Keep polling startup while the next calibration nonce remains unconsumed.
  // Its existing driver deadline turns a failed restart into an explicit fault.
  // MotorBoardStop consumes the mailbox immediately even while service defers.
  if (!defer_resume_start && MotorBoardServiceDue(now_us)) {
    MotorBoardService(now_us,
                      motor_sensors_ready ? kMotorSensorsReady
                      : !motor_pause_requested && motor_imu_stale_only
                          ? kMotorSensorsImuStale
                          : kMotorSensorsLost,
                      (float)battery_code * kBatteryVoltsPerCode,
                      battery_valid && now_us >= battery_received_us &&
                          now_us - battery_received_us < 300000U,
                      motor_acquisition_pause, BatteryAgeUs());
  }
  const bool storage_exclusive = MotorBoardMaintenanceRequested();
  const bool uart_paused =
      UartBoardSetMaintenance(MotorBoardUartPausesTransport());
  const bool exclusive = MotorBoardExclusive() || storage_exclusive;
  if (exclusive && !motor_pause_requested && normal_motor_sensors_ready) {
    motor_pause_requested = true;
    motor_pause_healthy = true;
    optical_valid = false;
    if (!SensorQuiesce(&sensor, now)) {
      motor_pause_healthy = false;
      MotorBoardStop();
    }
  }
  if (storage_exclusive && motor_pause_requested) {
    storage_pause_requested = true;
  }
  if (motor_pause_requested) {
    if (storage_pause_requested) {
      const bool reached = DeviceRuntimeSetMaintenancePaused(
          &devices, storage_exclusive, now_us);
      if (!storage_exclusive && reached) {
        storage_pause_requested = false;
        motor_pause_requested = motor_pause_healthy = motor_acquisition_pause =
            false;
        optical_last = now - kOpticalPeriodUs;
        OpticsDemandRebase(&demand, SensorBoardSetCount());
        NewPermit();
        BackupRebase(control_signals, step_cycles);
        battery_last = now - kBatteryPeriodUs;
        battery_valid = false;
      }
    } else if (exclusive) {
      (void)DeviceRuntimeSetImuPaused(&devices, true, now_us);
    } else if (DeviceRuntimeSetImuPaused(&devices, false, now_us)) {
      motor_pause_requested = motor_pause_healthy = motor_acquisition_pause =
          false;
      optical_last = now - kOpticalPeriodUs;
      OpticsDemandRebase(&demand, SensorBoardSetCount());
      NewPermit();
      BackupRebase(control_signals, step_cycles);
    }
  }
#ifdef HUIYA_TIMING_DETAIL
  const uint32_t optical_begin = TimingProfileBegin(4);
#endif
  if (!sensor_ready && !sensor_failed) {
    const SensorStatus status = SensorBoardPollInit(sensor_now);
    sensor_ready = status == kSensorDone;
    sensor_failed = status == kSensorError;
  }
  UpdatePermit();
  if (sensor_ready) {
#ifdef HUIYA_TIMING_PROFILE
    TimingProfileAdcStart();
    const SensorPhase old_phase = sensor.phase;
    const uint32_t old_failed = sensor.failed;
    const uint32_t old_mark = sensor.mark_us;
#endif
    if (storage_pause_requested) {
      sensor.battery_requested = false;
    }
    SensorPoll(&sensor, now);
    // The single owner of the optical period: after the poll and before any
    // request; only between sets.
    OpticsDemandTiming(
        &sensor, RunInputFastOptics(),
        (OpticsTiming){kOpticalPeriodUs, kOpticalPulseUs},
        (OpticsTiming){kFastOpticalPeriodUs, kFastOpticalPulseUs});
#ifdef HUIYA_TIMING_PROFILE
    if (sensor.failed != old_failed && gTimingProfileStatus.state == 1U) {
      gTimingAcquisition[2] = (uint32_t)old_phase;
      gTimingAcquisition[3] = now - old_mark;
      gTimingAcquisition[4] = 0U;
      ++gTimingAcquisition[old_phase == kSensorAcquiring ? 11U : 13U];
    }
#endif
    // sensorTask's own start: a UI screen's period, or a run's backup.
    const bool paced = ControlPaced();
    if (paced) {
      BackupFollow();
    }
    if (!motor_pause_requested && optical_enabled &&
        (paced ? !backup_spent && BackupUntilUs() == 0U
               : now - optical_last >= sensor.config.period_us)) {
      // The control task (higher priority) may end the run after the timing
      // decision above. Check again just before the request, with the
      // scheduler suspended so the run cannot end between the check and the
      // start: interrupts (FOC, ADC) stay enabled, unlike BASEPRI/PRIMASK, and
      // the request is a few register writes. A fast timing the run no longer
      // wants skips the request; the next pass restores 200 ms between sets.
      // Nor is a set started for a demand that ended with the run. A backup
      // is spent once tried, started or not (refusals are counted).
      const bool fast_held = sensor.config.period_us != kOpticalPeriodUs ||
                             sensor.config.pulse_max_us != kOpticalPulseUs;
      backup_spent = paced;
      vTaskSuspendAll();
      if (OpticsDemandRequestAllowed(&demand, RunInputOpticsSession(),
                                     fast_held)) {
        optical_last = now;
        (void)SensorRequest(&sensor, now);
      }
      (void)xTaskResumeAll();
    }
    const uint32_t battery_period =
        MotorBoardFastVmMonitoring() ? 5000U : kBatteryPeriodUs;
    if (!storage_pause_requested && now - battery_last >= battery_period) {
      battery_last = now;
      SensorRequestBattery(&sensor, now);
    }
    SensorPair taken;
    bool published = false;
    if (SensorTake(&sensor, &taken) &&
        OpticsDemandTakes(&demand, taken.generation)) {
      /* a run armed by controlTask since this pass read the
         demand would see an older demand's pair after its floor. The
         session is read again with the scheduler suspended (interrupts on,
         as the request above) so it cannot change before the publish. */
      vTaskSuspendAll();
      published = OpticsDemandPublishAllowed(&demand, RunInputOpticsSession());
      if (published) {
        // The set's time (the centre of its ON holds, from its start's DWT)
        // on the raw cycle clock the control step reads.
        RunInputLinePublish(taken.generation, taken.off, taken.on,
                            sensor.pair_cycles);
      }
      (void)xTaskResumeAll();
    }
    if (published) {
      last_pair = taken;
      optical_valid = true;
      if (sensor.length_cycles > led_max_length_cycles) {
        led_max_length_cycles = sensor.length_cycles;
      }
#ifdef HUIYA_TIMING_PROFILE
      if (gTimingProfileStatus.state == 1U) {
        // 0: the longest start→EOT; 1: the longest start→take (the set's
        // start is its time less the centre of the ON holds).
        const uint32_t length_us = sensor.length_cycles / cycles_per_us;
        const uint32_t start_cycles =
            sensor.pair_cycles -
            (uint32_t)kSensorBoardSetCenterNs * cycles_per_us / 1000U;
        const uint32_t take_us = (DWT->CYCCNT - start_cycles) / cycles_per_us;
        if (length_us > gTimingRuntimeMetrics[0]) {
          gTimingRuntimeMetrics[0] = length_us;
        }
        if (take_us > gTimingRuntimeMetrics[1]) {
          gTimingRuntimeMetrics[1] = take_us;
        }
      }
#endif
    }
    if (sensor.phase == kSensorFault) {
      optical_valid = false;
    }
    if (SensorTakeBattery(&sensor, &battery_code)) {
      battery_received_us = now_us;
      battery_valid = true;
    }
  }
#ifdef HUIYA_TIMING_DETAIL
  TimingProfileEnd(4, optical_begin);
#endif
  if (!motor_pause_requested || !motor_pause_healthy || !devices.imu_paused ||
      sensor.phase == kSensorFault) {
    motor_acquisition_pause = false;
  } else if (!motor_acquisition_pause && DeviceBoardImuAvailable() &&
             ((sensor.phase == kSensorIdle && SensorBoardHeld() == 0U) ||
              (sensor.phase == kSensorBattery && !sensor.stop_retried &&
               SensorBoardHeld() == kSensorHeldTaken))) {
    // A set controlTask started before the quiesce is still on the flag
    // until sensorTask releases it (LED off, SPI4 idle).: a
    // battery read on a polled set's flag also waits for that release (the
    // set's LED and SPI4 may not be stopped yet); only a battery read on its
    // own take (the last set already released) counts as paused.
    // not one taken in a fault's retry (stop_retried), before
    // a release is done.
    motor_acquisition_pause = true;
  }
  MotorBoardMaintenanceReady(
      storage_exclusive && uart_paused && storage_pause_requested &&
      devices.maintenance_paused && motor_pause_healthy && !sensor_failed &&
      sensor.phase == kSensorIdle && SensorBoardHeld() == 0U && !imu_active &&
      !oled_active && (TIM2->CR1 & TIM_CR1_CEN) == 0U &&
      (TIM15->CR1 & TIM_CR1_CEN) == 0U);
  ++service_calls;
  if (now - published_last >= kPublishPeriodUs) {
#ifdef HUIYA_TIMING_DETAIL
    const uint32_t publish_begin = TimingProfileBegin(5);
#endif
    published_last = now;
    ++gRuntimeBoardStatus.sequence;
    __DMB();
    DeviceSnapshot snapshot;
    (void)DeviceRuntimeSnapshot(&devices, &snapshot);
#ifdef HUIYA_TIMING_PROFILE
    if (gTimingProfileStatus.state == 1U) {
      gTimingAcquisition[0] = sensor.failed;
      gTimingAcquisition[1] = sensor.completed;
      gTimingAcquisition[5] = (uint32_t)devices.calibration.state;
      gTimingAcquisition[6] = (uint32_t)devices.calibration.fault;
      gTimingAcquisition[7] = devices.calibration.restarts;
      gTimingAcquisition[8] = devices.calibration.samples;
      gTimingAcquisition[9] = snapshot.imu.gyro.generation;
      gTimingAcquisition[10] = (uint32_t)snapshot.imu_fault;
      if (snapshot.imu_status == kLsm6dsv16xReady &&
          snapshot.imu.gyro.generation != 0U &&
          now_us >= snapshot.imu.gyro.received_us) {
        const uint64_t age = now_us - snapshot.imu.gyro.received_us;
        if (age <= UINT32_MAX && age > gTimingRuntimeMetrics[2]) {
          gTimingRuntimeMetrics[2] = (uint32_t)age;
        }
      }
      // The wake is event driven: its shortest delay.
      gTimingRuntimeMetrics[4] = kShortestWakeUs;
      gTimingRuntimeMetrics[5] = kOpticalPeriodUs;
      gTimingRuntimeMetrics[6] = kOpticalPulseUs;
      gTimingRuntimeMetrics[7] = sensor.skipped;
    }
#endif
    gRuntimeBoardStatus.now_us = now_us;
    gRuntimeBoardStatus.device = snapshot;
    gRuntimeBoardStatus.inputs = inputs;
    gRuntimeBoardStatus.optical = last_pair;
    gRuntimeBoardStatus.optical_enabled =
        optical_enabled && !motor_pause_requested;
    gRuntimeBoardStatus.optical_demands = demand.demands;
    gRuntimeBoardStatus.motor_acquisition_pause_requested =
        motor_pause_requested;
    gRuntimeBoardStatus.motor_acquisition_pause = motor_acquisition_pause;
    gRuntimeBoardStatus.acquisition_ready = sensor_ready && !sensor_failed &&
                                            sensor.phase != kSensorFault &&
                                            !motor_pause_requested;
    gRuntimeBoardStatus.optical_valid =
        optical_enabled && optical_valid &&
        now - last_pair.completed_us <= 2U * sensor.config.period_us;
    gRuntimeBoardStatus.battery_code = battery_code;
    gRuntimeBoardStatus.battery_valid =
        battery_valid && now_us - battery_received_us <= 300000;
    gRuntimeBoardStatus.battery_v = (float)battery_code * kBatteryVoltsPerCode;
    gRuntimeBoardStatus.battery_received_us = battery_received_us;
    gRuntimeBoardStatus.sensor_phase =
        sensor_failed ? (uint32_t)kSensorFault : (uint32_t)sensor.phase;
    gRuntimeBoardStatus.sensor_completed = sensor.completed;
    gRuntimeBoardStatus.sensor_failed = sensor.failed;
    gRuntimeBoardStatus.sensor_skipped = sensor.skipped;
    gRuntimeBoardStatus.sensor_stop_retries = sensor.stop_retries;
    // kept the layout: scan_errors is the invalid sets (cut),
    // scan_timeouts those overdue; no arm and no stop timeout remain (0).
    gRuntimeBoardStatus.sensor_scan_refused = sensor.scan_refused;
    gRuntimeBoardStatus.sensor_scan_errors = sensor.cut;
    gRuntimeBoardStatus.sensor_scan_timeouts = sensor.causes[7];
    gRuntimeBoardStatus.sensor_arm_refused = 0U;
    gRuntimeBoardStatus.sensor_battery_refused = sensor.battery_refused;
    gRuntimeBoardStatus.sensor_battery_errors = sensor.battery_errors;
    gRuntimeBoardStatus.sensor_battery_timeouts = sensor.battery_timeouts;
    gRuntimeBoardStatus.sensor_battery_dropped = sensor.battery_dropped;
    gRuntimeBoardStatus.sensor_aborted = sensor.aborted;
    gRuntimeBoardStatus.sensor_stop_errors = sensor.stop_errors;
    gRuntimeBoardStatus.sensor_stop_timeouts = 0U;
    gRuntimeBoardStatus.wake_wait_timeouts = wake_wait_timeouts;
    gRuntimeBoardStatus.service_calls = service_calls;
    gRuntimeBoardStatus.max_service_cycles = max_service_cycles;
    gRuntimeBoardStatus.long_service_count = long_service_count;
    gRuntimeBoardStatus.wake_count = wakes;
    gRuntimeBoardStatus.missed_wakes = missed_wakes;
    __DMB();
    ++gRuntimeBoardStatus.sequence;
    gRuntimeBoardLed.pairs = sensor.completed;
    gRuntimeBoardLed.last_us = sensor.length_cycles / cycles_per_us;
    gRuntimeBoardLed.max_us = led_max_length_cycles / cycles_per_us;
    gRuntimeBoardLed.mean_us =
        sensor.completed ? kSensorBoardSetLedPeriodUs : 0U;
    gRuntimeBoardLed.cut = sensor.cut;
    gRuntimeBoardLed.cap_us = sensor.config.pulse_max_us;
    gRuntimeBoardLed.on_settle_us = kSensorOnSettleUs;
    gRuntimeBoardLed.frame_ns = kSensorBoardFrameSck * kSensorBoardSckNs;
#if HUIYA_TRACE_ENABLED
    const uint32_t trace_now_ms = HAL_GetTick();
    const uint64_t trace_now_us = NowUs();
    const bool trace_have_gyro = snapshot.imu.gyro.generation != 0U &&
                                 trace_now_us >= snapshot.imu.gyro.received_us;
    const uint64_t trace_gyro_age =
        trace_have_gyro ? trace_now_us - snapshot.imu.gyro.received_us : 0;
    const bool trace_have_optical = last_pair.generation != 0U;
    const TraceBoardAcquisition trace_input = {
        .now_ms = trace_now_ms,
        .generation = gRuntimeBoardStatus.sequence,
        .gyro_age_us =
            trace_gyro_age > UINT32_MAX ? UINT32_MAX : (uint32_t)trace_gyro_age,
        .optical_age_us = trace_have_optical
                              ? (uint32_t)trace_now_us - last_pair.completed_us
                              : 0,
        .sensor_failed = sensor.failed,
        .sensor_skipped = sensor.skipped,
        .gyro_rad_s = snapshot.corrected_gyro_rad_s[2],
        .have_gyro = trace_have_gyro,
        .gyro_valid = trace_have_gyro && snapshot.corrected_valid,
        .have_optical = trace_have_optical,
        .optical_valid = gRuntimeBoardStatus.optical_valid,
        .optical_enabled = gRuntimeBoardStatus.optical_enabled,
        .acquisition_ready = gRuntimeBoardStatus.acquisition_ready};
    TRACE_BOARD_ACQUISITION(&trace_input);
#endif
#ifdef HUIYA_TIMING_DETAIL
    TimingProfileEnd(5, publish_begin);
#endif
  }
  TRACE_BOARD_ACQUISITION_POLL();
  {
    // One coherent IMU sample per gyro generation for a run's 1 ms control
    // step, with the accelerometer's latest values and each sample's own
    // receipt on the raw cycle clock.
    static uint32_t imu_generation;
    static bool imu_ready, imu_no_sample;
    const DeviceSnapshot* imu_device = &devices.snapshot;
    // The device view expires at 2 ms for calibration/display. Runs use
    // their own receipt ages (tuning 5 ms, first run 2 ms), so that flag must
    // neither revoke permission nor republish an old receipt as a new one.
    const bool ready = imu_device->imu_status == kLsm6dsv16xReady &&
                       imu_device->imu_fault == kLsm6dsv16xNoFault &&
                       imu_device->calibration == kGyroCalReady;
    if (imu_device->imu.gyro.generation != imu_generation ||
        ready != imu_ready || imu_device->imu_no_sample_only != imu_no_sample) {
      imu_generation = imu_device->imu.gyro.generation;
      imu_ready = ready;
      imu_no_sample = imu_device->imu_no_sample_only;
      RunInputImu sample;
      RunInputImuPrepare(imu_device, &devices.calibration, step_cycles, now_us,
                         cycles_per_us, &sample);
      sample.stamp_cycles = DWT->CYCCNT;
      RunInputImuPublish(&sample);
    }
    // Every service, not only on a new sample, so a gap still open is seen;
    // a separate seqlock, so it never refreshes the sample above.
    const RunInputImuCounters counters = {
        .floating_reads = devices.imu.floating_reads,
        .dropped_reads = devices.imu.dropped_reads,
        .imu_restarts = imu_device->imu_restarts,
        .wake_wait_timeouts = wake_wait_timeouts};
    RunInputImuStatsUpdate(imu_device->imu.gyro.generation,
                           imu_device->imu.gyro.received_us, now_us,
                           step_cycles, cycles_per_us, &counters);
  }
  ScheduleWake(NextWakeUs());
  const uint32_t cost = DWT->CYCCNT - started;
  const bool long_service = cost > cycles_per_us * kServicePeriodUs;
  if (cost > max_service_cycles) {
    max_service_cycles = cost;
  }
  if (long_service) {
    ++long_service_count;
  }
  LoadBoardSensorService(cost, long_service, missed_now);
}

void RuntimeBoardStartWake(void) {
  RCC->APB1LENR |= RCC_APB1LENR_TIM7EN;
  (void)RCC->APB1LENR;
  TIM7->CR1 = 0;
  TIM7->DIER = 0;
  TIM7->PSC = SystemCoreClock / 1000000U - 1U;
  TIM7->ARR = kServicePeriodUs - 1U;
  TIM7->CNT = 0;
  TIM7->EGR = TIM_EGR_UG;
  TIM7->SR = 0;
  DBGMCU->APB1LFZ1 &= ~DBGMCU_APB1LFZ1_DBG_TIM7;
  NVIC_SetPriority(TIM7_IRQn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 6, 0));
  NVIC_ClearPendingIRQ(TIM7_IRQn);
  NVIC_EnableIRQ(TIM7_IRQn);
  // The IMU transfer's end wakes the same service. SPI3 is priority 7 as the
  // design table says; the read timer shares it, because both
  // write the published frame and must not preempt each other. The line is
  // unmasked per transfer in ImuSubmit.
  NVIC_SetPriority(SPI3_IRQn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 7, 0));
  // The IMU read timer, unmasked when the stream starts.
  NVIC_SetPriority(TIM8_BRK_TIM12_IRQn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 7, 0));
  /* The optical set: the ON marker one-shot TIM5
     at 5, above the SPI4 EOT at 6 (it wakes the service, as TIM7 does).
     sensor_board.c unmasks both lines per set. */
  NVIC_SetPriority(TIM5_IRQn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 5, 0));
  NVIC_SetPriority(SPI4_IRQn,
                   NVIC_EncodePriority(NVIC_GetPriorityGrouping(), 6, 0));
  TIM7->DIER = TIM_DIER_UIE;
  TIM7->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
}
