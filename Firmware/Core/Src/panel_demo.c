#include "panel_demo.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#include "diag_board.h"
#include "gyro_cal.h"
#include "lsm6dsv16x_protocol.h"
#include "main.h"
#include "panel_attitude.h"
#include "panel_view.h"

// MCOT096016AY-WI at I2C address 0x3c (0x3d as fallback).
// The drawing (supervisor-checked) maps SEG127..32 left-to-right; with the
// A1 segment remap in the maker's init sequence below, RAM columns 0..95 map
// exactly onto the visible segments, so the visible column window starts at
// 0. C8 makes COM15 (RAM page 0, bit 0) the top row.
enum { kOledColumnStart = 0, kOledColumnEnd = 95 };

// LSM6DSV16X 120 Hz, +-4 g (0.122 mg/LSB), +-2000 dps (70 mdps/LSB), BDU and
// IF_INC on: the same register sequence the diag imu_data test validated.
enum {
  kImuCtrl1 = 0x10,
  kImuCtrl2 = 0x11,
  kImuCtrl3 = 0x12,
  kImuCtrl6 = 0x15,
  kImuCtrl8 = 0x17,
  kImuSetupWrites = 5,
  kImuFrameMax = 13
};
static const uint8_t kImuSetup[kImuSetupWrites][2] = {{kImuCtrl3, 0x44},
                                                      {kImuCtrl6, 0x04},
                                                      {kImuCtrl8, 0x01},
                                                      {kImuCtrl1, 0x06},
                                                      {kImuCtrl2, 0x06}};
static const uint8_t kOledAddresses[] = {0x3c, 0x3d};
// Maker init sequence with the 96-column/2-page addressing window from
// kOledColumnStart; display stays off until the final 0xaf transfer.
static const uint8_t kOledSetup[] = {
    0x00,           0xae, 0xd5, 0x80, 0xa8, 0x0f, 0xd3, 0x00, 0x40,
    0x8d,           0x14, 0xa1, 0xc8, 0xda, 0x02, 0x81, 0xaf, 0xd9,
    0xf1,           0xdb, 0x20, 0xa4, 0xa6, 0x20, 0x00, 0x21, kOledColumnStart,
    kOledColumnEnd, 0x22, 0x00, 0x01};
static const uint8_t kOledDisplayOn[] = {0x00, 0xaf};

static const uint32_t kOledResetMs = 2;
static const uint32_t kSamplePeriodMs = 10;    // ~100 Hz acquisition
static const uint32_t kDisplayPeriodMs = 200;  // ~5 Hz OLED refresh
static const uint32_t kPagePeriodMs = 2000;    // rotate the three pages
static const uint32_t kTelemetryPeriodMs = 500;
static const uint32_t kBuzzerHz = 4000;
static const uint64_t kMaxSampleGapUs = 50000;  // attitude dt rejection
// Robot 1 kHz defaults adapted to this ~100 Hz sample: 80 samples over the
// 0.8 s collect window, 30 ms accepted spacing.
static const GyroCalConfig kPanelCalConfig = {.settle_us = 200000,
                                              .collect_us = 800000,
                                              .timeout_us = 5000000,
                                              .max_gap_us = 30000,
                                              .min_samples = 80,
                                              .max_wheel_speed_m_s = 0.005f,
                                              .gravity_m_s2 = 9.80665f,
                                              .accel_tolerance_m_s2 = 0.3f,
                                              .max_rate_rad_s = 0.2f,
                                              .max_stddev_rad_s = 0.02f,
                                              .max_bias_rad_s = 0.1f};
static const float kGyroMdpsPerLsb = 70.0f;
static const float kAccelGPerLsb = 0.000122f;
static const float kGravityM_s2 = 9.80665f;
static const float kDegToRad = 0.017453292519943295f;

typedef enum {
  kPanelStOledReset,    // RES# held by DiagBoardSafe
  kPanelStOledRelease,  // RES# released, settling
  kPanelStOledProbe,    // trying 0x3c then 0x3d
  kPanelStOledInit,     // setup bytes, then display on
  kPanelStImuWho,       // WHO_AM_I check
  kPanelStImuConfig,    // setup writes + CTRL1..8 readback
  kPanelStCalibrate,    // stationary gyro zero calibration
  kPanelStRun,          // live display and telemetry
  kPanelStError         // latched failure
} PanelSt;

static PanelSt state;
static uint32_t state_ms;
static bool imu_active;
static uint8_t imu_rx[kImuFrameMax];
static size_t imu_size;
static uint8_t imu_step;    // config sub-step within the state
static uint8_t imu_status;  // latest STATUS_REG read
static uint64_t last_sample_us;
static uint8_t oled_index;  // probe index into kOledAddresses
static uint8_t oled_phase;  // init: 0 setup, 1 display-on
static struct {
  bool ok;
  uint8_t address;
  bool busy;
  uint8_t phase;  // frame writer: 0 window, 1..7 data chunks
  uint32_t last_ms;
  uint8_t frame[192];
} display;
static struct {
  uint32_t next_ms;   // next scheduled sample
  bool status_phase;  // true while the status transfer owns the cycle
  uint32_t generation;
} sampling;
static GyroCal cal;
static PanelAttitude attitude;
static PanelButton button;
static bool buzzer_on;
static bool attitude_valid;
static float accel_g[3];
static float gyro_dps[3];
static uint32_t page;
static uint32_t page_ms;
static uint32_t telemetry_ms;
static char telemetry[208];
static size_t telemetry_size;
static size_t telemetry_sent;
static uint32_t samples;
static uint32_t imu_errors;
static uint8_t error_code;
static uint32_t cycles_per_us = 1;
static bool have_cycles;
static uint32_t last_cycles;
static uint64_t total_cycles;

volatile PanelDemoStatus gPanelDemoStatus;

// 64-bit extension of the DWT cycle counter DiagBoardInit enabled. The
// superloop calls this far more often than the ~15 s 32-bit wrap at 280 MHz.
static uint64_t NowUs(void) {
  const uint32_t now = DWT->CYCCNT;
  if (have_cycles) {
    total_cycles += now - last_cycles;
  }
  last_cycles = now;
  have_cycles = true;
  return total_cycles / cycles_per_us;
}

static void Enter(PanelSt next, uint32_t now_ms) {
  state = next;
  state_ms = now_ms;
}

static void Fail(uint8_t code) {
  error_code = code;
  if (code == kPanelErrorOutputs) {
    DiagBoardSafe();
    display.ok = false;
    buzzer_on = false;
    display.phase = 0;
    display.busy = false;
  }
  DiagBoardSetLeds(7);

  imu_active = false;
  attitude_valid = false;
  PanelAttitudeReset(&attitude);
  Enter(kPanelStError, (uint32_t)0);
}

// Latching hardware-consistency gate: only the OLED reset release and the
// SW-gated buzzer may appear as powered outputs in this sample.
static void CheckOutputs(void) {
  DiagBoardInfo info = {0};
  DiagBoardReadInfo(&info);
  const uint32_t allowed = kDiagOutputDisplay | kDiagOutputBuzzer;
  if ((info.outputs & ~allowed) != 0U) {
    DiagBoardSafe();
    display.ok = false;
    display.busy = false;
    buzzer_on = false;
    Fail(state == kPanelStError ? error_code : kPanelErrorOutputs);
  }
}

static bool ImuStart(uint32_t now_ms, const uint8_t* tx, size_t size) {
  imu_size = size;
  imu_active = DiagBoardImuStart(now_ms, tx, size);
  return imu_active;
}

static DiagBoardStatus ImuPoll(uint32_t now_ms) {
  const DiagBoardStatus status = DiagBoardImuPoll(now_ms, imu_rx, imu_size);
  if (status != kDiagBoardBusy) {
    imu_active = false;
  }
  return status;
}

static void ServiceButton(uint32_t now_ms) {
  DiagBoardInputs inputs = {0};
  DiagBoardReadInputs(&inputs);
  // SW1 is active low.
  const bool pressed = PanelButtonStep(&button, !inputs.button_high, now_ms);
  if (pressed != buzzer_on) {
    if (DiagBoardSetOutput(kDiagSetBuzzerHz, pressed ? kBuzzerHz : 0U)) {
      buzzer_on = pressed;
    }
  }
}

static void BuildView(PanelViewData* view) {
  const PanelAttitudeOutput out = PanelAttitudeSnapshot(&attitude);
  view->mode = state == kPanelStRun ? kPanelViewRunning : kPanelViewCalibrating;
  view->page = (uint8_t)page;
  view->error = error_code;
  for (size_t i = 0; i < 3U; ++i) {
    view->accel_g[i] = accel_g[i];
    view->gyro_dps[i] = gyro_dps[i];
  }
  view->roll_deg = out.roll_deg;
  view->pitch_deg = out.pitch_deg;
  view->yaw_deg = out.yaw_deg;
  view->attitude_valid = state == kPanelStRun && out.valid;
  if (state == kPanelStError) {
    view->mode = kPanelViewError;
  }
}

static void DisplayStart(uint32_t now_ms, const uint8_t* data, size_t size) {
  if (!DiagBoardI2cStart(now_ms, display.address, data, size)) {
    display.ok = false;
    return;
  }
  display.busy = true;
}

static void DisplayFrameStart(uint32_t now_ms) {
  uint8_t window[7] = {0x00, 0x21, kOledColumnStart, kOledColumnEnd, 0x22,
                       0x00, 0x01};
  display.phase = 0;
  DisplayStart(now_ms, window, sizeof(window));
}

// Refresh only the 96x16 window (192 bytes + prefixes), never the full
// 1 KiB RAM. The whole frame is rendered into display.frame first, so the
// chunked transfer below always streams one coherent snapshot.
static void DisplayPoll(uint32_t now_ms) {
  if (!display.ok || display.busy) {
    return;
  }
  if (display.phase != 0U) {  // writer idle between retries: restart
    DisplayFrameStart(now_ms);
    return;
  }
  if ((uint32_t)(now_ms - display.last_ms) < kDisplayPeriodMs) {
    return;
  }
  PanelViewData view = {0};
  BuildView(&view);
  char rows[2][kPanelRowBytes];
  PanelViewText(&view, rows);
  const char* const row_pointers[2] = {rows[0], rows[1]};
  if (!PanelViewRender(row_pointers, display.frame, sizeof(display.frame))) {
    display.ok = false;
    return;
  }
  DisplayFrameStart(now_ms);
}

static void DisplayTransferPoll(uint32_t now_ms) {
  const DiagBoardStatus status = DiagBoardI2cPoll(now_ms);
  if (status == kDiagBoardBusy) {
    return;
  }
  display.busy = false;

  if (status != kDiagBoardDone) {
    display.ok = false;
    return;
  }
  if (display.phase < 7U) {
    ++display.phase;
  } else {
    display.phase = 0;
    display.last_ms = now_ms;
    return;
  }
  uint8_t data[1 + 31] = {0x40};
  const size_t offset = ((size_t)display.phase - 1U) * 31U;
  size_t chunk = sizeof(display.frame) - offset;
  if (chunk > 31U) {
    chunk = 31U;
  }
  memcpy(&data[1], &display.frame[offset], chunk);
  DisplayStart(now_ms, data, 1U + chunk);
}

// State-machine stepping for the OLED bring-up phases (probe/init only).
static void OledPoll(uint32_t now_ms) {
  const DiagBoardStatus status = DiagBoardI2cPoll(now_ms);
  if (status == kDiagBoardBusy) {
    return;
  }

  display.busy = false;
  if (state == kPanelStOledProbe) {
    if (status == kDiagBoardNack) {
      if (++oled_index < sizeof(kOledAddresses)) {
        display.address = kOledAddresses[oled_index];
        DisplayStart(now_ms, NULL, 0);  // probe the next address
        return;
      }
      display.ok = false;  // no OLED: LEDs, IMU and UART still work
    } else if (status != kDiagBoardDone) {
      display.ok = false;
    }
    if (!display.ok) {
      Enter(kPanelStImuWho, now_ms);
      return;
    }
    oled_phase = 0;
    DisplayStart(now_ms, kOledSetup, sizeof(kOledSetup));
    Enter(kPanelStOledInit, now_ms);
    return;
  }
  // kPanelStOledInit
  if (status != kDiagBoardDone) {
    display.ok = false;
    Enter(kPanelStImuWho, now_ms);
    return;
  }
  if (oled_phase == 0U) {
    oled_phase = 1;
    DisplayStart(now_ms, kOledDisplayOn, sizeof(kOledDisplayOn));
    return;
  }
  display.phase = 0;
  display.last_ms = now_ms;
  display.ok = true;
  Enter(kPanelStImuWho, now_ms);
}

static void ConsumeSample(const ImuRawSample* raw, uint64_t captured_us) {
  float gyro_rad_s[3];
  float accel_m_s2[3];
  for (size_t i = 0; i < 3U; ++i) {
    const float dps = (float)raw->gyro[i] * kGyroMdpsPerLsb / 1000.0f;
    gyro_rad_s[i] = dps * kDegToRad;
    accel_g[i] = (float)raw->accel[i] * kAccelGPerLsb;
    accel_m_s2[i] = accel_g[i] * kGravityM_s2;
  }
  last_sample_us = captured_us;
  ++samples;
  ++sampling.generation;
  const GyroCalInput input = {
      .gyro_rad_s = {gyro_rad_s[0], gyro_rad_s[1], gyro_rad_s[2]},
      .accel_m_s2 = {accel_m_s2[0], accel_m_s2[1], accel_m_s2[2]},
      .left_speed_m_s = 0,
      .right_speed_m_s = 0,
      .captured_us = captured_us,
      .generation = sampling.generation,
      .valid = true,
      .drive_disabled = true};
  if (state == kPanelStCalibrate) {
    const GyroCalState cal_state = GyroCalStep(&cal, &input, captured_us);
    if (cal_state == kGyroCalFailed) {
      Fail(kPanelErrorCalibration);
      return;
    }
    if (cal_state == kGyroCalReady) {
      PanelAttitudeReset(&attitude);
      attitude_valid = false;
      page = kPanelPageAccel;
      page_ms = (uint32_t)(captured_us / 1000U);
      Enter(kPanelStRun, (uint32_t)(captured_us / 1000U));
    }
    return;
  }
  float corrected[3];
  if (!GyroCalCorrect(&cal, gyro_rad_s, corrected)) {
    Fail(kPanelErrorCalibration);
    return;
  }
  for (size_t i = 0; i < 3U; ++i) {
    gyro_dps[i] = corrected[i] / kDegToRad;
  }
  const PanelAttitudeInput attitude_input = {
      .accel_g = {accel_g[0], accel_g[1], accel_g[2]},
      .gyro_dps = {gyro_dps[0], gyro_dps[1], gyro_dps[2]},
      .captured_us = captured_us,
      .valid = true};
  PanelAttitudeUpdate(&attitude, &attitude_input, kMaxSampleGapUs);
  attitude_valid = PanelAttitudeSnapshot(&attitude).valid;
}

// One acquisition cycle: read STATUS_REG, then the 12 data bytes when any
// sensor reports fresh data. Returns while transfers are still in flight.
static void SamplePoll(uint32_t now_ms) {
  if (imu_active) {
    const DiagBoardStatus status = ImuPoll(now_ms);
    if (status == kDiagBoardBusy) {
      return;
    }
    if (status == kDiagBoardTimeout) {
      ++imu_errors;
      Fail(kPanelErrorImuTimeout);
      return;
    }
    if (status != kDiagBoardDone) {
      ++imu_errors;
      Fail(kPanelErrorImuTransfer);
      return;
    }
    if (sampling.status_phase) {
      imu_status = imu_rx[1];
      sampling.status_phase = false;
      if ((imu_status & (uint8_t)kImuReadyAll) != (uint8_t)kImuReadyAll) {
        return;  // nothing new yet; the next 10 ms tick retries
      }
      uint8_t tx[kImuFrameMax] = {0};
      if (!Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xGyroReg,
                              (size_t)kLsm6dsv16xFrameSize - 1U, tx,
                              (size_t)kLsm6dsv16xFrameSize)) {
        Fail(kPanelErrorImuData);
        return;
      }
      if (ImuStart(now_ms, tx, (size_t)kLsm6dsv16xFrameSize)) {
        return;
      }
      ++imu_errors;
      Fail(kPanelErrorImuTransfer);
      return;
    }
    ImuRawSample sample = {0};
    if (!Lsm6dsv16xDecodeSample(imu_status, imu_rx, imu_size, &sample) ||
        sample.ready != (uint8_t)kImuReadyAll) {
      Fail(kPanelErrorImuData);
      return;
    }
    ConsumeSample(&sample, NowUs());
    return;
  }
  if ((int32_t)(now_ms - sampling.next_ms) < 0) {
    return;
  }
  sampling.next_ms = now_ms + kSamplePeriodMs;
  sampling.status_phase = true;
  uint8_t tx[2] = {0};
  if (!Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xStatusReg, 1, tx, sizeof(tx)) ||
      !ImuStart(now_ms, tx, sizeof(tx))) {
    ++imu_errors;
    Fail(kPanelErrorImuTransfer);
  }
}

static void ImuSequencePoll(uint32_t now_ms) {
  if (imu_active) {
    const DiagBoardStatus status = ImuPoll(now_ms);
    if (status == kDiagBoardBusy) {
      return;
    }
    if (status == kDiagBoardTimeout) {
      Fail(kPanelErrorImuTimeout);
      return;
    }
    if (status != kDiagBoardDone) {
      Fail(kPanelErrorImuTransfer);
      return;
    }
    if (state == kPanelStImuWho) {
      if (imu_rx[1] != (uint8_t)kLsm6dsv16xWhoAmIValue) {
        Fail(kPanelErrorImuId);
        return;
      }
      imu_step = 0;
      Enter(kPanelStImuConfig, now_ms);
      return;
    }
    // kPanelStImuConfig: writes 0..4, then the CTRL1..8 readback burst.
    if (imu_step < kImuSetupWrites) {
      ++imu_step;
      return;
    }
    // rx[1 + n] holds register 0x10 + n.
    const uint8_t* const ctrl = &imu_rx[1];
    if (ctrl[0] != 0x06U || ctrl[1] != 0x06U || (ctrl[2] & 0x44U) != 0x44U ||
        (ctrl[5] & 0x0fU) != 0x04U || (ctrl[7] & 0x03U) != 0x01U) {
      Fail(kPanelErrorImuConfig);
      return;
    }
    if (!GyroCalInit(&cal, &kPanelCalConfig) || !GyroCalStart(&cal, NowUs())) {
      Fail(kPanelErrorCalibration);
      return;
    }
    last_sample_us = NowUs();
    sampling.next_ms = now_ms;
    Enter(kPanelStCalibrate, now_ms);
    return;
  }
  uint8_t tx[kImuFrameMax] = {0};
  size_t size = 2;
  if (state == kPanelStImuWho) {
    if (!Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xWhoAmIReg, 1, tx, size)) {
      Fail(kPanelErrorImuData);
      return;
    }
  } else if (imu_step < kImuSetupWrites) {
    tx[0] = kImuSetup[imu_step][0] | 0x00U;  // write: bit 7 clear
    tx[1] = kImuSetup[imu_step][1];
  } else {
    size = 9;
    if (!Lsm6dsv16xMakeRead(kImuCtrl1, 8, tx, size)) {
      Fail(kPanelErrorImuData);
      return;
    }
  }
  if (!ImuStart(now_ms, tx, size)) {
    Fail(kPanelErrorImuTransfer);
  }
}

static void Put(char* line, size_t* position, const char* text) {
  while (*text != 0 && *position + 1U < sizeof(telemetry)) {
    line[(*position)++] = *text++;
  }
}

static void PutFixed(char* line, size_t* position, float value,
                     uint8_t decimals, float limit) {
  char sign = '+';
  if (!isfinite(value)) {
    Put(line, position, "INVALID");
    return;
  }
  if (value < 0.0f) {
    sign = '-';
    value = -value;
  }
  if (value > limit) {
    value = limit;
  }
  float power = 1;
  for (uint8_t i = 0; i < decimals; ++i) {
    power *= 10;
  }
  uint32_t digits = (uint32_t)(value * power + 0.5f);
  char scratch[8];
  size_t count = 0;
  for (uint8_t i = 0; i < decimals; ++i) {
    scratch[count++] = (char)('0' + digits % 10U);
    digits /= 10U;
  }
  if (decimals > 0U) {
    scratch[count++] = '.';
  }
  do {
    scratch[count++] = (char)('0' + digits % 10U);
    digits /= 10U;
  } while (digits != 0U && count < sizeof(scratch));
  char prefix[2] = {sign, 0};
  Put(line, position, prefix);
  while (count > 0U) {
    const char digit[2] = {scratch[--count], 0};
    Put(line, position, digit);
  }
}

static void TelemetryPublish(uint32_t now_ms) {
  if (telemetry_size > 0U ||
      (uint32_t)(now_ms - telemetry_ms) < kTelemetryPeriodMs) {
    return;
  }
  telemetry_ms = now_ms;
  size_t position = 0;
  Put(telemetry, &position, "PANEL st=");
  const char digits[4][2] = {"0", "1", "2", "3"};
  Put(telemetry, &position,
      state == kPanelStRun         ? digits[2]
      : state == kPanelStCalibrate ? digits[1]
      : state == kPanelStError     ? digits[3]
                                   : digits[0]);
  Put(telemetry, &position, " pg=");
  Put(telemetry, &position, digits[page % 3U]);
  Put(telemetry, &position, " sw=");
  Put(telemetry, &position, button.stable ? "1" : "0");
  Put(telemetry, &position, " ax=");
  PutFixed(telemetry, &position, accel_g[0], 2, 9.99f);
  Put(telemetry, &position, " ay=");
  PutFixed(telemetry, &position, accel_g[1], 2, 9.99f);
  Put(telemetry, &position, " az=");
  PutFixed(telemetry, &position, accel_g[2], 2, 9.99f);
  Put(telemetry, &position, " gx=");
  PutFixed(telemetry, &position, gyro_dps[0], 0, 9999.0f);
  Put(telemetry, &position, " gy=");
  PutFixed(telemetry, &position, gyro_dps[1], 0, 9999.0f);
  Put(telemetry, &position, " gz=");
  PutFixed(telemetry, &position, gyro_dps[2], 0, 9999.0f);
  const PanelAttitudeOutput out = PanelAttitudeSnapshot(&attitude);
  Put(telemetry, &position, " r=");
  PutFixed(telemetry, &position, attitude_valid ? out.roll_deg : NAN, 1,
           999.9f);
  Put(telemetry, &position, " p=");
  PutFixed(telemetry, &position, attitude_valid ? out.pitch_deg : NAN, 1,
           999.9f);
  Put(telemetry, &position, " y=");
  PutFixed(telemetry, &position, attitude_valid ? out.yaw_deg : NAN, 1, 999.9f);
  Put(telemetry, &position, " valid=");
  Put(telemetry, &position, attitude_valid ? "1" : "0");
  Put(telemetry, &position, " oled=");
  Put(telemetry, &position, display.ok ? "1" : "0");
  Put(telemetry, &position, " err=");
  PutFixed(telemetry, &position, (float)error_code, 0, 8.0f);
  Put(telemetry, &position, "\n");
  telemetry_size = position;
  telemetry_sent = 0;
}

static void TelemetryDrain(void) {
  if (telemetry_size == 0U) {
    return;
  }
  const size_t written =
      DiagBoardWriteUart((const uint8_t*)&telemetry[telemetry_sent],
                         telemetry_size - telemetry_sent);
  telemetry_sent += written;
  if (telemetry_sent >= telemetry_size) {
    telemetry_size = 0;
  }
}

static void PublishStatus(void) {
  const PanelAttitudeOutput out = PanelAttitudeSnapshot(&attitude);
  ++gPanelDemoStatus.sequence;
  gPanelDemoStatus.state = state == kPanelStRun         ? kPanelDemoRunning
                           : state == kPanelStCalibrate ? kPanelDemoCalibrating
                           : state == kPanelStError     ? kPanelDemoError
                                                        : kPanelDemoInit;
  gPanelDemoStatus.page = page;
  gPanelDemoStatus.button = button.stable ? 1U : 0U;
  gPanelDemoStatus.samples = samples;
  gPanelDemoStatus.imu_errors = imu_errors;
  gPanelDemoStatus.error_code = error_code;
  gPanelDemoStatus.attitude_valid = attitude_valid ? 1U : 0U;
  gPanelDemoStatus.display_ok = display.ok ? 1U : 0U;
  for (size_t i = 0; i < 3U; ++i) {
    gPanelDemoStatus.accel_g[i] = accel_g[i];
    gPanelDemoStatus.gyro_dps[i] = gyro_dps[i];
  }
  gPanelDemoStatus.roll_deg = attitude_valid ? out.roll_deg : NAN;
  gPanelDemoStatus.pitch_deg = attitude_valid ? out.pitch_deg : NAN;
  gPanelDemoStatus.yaw_deg = attitude_valid ? out.yaw_deg : NAN;
  ++gPanelDemoStatus.sequence;
}

void PanelDemoInit(uint32_t now_ms) {
  DiagBoardInit();
  memset((void*)&gPanelDemoStatus, 0, sizeof(gPanelDemoStatus));
  cycles_per_us = SystemCoreClock / 1000000U;
  if (cycles_per_us == 0U) {
    cycles_per_us = 1U;
  }
  have_cycles = false;
  total_cycles = 0;
  memset(&display, 0, sizeof(display));
  memset(&sampling, 0, sizeof(sampling));
  telemetry[0] = 0;
  telemetry_size = 0;
  buzzer_on = false;
  attitude_valid = false;
  last_sample_us = 0;
  samples = 0;
  imu_errors = 0;
  error_code = 0;
  page = kPanelPageAccel;
  page_ms = now_ms;
  telemetry_ms = now_ms;
  PanelAttitudeReset(&attitude);
  button = (PanelButton){0};
  imu_active = false;

  imu_step = 0;
  oled_index = 0;
  oled_phase = 0;
  // All three indicators on for the whole session, IMU failure included.
  DiagBoardSetLeds(7);
  state = kPanelStOledReset;
  state_ms = now_ms;
}

void PanelDemoPoll(uint32_t now_ms) {
  const uint64_t now_us = NowUs();
  ServiceButton(now_ms);
  if ((state == kPanelStRun || state == kPanelStCalibrate) &&
      now_us - last_sample_us > 100000U) {
    ++imu_errors;
    Fail(kPanelErrorImuTimeout);
  }
  // Drain and ignore received bytes: this sample takes no UART commands, so
  // no command can energize an output. Draining also services line errors.
  uint8_t scratch[16];
  (void)DiagBoardReadUart(scratch, sizeof(scratch));
  CheckOutputs();
  switch (state) {
    case kPanelStOledReset:
      if ((uint32_t)(now_ms - state_ms) >= kOledResetMs) {
        (void)DiagBoardSetOutput(kDiagSetDisplayReset, 1);
        Enter(kPanelStOledRelease, now_ms);
      }
      break;
    case kPanelStOledRelease:
      if ((uint32_t)(now_ms - state_ms) >= kOledResetMs) {
        oled_index = 0;
        display.ok = true;
        display.address = kOledAddresses[0];
        DisplayStart(now_ms, NULL, 0);

        Enter(kPanelStOledProbe, now_ms);
      }
      break;
    case kPanelStOledProbe:
    case kPanelStOledInit:
      OledPoll(now_ms);
      break;
    case kPanelStImuWho:
    case kPanelStImuConfig:
      ImuSequencePoll(now_ms);
      break;
    case kPanelStCalibrate:
    case kPanelStRun:
      SamplePoll(now_ms);
      break;
    case kPanelStError:
      break;
    default:
      Fail(kPanelErrorOutputs);
      break;
  }
  if (state == kPanelStRun && (uint32_t)(now_ms - page_ms) >= kPagePeriodMs) {
    page_ms = now_ms;
    page = (page + 1U) % kPanelPageCount;
  }
  if (state == kPanelStOledProbe || state == kPanelStOledInit) {
    // OledPoll exclusively owns these transactions.
  } else if (display.busy) {
    DisplayTransferPoll(now_ms);
  } else {
    DisplayPoll(now_ms);
  }
  TelemetryPublish(now_ms);
  TelemetryDrain();
  PublishStatus();
}

_Noreturn void PanelDemoRun(void) {
  PanelDemoInit(HAL_GetTick());
  for (;;) {
    PanelDemoPoll(HAL_GetTick());
  }
}
