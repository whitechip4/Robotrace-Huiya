#include "diag.h"

#include <math.h>
#include <string.h>

#include "drv8316_protocol.h"
#include "fault.h"
#include "lsm6dsv16x_protocol.h"

typedef enum {
  kTestNone,
  kTestBoard,
  kTestGpio,
  kTestLed,
  kTestEncoder,
  kTestImu,
  kTestLine,
  kTestCurrent,
  kTestMotorLeft,
  kTestMotorRight,
  kTestSuction,
  kTestFlash,
  kTestUart,
  kTestTiming,
  kTestOled,
  kTestDriver,
  kTestPower,
  kTestImuData,
  kTestBuzzer,
  kTestExternalPower,
  kTestOutputLeftU,
  kTestOutputLeftV,
  kTestOutputLeftW,
  kTestOutputRightU,
  kTestOutputRightV,
  kTestOutputRightW,
  kTestLineSettle,
  kTestRightSensors,
  kTestMotorZeroRight,
  kTestMotorProbeRight,
  kTestMotorSpinRight,
  kTestLeftSensors,
  kTestMotorZeroLeft,
  kTestMotorProbeLeft,
  kTestMotorSpinLeft,
  kTestOptics,
  kTestOpticsLoad,
  kTestOpticsWave
} TestId;
typedef struct {
  const char* name;
  const char* kind;
  bool available;
  uint32_t outputs;  // outputs the test may turn on; any other one fails it
} TestCase;
static const TestCase kCases[] = {
    {"none", "blocked", false, 0},
    {"board", "automatic", true, 0},
    {"gpio", "manual", true, 0},
    {"led", "manual", true, 0},
    {"encoder", "manual", true, 0},
    {"imu", "automatic", true, 0},
    {"line", "manual", true, kDiagOutputSensorLeds},
    {"current", "manual", true, kDiagOutputDriverAwake},
    {"motor_left", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"motor_right", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"suction", "manual", true, kDiagOutputSuction},
    {"flash", "automatic", true, 0},
    {"uart", "manual", true, 0},
    {"timing", "manual", true, 0},
    {"oled", "manual", true, kDiagOutputDisplay},
    {"drv", "automatic", true, kDiagOutputDriverAwake},
    {"power", "automatic", true, 0},
    {"imu_data", "manual", true, 0},
    {"buzzer", "manual", true, kDiagOutputBuzzer},
    {"ext_power", "manual", true, kDiagOutputExternalPower},
    {"output_left_u", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"output_left_v", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"output_left_w", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"output_right_u", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"output_right_v", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"output_right_w", "manual", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"line_settle", "manual", true, kDiagOutputSensorLeds},
    {"right_sensors", "manual", true, 0},
    {"motor_zero_right", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"motor_probe_right", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight},
    {"motor_spin_right", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorRight |
         kDiagOutputBuzzer},
    {"left_sensors", "manual", true, 0},
    {"motor_zero_left", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"motor_probe_left", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft},
    {"motor_spin_left", "automatic", true,
     kDiagOutputDriverAwake | kDiagOutputDriverEnabled | kDiagOutputMotorLeft |
         kDiagOutputBuzzer},
    {"optics", "manual", true, kDiagOutputSensorLeds},
    {"optics_load", "manual", true, kDiagOutputSensorLeds},
    {"optics_wave", "manual", true, kDiagOutputSensorLeds}};
static const uint32_t kDefaultDurationMs = 10000;
static const uint32_t kMinDurationMs = 100;
static const uint32_t kMaxDurationMs = 30000;
static const uint32_t kSuctionMaxDurationMs = 3000;
// Fixed bring-up duty; the board backend accepts only 0 (off) or this value.
static const uint32_t kSuctionDutyPercent = 2;
static const uint32_t kSamplePeriodMs = 100;
static const uint32_t kLedPeriodMs = 250;
static const uint32_t kExpectedCoreHz = 280000000;
static const uint32_t kExpectedFlashKib = 2048;
// DRV8316C tWAKE and tREADY are 1 ms; three ticks guarantee more than 2 ms.
static const uint32_t kDriverWakeMs = 3;
static const uint32_t kFaultPinSettleMs = 2;
static const uint32_t kCurrentSettleMs = 6;
static const uint16_t kCurrentRounds = 32;
// SOx is AVDD/2 at zero current: 3.3 V nominal against the 3.3 V VREF+.
static const int32_t kCurrentZeroCode = 2048;
static const int32_t kCurrentZeroWindow = 200;  // about +-160 mV
static const uint32_t kAdcFullScaleMv = 3300;
static const uint32_t kAdcFullScaleCode = 4095;
static const uint32_t kBatteryDivider = 11;      // VBAT_MON = VM_SW / 11
static const uint32_t kMotorSupplyMinMv = 4500;  // DRV8316C VM minimum
static const uint32_t kBatteryMinMv = 5000;
static const uint32_t kBatteryMaxMv = 17600;  // 4S full 16.8 V plus margin
static const uint16_t kBatteryRounds = 16;
static const uint32_t kLineCycleMs = 200;
// the short ON settles first, then the value and
// the two long references.
static const uint32_t kLineSettlesUs[] = {20, 30, 50, 100, 300, 1000};
// and section 3: LED on, LED off, marker ADC start.
static const OpticsProbeRequest kOpticsDefault = {
    .on_us = 45, .off_us = 206, .marker_us = 165};
// Length bins of 0.2 us from 194.8 us, at 280 MHz.
static const uint32_t kOpticsLengthBase = 54544;
static const uint32_t kOpticsLengthWidth = 56;
static const uint32_t kOpticsReportMs = 1000;
// The transfer masks interrupts and USART1 has no RX FIFO, so none is made
// while a command may still be arriving.
static const uint32_t kOpticsQuietMs = 50;
static const uint32_t kOpticsLoadStepUs = 7;  // walks through the PWM period
static const uint32_t kOpticsWaveMs = 250;    // 1.6 kB per step, 115200 baud
enum {
  kOpticsWaveSteps = 16,
  kOpticsWaveStepUs = 2,
  kOpticsWaveRepeats = 10,
  kOpticsWaveCodes = 25  // per line
};
enum { kLineSettleCount = sizeof(kLineSettlesUs) / sizeof(kLineSettlesUs[0]) };
static const uint32_t kImuSamplePeriodMs = 100;
static const uint32_t kImuAccelMicroG = 122;  // per LSB at +-4 g
static const uint32_t kOledResetMs = 2;
static const uint32_t kOledViewMs = 1000;
static const uint32_t kBuzzerSlotMs = 750;
static const uint32_t kBuzzerToneMs = 500;
static const uint32_t kBuzzerTonesHz[] = {4000, 2000, 1000};

static const DiagAnalogChannel kCurrentChannels[] = {
    kDiagAnalogBattery, kDiagAnalogLeftU,  kDiagAnalogLeftV, kDiagAnalogLeftW,
    kDiagAnalogRightU,  kDiagAnalogRightV, kDiagAnalogRightW};
static const DiagAnalogChannel kBatteryChannel[] = {kDiagAnalogBattery};
static const uint8_t kLineLeds[] = {0, kDiagLedLine, kDiagLedCorner,
                                    kDiagLedGoal};
static const char* const kLineNames[] = {"off", "line", "corner", "goal"};
static const char* const kFlashNames[] = {"parameters", "records"};
static const uint32_t kFlashSizes[] = {kDiagFlashParameterBytes,
                                       kDiagFlashRecordBytes};

// Communication only: DRVOFF remains high. SLVSH07 permits FAULT/nFAULT to
// assert in that state; neither indicates a broken SPI link. Fault protection
// and current accuracy require separate tests under valid operating conditions.
enum { kCheckNone, kCheckReset, kCheckReadback, kCheckCleared, kCheckNpor };
enum {
  kCtrl2Configured = kDrv8316Ctrl2Reset | kDrv8316Pwm3x,
  kCtrl2Clear = kCtrl2Configured | kDrv8316ClearFault
};
typedef struct {
  uint8_t address;
  bool write;
  uint8_t data;  // value written, or expected value of a checked read
  uint8_t check;
} DriverFrame;
static const DriverFrame kDriverFrames[kDiagDriverFrames] = {
    {kDrv8316IcStatus, false, 0, kCheckNone},
    {kDrv8316Status1, false, 0, kCheckNone},
    {kDrv8316Status2, false, 0, kCheckNone},
    {kDrv8316Ctrl1, false, kDrv8316Ctrl1Reset, kCheckReset},
    {kDrv8316Ctrl2, false, kDrv8316Ctrl2Reset, kCheckReset},
    {kDrv8316Ctrl3, false, kDrv8316Ctrl3Reset, kCheckReset},
    {kDrv8316Ctrl4, false, kDrv8316Ctrl4Reset, kCheckReset},
    {kDrv8316Ctrl5, false, kDrv8316Ctrl5Reset, kCheckReset},
    {kDrv8316Ctrl6, false, kDrv8316Ctrl6Reset, kCheckReset},
    {kDrv8316Ctrl10, false, kDrv8316Ctrl10Reset, kCheckReset},
    {kDrv8316Ctrl1, true, kDrv8316Unlock, kCheckNone},
    {kDrv8316Ctrl2, true, kCtrl2Clear, kCheckNone},
    {kDrv8316Ctrl6, true, kDrv8316BuckDisable, kCheckNone},
    {kDrv8316Ctrl2, false, kCtrl2Configured, kCheckReadback},
    {kDrv8316Ctrl6, false, kDrv8316BuckDisable, kCheckReadback},
    {kDrv8316IcStatus, false, 0, kCheckNpor},
    {kDrv8316Status1, false, 0, kCheckNone},
    {kDrv8316Status2, false, 0, kCheckNone}};

// LSM6DSV16X: 120 Hz high-performance, +-4 g and +-2000 dps; CTRL3 keeps BDU
// and IF_INC. Read back as CTRL1..CTRL8 in one burst.
enum {
  kImuCtrl1 = 0x10,
  kImuCtrl2 = 0x11,
  kImuCtrl3 = 0x12,
  kImuCtrl6 = 0x15,
  kImuCtrl8 = 0x17,
  kImuSetupWrites = 5,
  kImuReadConfig = 5,
  kImuReadStatus = 6,
  kImuReadData = 7
};
static const uint8_t kImuSetup[kImuSetupWrites][2] = {{kImuCtrl3, 0x44},
                                                      {kImuCtrl6, 0x04},
                                                      {kImuCtrl8, 0x01},
                                                      {kImuCtrl1, 0x06},
                                                      {kImuCtrl2, 0x06}};

// MCOT096016AY-WI (SS, 96x16, internal charge pump): the maker's
// initialization with 8D 14, then horizontal addressing over the whole RAM.
enum {
  kOledReset,
  kOledRelease,
  kOledProbe,
  kOledInit,
  kOledFill,
  kOledOn,
  kOledViews
};
enum { kOledFillChunks = 64, kOledFillBytes = 16 };
static const uint8_t kOledAddresses[] = {0x3c, 0x3d};
static const uint8_t kOledSetup[] = {
    0x00, 0xae, 0xd5, 0x80, 0xa8, 0x0f, 0xd3, 0x00, 0x40, 0x8d, 0x14,
    0xa1, 0xc8, 0xda, 0x02, 0x81, 0xaf, 0xd9, 0xf1, 0xdb, 0x20, 0xa4,
    0xa6, 0x20, 0x00, 0x21, 0x00, 0x7f, 0x22, 0x00, 0x07};
static const uint8_t kOledDisplayOn[] = {0x00, 0xaf};
static const uint8_t kOledViewCommands[3][3] = {
    {0x00, 0xa4, 0xa6}, {0x00, 0xa5, 0xa6}, {0x00, 0xa4, 0xa7}};
static const char* const kOledViewNames[] = {"pattern", "all_on", "inverse"};
// Repeat TOP in each 32-column tile so a 96-column panel shows complete labels.
// Bit 0 is the top pixel of a page; the second page has bars and an underline.
static const uint8_t kOledTopLabel[] = {
    0x02, 0x02, 0xfe, 0x02, 0x02, 0x00,  // T
    0x7c, 0x82, 0x82, 0x82, 0x7c, 0x00,  // O
    0xfe, 0x12, 0x12, 0x12, 0x0c};       // P

// Open-loop rotation (motor_left/motor_right), wheels lifted. The phase
// voltage is sized for 0.4 A with the rotor standing (no back EMF), limited to
// 10% of VBAT; the CSA gain is 0.6 V/A and any phase above 1.0 A aborts.
// Align 0.3 s, three electrical turns forward and back in 1.5 s each (2 Hz),
// then 0.2 s ramp-down.
static const uint32_t kMotorArmWindowMs = 10000;
static const uint32_t kOutputMinDurationMs = 3000;
static const uint32_t kMotorTargetMa = 400;
// Phase resistance of the ECX FLAT 22 S 9 V reference (Rterminal/2), the same
// value as Simulator/motor_sim.c. A lower real value raises the current, which
// the 1.0 A trip bounds.
static const uint32_t kMotorPhaseMilliohm = 1605;
static const uint32_t kMotorMaxAmplitude = 1000;  // 1/10000 of the PWM period
static const int32_t kMotorTripMa = 1000;
static const int32_t kMotorMinPeakMa = 100;
static const uint32_t kMotorMaxSumMa = 150;
static const int32_t kCsaMvPerA = 600;
static const uint32_t kMotorAlignMs = 300;
static const uint32_t kMotorSweepMs = 1500;
static const uint32_t kMotorRampDownMs = 200;
static const double kMotorElectricalHz = 2.0;
static const int32_t kMotorSweepTurns = 3;
static const int32_t kEncoderCountsPerTurn = 4096;
static const int32_t kHallStepsMin = 12;  // 18 per sweep when the rotor follows
static const int32_t kHallStepsMax = 24;
static const int32_t kMotorMinCounts = 300;
static const uint32_t kMotorSamplePeriodMs = 100;
static const uint16_t kMotorOffsetRounds = 16;
static const uint16_t kZeroObserveRounds = 32;
static const uint32_t kZeroObserveDelayUs = 100;
static const uint32_t kZeroObserveLimitUs = 100000;
static const uint32_t kProbeMinMs = 20;
static const uint32_t kProbeMaxMs = 100;
static const uint32_t kProbeMinFrames = 32;
static const int32_t kProbeOffsetDelta = 50;
static const uint32_t kLimitedFreshUs = 100;
enum { kLimitedProbe = 1, kLimitedBeep, kLimitedDrive };
static const uint32_t kLimitedBeepMs = 150;
static const uint32_t kLimitedBeepHz = 4000;
static const uint32_t kLimitedAlignMs = 100;
static const uint32_t kLimitedSweepMs = 9800;
static const uint32_t kLimitedRampMs = 100;
static const uint32_t kLimitedTotalUs = 11000000;
static const uint32_t kLimitedMinDurationMs = 15000;
static const uint32_t kLimitedTargetMa = 200;
static const int32_t kLimitedTripMa = 500;
static const double kTwoPi = 6.283185307179586;
// 120-degree Hall sensors step 1-3-2-6-4-5 (or the reverse); 0 and 7 are
// impossible states.
static const int8_t kHallPosition[8] = {-1, 0, 2, 1, 4, 5, 3, -1};
enum {
  kMotorStageConfig,
  kMotorStageOffsets,
  kMotorStageDrive,
  kMotorConfigFrames = 18,
  kMotorCsaGain = 0x02,  // CTRL5 CSA_GAIN 0.6 V/A
  kCtrl4DriverOff = kDrv8316Ctrl4Reset | kDrv8316DriverOff,
  kHallValidStates = 0x7e,
  kHallInvalidStates = 0x81
};
// Tested side: 3x PWM, faults cleared, CSA gain, buck off, read back. Other
// side: DRV_OFF so that DRVOFF low and the shared INL_EN keep it Hi-Z.
typedef struct {
  bool other;
  uint8_t address;
  bool write;
  uint8_t data;
  uint8_t check;
} MotorFrame;
static const MotorFrame kMotorFrames[kMotorConfigFrames] = {
    {false, kDrv8316Ctrl1, true, kDrv8316Unlock, kCheckNone},
    {false, kDrv8316Ctrl2, true, kCtrl2Clear, kCheckNone},
    {false, kDrv8316Ctrl5, true, kMotorCsaGain, kCheckNone},
    {false, kDrv8316Ctrl6, true, kDrv8316BuckDisable, kCheckNone},
    {false, kDrv8316Ctrl2, false, kCtrl2Configured, kCheckReadback},
    {false, kDrv8316Ctrl4, false, kDrv8316Ctrl4Reset, kCheckReadback},
    {false, kDrv8316Ctrl5, false, kMotorCsaGain, kCheckReadback},
    {false, kDrv8316IcStatus, false, 0, kCheckNpor},
    {false, kDrv8316Status1, false, 0, kCheckCleared},
    {false, kDrv8316Status2, false, 0, kCheckCleared},
    {true, kDrv8316Ctrl1, true, kDrv8316Unlock, kCheckNone},
    {true, kDrv8316Ctrl4, true, kCtrl4DriverOff, kCheckNone},
    {true, kDrv8316Ctrl2, true, kCtrl2Clear, kCheckNone},
    {true, kDrv8316Ctrl6, true, kDrv8316BuckDisable, kCheckNone},
    {true, kDrv8316Ctrl4, false, kCtrl4DriverOff, kCheckReadback},
    {true, kDrv8316IcStatus, false, 0, kCheckNpor},
    {true, kDrv8316Status1, false, 0, kCheckCleared},
    {true, kDrv8316Status2, false, 0, kCheckCleared}};

enum { kOutputBattery, kOutputConfig, kOutputVerify, kOutputDrive };
// Static, motor-disconnected output only. Inspect both drivers before any
// CLR_FLT write. DRVOFF may assert FAULT alone, but every specific fault is
// rejected. Every configuration write is read back before enabling any FET.
static const MotorFrame kOutputFrames[] = {
    {false, kDrv8316IcStatus, false, 0, kCheckNone},
    {false, kDrv8316Status1, false, 0, kCheckCleared},
    {false, kDrv8316Status2, false, 0, kCheckCleared},
    {true, kDrv8316IcStatus, false, 0, kCheckNone},
    {true, kDrv8316Status1, false, 0, kCheckCleared},
    {true, kDrv8316Status2, false, 0, kCheckCleared},
    {false, kDrv8316Ctrl1, true, kDrv8316Unlock, kCheckNone},
    {false, kDrv8316Ctrl2, true, kCtrl2Clear, kCheckNone},
    {false, kDrv8316Ctrl4, true, kDrv8316Ctrl4Reset, kCheckNone},
    {false, kDrv8316Ctrl6, true, kDrv8316BuckDisable, kCheckNone},
    {false, kDrv8316Ctrl2, false, kCtrl2Configured, kCheckReadback},
    {false, kDrv8316Ctrl4, false, kDrv8316Ctrl4Reset, kCheckReadback},
    {false, kDrv8316Ctrl6, false, kDrv8316BuckDisable, kCheckReadback},
    {false, kDrv8316IcStatus, false, 0, kCheckNpor},
    {false, kDrv8316Status1, false, 0, kCheckCleared},
    {false, kDrv8316Status2, false, 0, kCheckCleared},
    {true, kDrv8316Ctrl1, true, kDrv8316Unlock, kCheckNone},
    {true, kDrv8316Ctrl4, true, kCtrl4DriverOff, kCheckNone},
    {true, kDrv8316Ctrl2, true, kCtrl2Clear, kCheckNone},
    {true, kDrv8316Ctrl6, true, kDrv8316BuckDisable, kCheckNone},
    {true, kDrv8316Ctrl2, false, kCtrl2Configured, kCheckReadback},
    {true, kDrv8316Ctrl4, false, kCtrl4DriverOff, kCheckReadback},
    {true, kDrv8316Ctrl6, false, kDrv8316BuckDisable, kCheckReadback},
    {true, kDrv8316IcStatus, false, 0, kCheckNpor},
    {true, kDrv8316Status1, false, 0, kCheckCleared},
    {true, kDrv8316Status2, false, 0, kCheckCleared}};
static const uint8_t kOutputStatusRegisters[] = {
    kDrv8316IcStatus, kDrv8316Status1, kDrv8316Status2};
static const char* const kOutputPhaseNames[] = {"U", "V", "W"};

static bool StaticOutput(size_t test) {
  return test >= kTestOutputLeftU && test <= kTestOutputRightW;
}
static bool ZeroPreparation(uint8_t test) {
  return test == kTestMotorZeroRight || test == kTestMotorProbeRight ||
         test == kTestMotorSpinRight || test == kTestMotorZeroLeft ||
         test == kTestMotorProbeLeft || test == kTestMotorSpinLeft;
}
static bool LimitedPwm(uint8_t test) {
  return test == kTestMotorProbeRight || test == kTestMotorSpinRight ||
         test == kTestMotorProbeLeft || test == kTestMotorSpinLeft;
}
static uint8_t OutputSide(const Diag* diag) {
  return ZeroPreparation(diag->active_test)
             ? (uint8_t)(diag->active_test >= kTestMotorZeroLeft
                             ? kDiagDriverLeft
                             : kDiagDriverRight)
             : (uint8_t)((diag->active_test - kTestOutputLeftU) / 3);
}
static uint8_t OutputPhase(const Diag* diag) {
  return (uint8_t)((diag->active_test - kTestOutputLeftU) % 3);
}
static const char* OutputStageName(uint8_t stage) {
  static const char* const kNames[] = {"battery", "config", "verify", "drive"};
  return stage < sizeof(kNames) / sizeof(kNames[0]) ? kNames[stage] : "unknown";
}

typedef struct {
  char bytes[kDiagReplyCapacity];
  size_t size;
  bool overflow;
} Reply;

static void Increment(uint32_t* value) {
  if (*value < UINT32_MAX) {
    ++*value;
  }
}
static void Append(Reply* reply, const char* text) {
  while (*text != 0) {
    if (reply->size == sizeof(reply->bytes)) {
      reply->overflow = true;
      return;
    }
    reply->bytes[reply->size++] = *text++;
  }
}
static void Value(Reply* reply, const char* name, const char* value) {
  Append(reply, " ");
  Append(reply, name);
  Append(reply, "=");
  Append(reply, value);
}
static void Number(Reply* reply, uint32_t value) {
  char digits[11] = {0};
  size_t position = sizeof(digits) - 1U;
  do {
    digits[--position] = (char)('0' + value % 10U);
    value /= 10U;
  } while (value != 0U);
  Append(reply, &digits[position]);
}
static void Unsigned(Reply* reply, const char* name, uint32_t value) {
  Value(reply, name, "");
  Number(reply, value);
}
static void Signed(Reply* reply, const char* name, int32_t value) {
  Value(reply, name, "");
  if (value < 0) {
    Append(reply, "-");
    Number(reply, (uint32_t)(-(int64_t)value));
  } else {
    Number(reply, (uint32_t)value);
  }
}
static void Hex(Reply* reply, uint32_t value, uint32_t width) {
  static const char kDigits[] = "0123456789abcdef";
  for (uint32_t i = width; i > 0U; --i) {
    const char digit[] = {kDigits[(value >> ((i - 1U) * 4U)) & 15U], 0};
    Append(reply, digit);
  }
}
// Comma-separated list, e.g. adc=1012,1020,...
static void Codes(Reply* reply, const char* name, const uint16_t* values,
                  size_t count) {
  Value(reply, name, "");
  for (size_t i = 0; i < count; ++i) {
    if (i > 0U) {
      Append(reply, ",");
    }
    Number(reply, values[i]);
  }
}
static void Emit(Diag* diag, Reply* reply) {
  Append(reply, "\n");
  if (reply->overflow ||
      !diag->backend.emit(diag->backend.context, reply->bytes, reply->size)) {
    Increment(&diag->dropped_lines);
  }
}
static void Ack(Diag* diag, const char* command) {
  Reply reply = {0};
  Append(&reply, "OK");
  Value(&reply, "command", command);
  Emit(diag, &reply);
}
static void Error(Diag* diag, const char* code, const char* command) {
  Reply reply = {0};
  Append(&reply, "ERROR");
  Value(&reply, "code", code);
  Value(&reply, "command", command);
  Emit(diag, &reply);
}
static void Info(Diag* diag) {
  DiagBoardInfo info = {0};
  diag->backend.read_info(&info);
  Reply reply = {0};
  Append(&reply,
         "INFO protocol=1 firmware=HuiyaDiag build=diag-r14-optics-probe");
  Value(&reply, "uid", "");
  for (size_t i = 0; i < 3; ++i) {
    Hex(&reply, info.uid[i], 8);
  }
  Value(&reply, "transport", "uart+swo");
  Unsigned(&reply, "core_hz", info.core_hz);
  Unsigned(&reply, "flash_kib", info.flash_kib);
  Emit(diag, &reply);
}
static void Catalog(Diag* diag) {
  for (size_t i = 1; i < sizeof(kCases) / sizeof(kCases[0]); ++i) {
    Reply reply = {0};
    Append(&reply, "LIST");
    Value(&reply, "test", kCases[i].name);
    Value(&reply, "available", kCases[i].available ? "1" : "0");
    Value(&reply, "kind", kCases[i].kind);
    Emit(diag, &reply);
  }
}
static void Status(Diag* diag, uint32_t now_ms) {
  Reply reply = {0};
  Append(&reply, "STATUS");
  Value(&reply, "state", diag->active_test != 0U ? "running" : "idle");
  Value(&reply, "test", kCases[diag->active_test].name);
  Unsigned(&reply, "elapsed_ms",
           diag->active_test != 0U ? now_ms - diag->started_ms : 0U);
  Unsigned(&reply, "dropped_lines", diag->dropped_lines);
  Emit(diag, &reply);
}
static void Finish(Diag* diag, const char* outcome, const char* reason,
                   uint16_t fault) {
  // Preserve evidence before Safe can reset peripheral/adapter state. There
  // are no peripheral reads or formatting before shutdown, only a RAM copy.
  const bool output_failure =
      (StaticOutput(diag->active_test) || ZeroPreparation(diag->active_test)) &&
      strcmp(outcome, "FAIL") == 0;
  const DiagOutputWork output = diag->work.output;
  const uint8_t step =
      output.stage == kOutputDrive ? output.output_step : diag->work.step;
  diag->backend.safe();
  Reply reply = {0};
  Append(&reply, "RESULT");
  Value(&reply, "test", kCases[diag->active_test].name);
  Value(&reply, "outcome", outcome);
  Value(&reply, "reason", reason);
  Value(&reply, "fault", "0x");
  Hex(&reply, fault, 4);
  if (output_failure) {
    Value(&reply, "stage", OutputStageName(output.stage));
    Unsigned(&reply, "step", step);
    Value(&reply, "spi_stage", OutputStageName(output.spi_stage));
    Unsigned(&reply, "spi_step", output.spi_step);
    Value(&reply, "spi_side",
          !output.spi_attempted                ? "none"
          : output.spi_side == kDiagDriverLeft ? "left"
                                               : "right");
    Value(&reply, "spi_addr", "0x");
    Hex(&reply, output.spi_address, 2);
    Value(&reply, "spi_cmd", "0x");
    Hex(&reply, output.spi_command, 4);
    Value(&reply, "spi_rx", "0x");
    Hex(&reply, output.spi_response, 4);
    Unsigned(&reply, "spi_valid", output.spi_valid ? 1U : 0U);
    Unsigned(&reply, "retried", output.cleared_after_enable ? 1U : 0U);
  }
  diag->active_test = 0;
  Emit(diag, &reply);
}
static Reply Sample(Diag* diag) {
  Reply reply = {0};
  Append(&reply, "SAMPLE");
  Value(&reply, "test", kCases[diag->active_test].name);
  Unsigned(&reply, "seq", diag->sample_sequence);
  Increment(&diag->sample_sequence);
  return reply;
}
static bool Automatic(uint8_t test) {
  return strcmp(kCases[test].kind, "automatic") == 0;
}
static uint16_t TimeoutFault(uint8_t test) {
  switch (test) {
    case kTestImu:
      return kFaultImuTransferTimeout;
    case kTestCurrent:
      return kFaultFocSample;
    case kTestDriver:
      return kFaultFocDriver;
    case kTestPower:
      return kFaultFocBus;
    case kTestMotorLeft:
    case kTestMotorRight:
      return kFaultFocTiming;
    default:
      return kFaultNone;
  }
}
static bool Duration(const char* text, uint32_t* value) {
  if (*text == 0) {
    return false;
  }
  uint32_t parsed = 0;
  while (*text != 0) {
    if (*text < '0' || *text > '9' || parsed > kMaxDurationMs / 10U) {
      return false;
    }
    parsed = parsed * 10U + (uint32_t)(*text++ - '0');
    if (parsed > kMaxDurationMs) {
      return false;
    }
  }
  if (parsed < kMinDurationMs) {
    return false;
  }
  *value = parsed;
  return true;
}

// 1..999 us in plain decimal.
static bool Microseconds(const char* text, uint16_t* value) {
  uint32_t parsed = 0;
  size_t length = 0;
  for (; text[length] != 0; ++length) {
    if (text[length] < '0' || text[length] > '9' || length == 3U) {
      return false;
    }
    parsed = parsed * 10U + (uint32_t)(text[length] - '0');
  }
  *value = (uint16_t)parsed;
  return parsed > 0U;
}

// Test-specific start actions after the ACK. Failures end the test at once.
static void Begin(Diag* diag, uint32_t now_ms) {
  switch (diag->active_test) {
    case kTestImu: {
      uint8_t tx[2] = {0};
      if (!Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xWhoAmIReg, 1, tx,
                              sizeof(tx)) ||
          !diag->backend.imu_start(now_ms, tx, sizeof(tx))) {
        Finish(diag, "FAIL", "spi_unavailable", kFaultImuTransfer);
      }
      break;
    }
    case kTestMotorProbeLeft:
    case kTestMotorProbeRight:
    case kTestMotorSpinLeft:
    case kTestMotorSpinRight:
      if (diag->backend.pwm_observe_start == NULL ||
          diag->backend.pwm_observe_poll == NULL ||
          diag->backend.pwm_observe_duty == NULL ||
          diag->backend.observe_now_us == NULL) {
        Finish(diag, "NOT_SUPPORTED", "limited_pwm_contract", kFaultNone);
        break;
      }
      // fall through
    case kTestMotorZeroLeft:
    case kTestMotorZeroRight:
      if (diag->backend.zero_observe_start == NULL ||
          diag->backend.zero_observe_poll == NULL) {
        Finish(diag, "NOT_SUPPORTED", "zero_observation_contract", kFaultNone);
        break;
      }
      // fall through
    case kTestCurrent:
    case kTestDriver:
      // Logic only; no motor phase is enabled by these observation tests.
      if (!diag->backend.set_output(kDiagSetDriverAwake, 1)) {
        Finish(diag, "FAIL", "wake_refused", kFaultFocDriver);
      }
      break;
    case kTestMotorLeft:
    case kTestMotorRight:
      if (diag->backend.motor_read_frame == NULL ||
          diag->backend.motor_now_us == NULL ||
          diag->backend.current_hold_limit_us == 0 ||
          diag->backend.current_hold_limit_us >= UINT32_C(0x80000000)) {
        Finish(diag, "NOT_SUPPORTED", "current_contract", kFaultNone);
        break;
      }
      if (diag->backend.motor_zero_prepare == NULL) {
        Finish(diag, "NOT_SUPPORTED", "zero_vector_contract", kFaultNone);
        break;
      }
      // Logic only: the board refuses to wake unless DRVOFF holds the FETs off.
      if (!diag->backend.set_output(kDiagSetDriverAwake, 1)) {
        Finish(diag, "FAIL", "wake_refused", kFaultFocDriver);
      }
      break;
    case kTestOptics:
    case kTestOpticsLoad:
    case kTestOpticsWave: {
      diag->work.optics.cycles_min = UINT32_MAX;
      diag->work.optics.marker_min = UINT32_MAX;
      diag->work.optics.injected_min = UINT32_MAX;
      diag->work.optics.words_min = UINT32_MAX;
      diag->work.optics.lag_min = UINT32_MAX;
      diag->work.optics.position_min[0] = UINT32_MAX;
      diag->work.optics.position_min[1] = UINT32_MAX;
      diag->work.optics.on_min = UINT16_MAX;
      diag->work.optics.off_min = UINT16_MAX;
      for (size_t i = 0; i < 4U; ++i) {
        diag->work.optics.edge_base[i] = kOpticsMissing;
      }
      diag->work.optics.received_bytes = diag->received_bytes;
      diag->work.optics.received_ms = now_ms;
      OpticsProbeRequest last = diag->optics;
      last.on_us =
          (uint16_t)(last.on_us + (kOpticsWaveSteps - 1) * kOpticsWaveStepUs);
      if (diag->backend.optics_run == NULL) {
        Finish(diag, "NOT_SUPPORTED", "optics_contract", kFaultNone);
      } else if (diag->active_test == kTestOpticsWave &&
                 !OpticsProbeValid(&last)) {
        Finish(diag, "FAIL", "wave_range", kFaultNone);
      }
      break;
    }
    case kTestOled:
      if (!diag->backend.set_output(kDiagSetDisplayReset, 0)) {
        Finish(diag, "FAIL", "output_refused", kFaultNone);
      }
      break;
    case kTestExternalPower:
      if (!diag->backend.set_output(kDiagSetExternalPower, 1)) {
        Finish(diag, "FAIL", "output_refused", kFaultNone);
      }
      break;
    case kTestSuction:
      if (!diag->backend.set_output(kDiagSetSuctionPercent,
                                    kSuctionDutyPercent)) {
        Finish(diag, "FAIL", "output_refused", kFaultNone);
      }
      break;
    default:
      break;
  }
}

static void Run(Diag* diag, const char* test, uint32_t duration_ms,
                uint32_t now_ms) {
  if (diag->active_test != 0U) {
    Error(diag, "BUSY", "run");
    return;
  }
  if (diag->optics_broken) {
    Error(diag, "OPTICS_NOT_RESTORED", "run");
    return;
  }
  size_t index = 1;
  while (index < sizeof(kCases) / sizeof(kCases[0]) &&
         strcmp(kCases[index].name, test) != 0) {
    ++index;
  }
  if (index == sizeof(kCases) / sizeof(kCases[0])) {
    Error(diag, "UNKNOWN_TEST", "run");
    return;
  }
  const bool permit_valid = now_ms - diag->armed_ms <= kMotorArmWindowMs;
  const bool motor_permit = diag->armed && permit_valid;
  const bool unloaded_permit = diag->unloaded_armed && permit_valid;
  diag->armed = false;
  diag->unloaded_armed = false;
  if ((StaticOutput(index) && duration_ms < kOutputMinDurationMs) ||
      ((index == kTestMotorSpinRight || index == kTestMotorSpinLeft) &&
       duration_ms < kLimitedMinDurationMs)) {
    Error(diag, "ARGUMENTS", "run");
    return;
  }
  if (((index == kTestMotorLeft || index == kTestMotorRight ||
        ZeroPreparation((uint8_t)index)) &&
       !motor_permit) ||
      (StaticOutput(index) && !unloaded_permit)) {
    Error(diag, "NOT_ARMED", "run");
    return;
  }
  diag->backend.safe();
  diag->active_test = (uint8_t)index;
  diag->started_ms = now_ms;
  diag->last_poll_ms = now_ms;
  diag->last_sample_ms = now_ms - kSamplePeriodMs;
  diag->duration_ms =
      index == kTestSuction && duration_ms > kSuctionMaxDurationMs
          ? kSuctionMaxDurationMs
          : duration_ms;
  diag->sample_sequence = 0;
  diag->polls = 0;
  diag->max_gap_ms = 0;
  diag->work = (DiagWork){.phase_ms = now_ms, .action_ms = now_ms};
  for (size_t i = 0; i < kDiagAnalogCount; ++i) {
    diag->work.low[i] = UINT16_MAX;
  }
  diag->backend.read_inputs(&diag->previous_inputs);
  Ack(diag, "run");
  if (!kCases[index].available) {
    Finish(diag, "NOT_SUPPORTED", "not_implemented", kFaultNone);
  } else {
    Begin(diag, now_ms);
  }
}

bool DiagInit(Diag* diag, const DiagBackend* backend) {
  if (diag == NULL || backend == NULL || backend->safe == NULL ||
      backend->read_inputs == NULL || backend->read_info == NULL ||
      backend->set_leds == NULL || backend->set_output == NULL ||
      backend->read_analog == NULL || backend->line_start == NULL ||
      backend->line_poll == NULL || backend->driver_transfer == NULL ||
      backend->imu_start == NULL || backend->imu_poll == NULL ||
      backend->i2c_start == NULL || backend->i2c_poll == NULL ||
      backend->flash_read == NULL || backend->motor_start == NULL ||
      backend->motor_set_duty == NULL || backend->motor_read_currents == NULL ||
      backend->bridge_start == NULL || backend->bridge_set == NULL ||
      backend->emit == NULL) {
    return false;
  }
  *diag = (Diag){
      .backend = *backend, .optics = kOpticsDefault, .initialized = true};
  diag->backend.safe();
  return true;
}

void DiagCommand(Diag* diag, const uint8_t* data, size_t size,
                 uint32_t now_ms) {
  if (diag == NULL || !diag->initialized) {
    return;
  }
  if (data == NULL || size == 0U || size > kDiagCommandCapacity ||
      data[size - 1U] != '\n') {
    Error(diag, "BAD_LINE", "unknown");
    return;
  }
  size_t length = size - 1U;
  if (length > 0U && data[length - 1U] == '\r') {
    --length;
  }
  char command[kDiagCommandCapacity];
  for (size_t i = 0; i < length; ++i) {
    if (data[i] < 32U || data[i] > 126U) {
      Error(diag, "BAD_LINE", "unknown");
      return;
    }
    command[i] = (char)data[i];
  }
  command[length] = 0;
  char* tokens[4] = {0};
  size_t count = 0;
  char* cursor = command;
  while (*cursor != 0) {
    while (*cursor == ' ') {
      ++cursor;
    }
    if (*cursor == 0) {
      break;
    }
    if (count == 4U) {
      break;
    }
    tokens[count++] = cursor;
    while (*cursor != 0 && *cursor != ' ') {
      ++cursor;
    }
    if (*cursor != 0) {
      *cursor++ = 0;
    }
  }
  if (count == 0U) {
    Error(diag, "BAD_LINE", "unknown");
  } else if (strcmp(tokens[0], "run") == 0) {
    uint32_t duration_ms = kDefaultDurationMs;
    if (count < 2U || count > 3U ||
        (count == 3U && !Duration(tokens[2], &duration_ms))) {
      Error(diag, "ARGUMENTS", "run");
    } else {
      Run(diag, tokens[1], duration_ms, now_ms);
    }
  } else if (strcmp(tokens[0], "arm") == 0) {
    const bool unloaded = count == 2U && strcmp(tokens[1], "unloaded") == 0;
    if (count != 1U && !unloaded) {
      Error(diag, "ARGUMENTS", "arm");
    } else if (diag->active_test != 0U) {
      Error(diag, "BUSY", "arm");
    } else {
      diag->armed = !unloaded;
      diag->unloaded_armed = unloaded;
      diag->armed_ms = now_ms;
      Ack(diag, "arm");
    }
  } else if (strcmp(tokens[0], "optics") == 0) {
    OpticsProbeRequest request = {0};
    if (count != 4U || !Microseconds(tokens[1], &request.on_us) ||
        !Microseconds(tokens[2], &request.off_us) ||
        !Microseconds(tokens[3], &request.marker_us) ||
        !OpticsProbeValid(&request)) {
      Error(diag, "ARGUMENTS", "optics");
    } else if (diag->active_test != 0U) {
      Error(diag, "BUSY", "optics");
    } else {
      diag->optics = request;
      Ack(diag, "optics");
    }
  } else if (count != 1U) {
    Error(diag, "ARGUMENTS", tokens[0]);
  } else if (strcmp(tokens[0], "info") == 0) {
    Info(diag);
    Ack(diag, "info");
  } else if (strcmp(tokens[0], "list") == 0) {
    Catalog(diag);
    Ack(diag, "list");
  } else if (strcmp(tokens[0], "status") == 0) {
    Status(diag, now_ms);
    Ack(diag, "status");
  } else if (strcmp(tokens[0], "stop") == 0) {
    diag->armed = false;
    diag->unloaded_armed = false;
    if (diag->active_test != 0U) {
      Finish(diag, "ABORTED", "requested", kFaultNone);
    } else {
      diag->backend.safe();
    }
    Ack(diag, "stop");
  } else {
    Error(diag, "UNKNOWN_COMMAND", tokens[0]);
  }
}

void DiagReceive(Diag* diag, const uint8_t* data, size_t size,
                 uint32_t now_ms) {
  if (diag == NULL || !diag->initialized || data == NULL) {
    return;
  }
  for (size_t i = 0; i < size; ++i) {
    Increment(&diag->received_bytes);
    const uint8_t byte = data[i];
    if (byte == '\n') {
      if (diag->reject_line) {
        Error(diag, "BAD_LINE", "unknown");
      } else {
        diag->command[diag->command_size++] = '\n';
        DiagCommand(diag, (const uint8_t*)diag->command, diag->command_size,
                    now_ms);
      }
      diag->command_size = 0;
      diag->reject_line = false;
    } else if (diag->command_size >= kDiagCommandCapacity - 1U ||
               (byte != '\r' && (byte < 32U || byte > 126U))) {
      diag->reject_line = true;
    } else if (!diag->reject_line) {
      diag->command[diag->command_size++] = (char)byte;
    }
  }
}
void DiagReceiveError(Diag* diag) {
  if (diag != NULL && diag->initialized) {
    diag->reject_line = true;
  }
}

static int32_t EncoderDelta(uint16_t current, uint16_t previous) {
  int32_t delta = (uint16_t)(current - previous);
  if (delta > 32767) {
    delta -= 65536;
  }
  return delta;
}
static void ManualSample(Diag* diag, const DiagBoardInfo* info,
                         uint32_t elapsed_ms) {
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  Reply reply = Sample(diag);
  switch (diag->active_test) {
    case kTestGpio:
      Unsigned(&reply, "button_high", inputs.button_high ? 1U : 0U);
      Unsigned(&reply, "fault_left_high", inputs.fault_left_high ? 1U : 0U);
      Unsigned(&reply, "fault_right_high", inputs.fault_right_high ? 1U : 0U);
      Unsigned(&reply, "hall_left", inputs.hall_left);
      Unsigned(&reply, "hall_right", inputs.hall_right);
      break;
    case kTestRightSensors:
      diag->work.motor.encoder += EncoderDelta(
          inputs.encoder_right, diag->previous_inputs.encoder_right);
      diag->work.motor.hall_seen |= (uint8_t)(1U << (inputs.hall_right & 7U));
      if (inputs.hall_right == 0U || inputs.hall_right >= 7U) {
        Increment(&diag->work.corrected);
      }
      Unsigned(&reply, "right", inputs.encoder_right);
      Signed(&reply, "relative", diag->work.motor.encoder);
      Unsigned(&reply, "hall_mask", diag->work.motor.hall_seen);
      Unsigned(&reply, "hall_invalid", diag->work.corrected);
      Signed(&reply, "delta_right",
             EncoderDelta(inputs.encoder_right,
                          diag->previous_inputs.encoder_right));
      Unsigned(&reply, "hall_right", inputs.hall_right);
      Unsigned(&reply, "hall_valid",
               inputs.hall_right > 0U && inputs.hall_right < 7U ? 1U : 0U);
      break;
    case kTestLeftSensors:
      diag->work.motor.encoder +=
          EncoderDelta(inputs.encoder_left, diag->previous_inputs.encoder_left);
      diag->work.motor.hall_seen |= (uint8_t)(1U << (inputs.hall_left & 7U));
      if (inputs.hall_left == 0U || inputs.hall_left >= 7U) {
        Increment(&diag->work.corrected);
      }
      Unsigned(&reply, "left", inputs.encoder_left);
      Signed(&reply, "relative", diag->work.motor.encoder);
      Unsigned(&reply, "hall_mask", diag->work.motor.hall_seen);
      Unsigned(&reply, "hall_invalid", diag->work.corrected);
      Signed(&reply, "delta_left",
             EncoderDelta(inputs.encoder_left,
                          diag->previous_inputs.encoder_left));
      Unsigned(&reply, "hall_left", inputs.hall_left);
      Unsigned(&reply, "hall_valid",
               inputs.hall_left > 0U && inputs.hall_left < 7U ? 1U : 0U);
      break;
    case kTestEncoder:
      Unsigned(&reply, "left", inputs.encoder_left);
      Unsigned(&reply, "right", inputs.encoder_right);
      Signed(&reply, "delta_left",
             EncoderDelta(inputs.encoder_left,
                          diag->previous_inputs.encoder_left));
      Signed(&reply, "delta_right",
             EncoderDelta(inputs.encoder_right,
                          diag->previous_inputs.encoder_right));
      Unsigned(&reply, "hall_left", inputs.hall_left);
      Unsigned(&reply, "hall_right", inputs.hall_right);
      break;
    case kTestLed:
      Unsigned(&reply, "mask", 1U << ((elapsed_ms / kLedPeriodMs) % 3U));
      break;
    case kTestUart:
      Unsigned(&reply, "rx_bytes", diag->received_bytes);
      Unsigned(&reply, "errors", inputs.uart_errors);
      Unsigned(&reply, "dropped_lines", diag->dropped_lines);
      break;
    case kTestExternalPower:
      Unsigned(&reply, "ext_3v3",
               (info->outputs & kDiagOutputExternalPower) != 0U ? 1U : 0U);
      break;
    default:
      Unsigned(&reply, "elapsed_ms", elapsed_ms);
      Unsigned(&reply, "polls", diag->polls);
      Unsigned(&reply, "max_gap_ms", diag->max_gap_ms);
      Unsigned(&reply, "core_hz", info->core_hz);
      break;
  }
  diag->previous_inputs = inputs;
  Emit(diag, &reply);
}

static void ManualTest(Diag* diag, uint32_t now_ms, const DiagBoardInfo* info,
                       uint32_t elapsed_ms) {
  if (diag->active_test == kTestLed) {
    diag->backend.set_leds((uint8_t)(1U << ((elapsed_ms / kLedPeriodMs) % 3U)));
  }
  if (now_ms - diag->last_sample_ms >= kSamplePeriodMs) {
    diag->last_sample_ms = now_ms;
    ManualSample(diag, info, elapsed_ms);
  }
}

static void BoardTest(Diag* diag, const DiagBoardInfo* info) {
  Reply reply = Sample(diag);
  Unsigned(&reply, "device_id", info->device_id);
  Unsigned(&reply, "core_hz", info->core_hz);
  Unsigned(&reply, "flash_kib", info->flash_kib);
  Unsigned(&reply, "safe_outputs", info->safe_outputs ? 1U : 0U);
  Emit(diag, &reply);
  const bool valid =
      info->core_hz == kExpectedCoreHz && info->flash_kib == kExpectedFlashKib;
  Finish(diag, valid ? "PASS" : "FAIL",
         valid ? "register_contract" : "clock_or_flash", kFaultNone);
}

static void ImuIdentityTest(Diag* diag, uint32_t now_ms) {
  uint8_t rx[2] = {0};
  const DiagBoardStatus status = diag->backend.imu_poll(now_ms, rx, sizeof(rx));
  if (status == kDiagBoardDone) {
    Reply reply = Sample(diag);
    Value(&reply, "who_am_i", "0x");
    Hex(&reply, rx[1], 2);
    Emit(diag, &reply);
    const bool valid = rx[1] == kLsm6dsv16xWhoAmIValue;
    Finish(diag, valid ? "PASS" : "FAIL", "identity",
           valid ? kFaultNone : kFaultImuIdentity);
  } else if (status == kDiagBoardTimeout) {
    Finish(diag, "FAIL", "timeout", kFaultImuTransferTimeout);
  } else if (status != kDiagBoardBusy) {
    Finish(diag, "FAIL", "spi_io", kFaultImuTransfer);
  }
}

static void LineTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (!work->active) {
    // One cycle of off/line/corner/goal scans every 200 ms keeps UART load
    // near a quarter of 115200 baud; line_settle's timing lines raise it to
    // about 70 %, its 1.7 kB burst inside the 2 kB queue.
    if (work->index == 0U) {
      if (work->samples > 0U && now_ms - work->action_ms < kLineCycleMs) {
        return;
      }
      work->action_ms = now_ms;
    }
    if (diag->active_test == kTestLineSettle &&
        (diag->backend.line_settle == NULL ||
         !diag->backend.line_settle(
             work->index == 0U
                 ? 100U
                 : kLineSettlesUs[work->samples % kLineSettleCount]))) {
      Finish(diag, "FAIL", "settle_refused", kFaultLineSample);
      return;
    }
    if (!diag->backend.line_start(now_ms, kLineLeds[work->index])) {
      Finish(diag, "FAIL", "adc_unavailable", kFaultLineSample);
      return;
    }
    work->active = true;
    return;
  }
  DiagBoardLineScan scan = {0};
  const DiagBoardStatus status = diag->backend.line_poll(now_ms, &scan);
  if (status == kDiagBoardBusy) {
    return;
  }
  work->active = false;
  if (status != kDiagBoardDone) {
    Finish(diag, "FAIL", status == kDiagBoardTimeout ? "adc_timeout" : "adc_io",
           kFaultLineSample);
    return;
  }
  Reply reply = Sample(diag);
  Value(&reply, "led", kLineNames[work->index]);
  if (diag->active_test == kTestLineSettle) {
    Unsigned(&reply, "cycle", work->samples);
    const uint32_t on_settle = kLineSettlesUs[work->samples % kLineSettleCount];
    Unsigned(&reply, "on_settle_us", on_settle);
    Unsigned(&reply, "settle_us", work->index == 0U ? 100U : on_settle);
  }
  Codes(&reply, "adc", scan.line, kDiagLineChannels);
  Codes(&reply, "marker", scan.marker, kDiagMarkerChannels);
  Value(&reply, "channel_errors", "0x");
  Hex(&reply, scan.channel_errors, 4);
  Emit(diag, &reply);
  if (diag->active_test == kTestLineSettle) {
    // each sample's time after the LED switch, CH0..CH15 then
    // CI, CO, GI, GO, in 0.1 us; too long for the line above.
    Reply timing = Sample(diag);
    Value(&timing, "led", kLineNames[work->index]);
    Unsigned(&timing, "cycle", work->samples);
    Value(&timing, "part", "timing");
    Codes(&timing, "sample_01us", scan.sample_01us,
          kDiagLineChannels + kDiagMarkerChannels);
    Emit(diag, &timing);
  }
  if (scan.channel_errors != 0U) {
    Finish(diag, "FAIL", "adc_channel", kFaultLineSample);
    return;
  }
  work->index = (uint8_t)((work->index + 1U) % 4U);
  if (work->index == 0U) {
    ++work->samples;
  }
}

// At most one transfer per millisecond. False when none was made.
static bool OpticsTransfer(Diag* diag, uint32_t now_ms,
                           const OpticsProbeRequest* request,
                           OpticsProbeResult* result) {
  DiagWork* const work = &diag->work;
  if (work->optics.received_bytes != diag->received_bytes) {
    work->optics.received_bytes = diag->received_bytes;
    work->optics.received_ms = now_ms;
  }
  if (now_ms == work->action_ms ||
      now_ms - work->optics.received_ms < kOpticsQuietMs) {
    return false;
  }
  work->action_ms = now_ms;
  if (!diag->backend.optics_run(request, result)) {
    Finish(diag, "FAIL", "probe_refused", kFaultLineSample);
    return false;
  }
  if ((result->flags & kOpticsNotRestored) != 0U) {
    diag->optics_broken = true;
    Finish(diag, "FAIL",
           (result->flags & kOpticsLedStuck) != 0U ? "probe_led_stuck"
                                                   : "probe_not_restored",
           kFaultLineSample);
    return false;
  }
  return true;
}
static uint32_t Flag(uint32_t flags, uint32_t mask) {
  return (flags & mask) != 0U ? 1U : 0U;
}
static void Range32(uint32_t value, uint32_t* low, uint32_t* high) {
  *low = value < *low ? value : *low;
  *high = value > *high ? value : *high;
}
static void Range16(uint16_t value, uint16_t* low, uint16_t* high) {
  if (value == kOpticsMissing) {
    return;
  }
  *low = value < *low ? value : *low;
  *high = value > *high ? value : *high;
}
static void OpticsEdge(DiagWork* work, size_t point, uint16_t value) {
  uint16_t* const base = &work->optics.edge_base[point];
  if (value == kOpticsMissing) {
    return;
  }
  if (*base == kOpticsMissing) {
    *base = value < kDiagOpticsEdgeBins / 2
                ? 0U
                : (uint16_t)(value - kDiagOpticsEdgeBins / 2);
  }
  size_t bin = value < *base ? 0U : (size_t)(value - *base);
  if (bin >= kDiagOpticsEdgeBins) {
    bin = kDiagOpticsEdgeBins - 1U;
  }
  ++work->optics.edge[point][bin];
}
// All transfers, so the minima also show why one was left out.
static void OpticsLoadCount(DiagWork* work, const OpticsProbeResult* result) {
  uint32_t unused = 0;
  for (size_t i = 0; i < 2U; ++i) {
    Range32(result->injected[i], &work->optics.injected_min, &unused);
    Range32(result->load_position[i], &work->optics.position_min[i],
            &work->optics.position_max[i]);
  }
  Range32(result->load_words, &work->optics.words_min, &unused);
  // TIM8 starts after TIM1.
  Range32((kOpticsLoadPeriod + (uint32_t)result->load_position[0] -
           result->load_position[1]) %
              kOpticsLoadPeriod,
          &work->optics.lag_min, &work->optics.lag_max);
}
// One outcome per transfer that asked for the marker copies; the ADC error
// first, as it makes the words untrusted.
static void OpticsMarker(DiagWork* work, const OpticsProbeResult* result) {
  ++work->optics.marker_asked;
  if ((result->flags & kOpticsMarkerAdcError) != 0U) {
    ++work->optics.marker_adc;
  } else if (result->marker_off[0] == kOpticsMissing ||
             result->marker_off[1] == kOpticsMissing) {
    ++work->optics.marker_missing;
  } else if ((result->flags & kOpticsMarkerLate) != 0U) {
    ++work->optics.marker_late;
  } else {
    ++work->optics.marker_done;
  }
}
static void OpticsCount(DiagWork* work, const OpticsProbeResult* result,
                        bool loaded, bool edges) {
  ++work->optics.runs;
  const uint32_t flags = result->flags;
  work->optics.spi += Flag(flags, kOpticsSpiError);
  work->optics.dma += Flag(flags, kOpticsDmaError);
  work->optics.tag += Flag(flags, kOpticsTagError);
  work->optics.timeout += Flag(flags, kOpticsTimeout);
  work->optics.copy += Flag(flags, kOpticsCopyMissing);
  work->optics.copy_dma += Flag(flags, kOpticsCopyDmaError);
  work->optics.led += Flag(flags, kOpticsLedStuck);
  work->optics.unchecked += result->unchecked ? 1U : 0U;
  work->optics.load += Flag(flags, kOpticsLoadMissing);
  if (loaded) {
    OpticsLoadCount(work, result);
  }
  if ((flags & kOpticsLoadMissing) != 0U) {
    return;
  }
  if (!edges) {
    OpticsMarker(work, result);
  }
  // The CPU reads these after it saw EOT: words left near off_us, not proof
  // of an order against the LED-off edge.
  if (result->cycles != 0U &&
      (result->marker_eot[0] != 0U || result->marker_eot[1] != 0U)) {
    ++work->optics.marker_eot;
  }
  if (result->cycles != 0U) {
    ++work->optics.timed;
    work->optics.cycles_sum += result->cycles;
    size_t bin =
        result->cycles < kOpticsLengthBase
            ? 0U
            : (result->cycles - kOpticsLengthBase) / kOpticsLengthWidth;
    if (bin >= kDiagOpticsLengthBins) {
      bin = kDiagOpticsLengthBins - 1U;
    }
    ++work->optics.length[bin];
    if (result->cycles < work->optics.cycles_min) {
      work->optics.cycles_min = result->cycles;
    }
    if (result->cycles > work->optics.cycles_max) {
      work->optics.cycles_max = result->cycles;
    }
  }
  if (result->start_cycles > work->optics.start_max) {
    work->optics.start_max = result->start_cycles;
  }
  if (result->marker_cycles != 0U) {
    if (result->marker_cycles < work->optics.marker_min) {
      work->optics.marker_min = result->marker_cycles;
    }
    if (result->marker_cycles > work->optics.marker_max) {
      work->optics.marker_max = result->marker_cycles;
    }
  }
  Range16(result->line_on, &work->optics.on_min, &work->optics.on_max);
  Range16(result->line_off, &work->optics.off_min, &work->optics.off_max);
  // All four points come from the same transfers.
  if (result->line_after[0] != kOpticsMissing) {
    OpticsEdge(work, 0, result->line_on);
    OpticsEdge(work, 1, result->line_after[0]);
    OpticsEdge(work, 2, result->line_off);
    OpticsEdge(work, 3, result->line_after[1]);
  }
  for (size_t i = 0; i < 2U; ++i) {
    uint16_t unused = 0;
    Range16(result->marker_off[i], &unused, &work->optics.marker_left[i]);
  }
}
static void OpticsBins(Diag* diag, const char* part, uint32_t base,
                       uint32_t width, const uint32_t* bins, size_t count) {
  Reply reply = Sample(diag);
  Value(&reply, "part", part);
  Unsigned(&reply, "base", base);
  Unsigned(&reply, "width", width);
  Value(&reply, "n", "");
  for (size_t i = 0; i < count; ++i) {
    if (i > 0U) {
      Append(&reply, ",");
    }
    Number(&reply, bins[i]);
  }
  Emit(diag, &reply);
}
// Totals since the start of the test.
static void OpticsReport(Diag* diag) {
  const DiagWork* const work = &diag->work;
  Reply counts = Sample(diag);
  Value(&counts, "part", "counts");
  Unsigned(&counts, "runs", work->optics.runs);
  Unsigned(&counts, "spi", work->optics.spi);
  Unsigned(&counts, "dma", work->optics.dma);
  Unsigned(&counts, "tag", work->optics.tag);
  Unsigned(&counts, "timeout", work->optics.timeout);
  Unsigned(&counts, "copy", work->optics.copy);
  Unsigned(&counts, "copy_dma", work->optics.copy_dma);
  Unsigned(&counts, "led", work->optics.led);
  Unsigned(&counts, "unchecked", work->optics.unchecked);
  Unsigned(&counts, "marker_eot", work->optics.marker_eot);
  Unsigned(&counts, "marker_asked", work->optics.marker_asked);
  Unsigned(&counts, "marker_done", work->optics.marker_done);
  Unsigned(&counts, "marker_late", work->optics.marker_late);
  Unsigned(&counts, "marker_missing", work->optics.marker_missing);
  Unsigned(&counts, "marker_adc", work->optics.marker_adc);
  Unsigned(&counts, "load", work->optics.load);
  Emit(diag, &counts);
  Reply times = Sample(diag);
  Value(&times, "part", "cycles");
  Unsigned(&times, "timed", work->optics.timed);
  Unsigned(&times, "min", work->optics.cycles_min);
  Unsigned(&times, "max", work->optics.cycles_max);
  Unsigned(&times, "mean",
           work->optics.timed == 0U
               ? 0U
               : (uint32_t)(work->optics.cycles_sum / work->optics.timed));
  Unsigned(&times, "start_max", work->optics.start_max);
  Unsigned(&times, "adc_min", work->optics.marker_min);
  Unsigned(&times, "adc_max", work->optics.marker_max);
  Emit(diag, &times);
  if (diag->active_test == kTestOpticsLoad) {
    Reply load = Sample(diag);
    Value(&load, "part", "load");
    Unsigned(&load, "injected_min", work->optics.injected_min);
    Unsigned(&load, "words_min", work->optics.words_min);
    Unsigned(&load, "left_min", work->optics.position_min[0]);
    Unsigned(&load, "left_max", work->optics.position_max[0]);
    Unsigned(&load, "right_min", work->optics.position_min[1]);
    Unsigned(&load, "right_max", work->optics.position_max[1]);
    Unsigned(&load, "lag_min", work->optics.lag_min);
    Unsigned(&load, "lag_max", work->optics.lag_max);
    Emit(diag, &load);
  }
  Reply progress = Sample(diag);
  Value(&progress, "part", "progress");
  Unsigned(&progress, "on_us", diag->optics.on_us);
  Unsigned(&progress, "off_us", diag->optics.off_us);
  Unsigned(&progress, "marker_us", diag->optics.marker_us);
  Unsigned(&progress, "on_min", work->optics.on_min);
  Unsigned(&progress, "on_max", work->optics.on_max);
  Unsigned(&progress, "off_min", work->optics.off_min);
  Unsigned(&progress, "off_max", work->optics.off_max);
  Unsigned(&progress, "marker1_max", work->optics.marker_left[0]);
  Unsigned(&progress, "marker2_max", work->optics.marker_left[1]);
  Emit(diag, &progress);
  static const char* const kPoints[4] = {"on_near", "on_later", "off_near",
                                         "off_later"};
  for (size_t i = 0; i < 4U; ++i) {
    OpticsBins(diag, kPoints[i], work->optics.edge_base[i], 1,
               work->optics.edge[i], kDiagOpticsEdgeBins);
  }
  OpticsBins(diag, "length", kOpticsLengthBase, kOpticsLengthWidth,
             work->optics.length, kDiagOpticsLengthBins);
}
static void OpticsTest(Diag* diag, uint32_t now_ms, uint32_t elapsed_ms) {
  DiagWork* const work = &diag->work;
  OpticsProbeRequest request = diag->optics;
  request.load = diag->active_test == kTestOpticsLoad;
  // Marker ADC progress and the LED edges in turn, each for a whole walk of
  // the load through the PWM period.
  request.edges = (work->optics.runs / (kOpticsMaxLoadDelayUs + 1U)) % 2U != 0U;
  request.load_delay_us = (uint16_t)work->optics.load_phase;
  OpticsProbeResult result = {0};
  if (OpticsTransfer(diag, now_ms, &request, &result)) {
    OpticsCount(work, &result, request.load, request.edges);
    work->optics.load_phase = (work->optics.load_phase + kOpticsLoadStepUs) %
                              (kOpticsMaxLoadDelayUs + 1U);
  }
  // DiagPoll ends the test after this call: the last totals come first.
  if (diag->active_test != 0U && (elapsed_ms >= diag->duration_ms ||
                                  now_ms - work->phase_ms >= kOpticsReportMs)) {
    work->phase_ms = now_ms;
    OpticsReport(diag);
  }
}
static void OpticsWaveLines(Diag* diag, uint16_t on_us, const char* part,
                            const uint16_t* codes) {
  for (size_t first = 0; first < kOpticsFrames; first += kOpticsWaveCodes) {
    const size_t left = kOpticsFrames - first;
    Reply reply = Sample(diag);
    Value(&reply, "part", part);
    Unsigned(&reply, "on_us", on_us);
    Unsigned(&reply, "flags", diag->work.optics.flags);
    Unsigned(&reply, "valid", diag->work.optics.valid);
    Unsigned(&reply, "frame", (uint32_t)first);
    Codes(&reply, "adc", &codes[first],
          left < kOpticsWaveCodes ? left : (size_t)kOpticsWaveCodes);
    Emit(diag, &reply);
  }
}
// The LED-on time moves by about one frame per step; every step reports the
// first good transfer and the mean of the good ones of ten, 99 responses
// each. valid=0 means that the codes are no measurement. One sweep only, so
// every on_us comes once.
static void OpticsWaveTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (work->optics.repeats == kOpticsWaveRepeats) {
    if (work->optics.step + 1U == kOpticsWaveSteps ||
        now_ms - work->phase_ms < kOpticsWaveMs) {
      return;
    }
    work->optics.step = (uint8_t)((work->optics.step + 1U) % kOpticsWaveSteps);
    work->optics.repeats = 0;
    work->optics.valid = 0;
    work->optics.flags = 0;
  }
  OpticsProbeRequest request = diag->optics;
  request.on_us =
      (uint16_t)(request.on_us + work->optics.step * kOpticsWaveStepUs);
  OpticsProbeResult result = {0};
  if (!OpticsTransfer(diag, now_ms, &request, &result)) {
    return;
  }
  if (work->optics.repeats == 0U) {
    work->phase_ms = now_ms;
  }
  work->optics.flags |= result.flags;
  const bool good = (result.flags & kOpticsFailed) == 0U;
  for (size_t i = 0; i < kOpticsFrames; ++i) {
    const uint16_t code = good ? result.words[i] & 0x0fffU : 0U;
    if (work->optics.repeats == 0U) {
      work->optics.sum[i] = 0;
      work->optics.first[i] = 0;
    }
    if (work->optics.valid == 0U) {
      work->optics.first[i] = code;
    }
    work->optics.sum[i] += code;
  }
  work->optics.valid = (uint8_t)(work->optics.valid + (good ? 1U : 0U));
  ++work->optics.repeats;
  if (work->optics.repeats == kOpticsWaveRepeats) {
    uint16_t mean[kOpticsFrames];
    const uint32_t valid = work->optics.valid == 0U ? 1U : work->optics.valid;
    for (size_t i = 0; i < kOpticsFrames; ++i) {
      mean[i] = (uint16_t)((work->optics.sum[i] + valid / 2U) / valid);
    }
    OpticsWaveLines(diag, request.on_us, "mean", mean);
    OpticsWaveLines(diag, request.on_us, "first", work->optics.first);
  }
}

static uint16_t Mean(const DiagWork* work, DiagAnalogChannel channel) {
  if (work->samples == 0U) {
    return 0;
  }
  return (uint16_t)(work->sum[channel] / work->samples);
}
static uint32_t BatteryMv(uint32_t code) {
  return code * kAdcFullScaleMv * kBatteryDivider / kAdcFullScaleCode;
}

// One conversion per poll; a round over all channels starts at most once per
// millisecond. Returns 1 once `rounds` rounds are summed, 0 while collecting,
// -1 after a conversion failure has finished the test.
static int CollectRounds(Diag* diag, uint32_t now_ms,
                         const DiagAnalogChannel* channels, uint8_t count,
                         uint16_t rounds, uint16_t fault) {
  DiagWork* const work = &diag->work;
  if (work->index == 0U) {
    if (work->samples > 0U && now_ms == work->action_ms) {
      return 0;
    }
    work->action_ms = now_ms;
  }
  const DiagAnalogChannel channel = channels[work->index];
  uint16_t code = 0;
  if (!diag->backend.read_analog(channel, &code)) {
    Finish(diag, "FAIL", "adc_io", fault);
    return -1;
  }
  work->sum[channel] += code;
  if (code < work->low[channel]) {
    work->low[channel] = code;
  }
  if (code > work->high[channel]) {
    work->high[channel] = code;
  }
  if (++work->index < count) {
    return 0;
  }
  work->index = 0;
  return ++work->samples >= rounds ? 1 : 0;
}

static void CurrentTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (now_ms - work->phase_ms < kCurrentSettleMs ||
      CollectRounds(
          diag, now_ms, kCurrentChannels,
          (uint8_t)(sizeof(kCurrentChannels) / sizeof(kCurrentChannels[0])),
          kCurrentRounds, kFaultFocSample) != 1) {
    return;
  }
  const uint32_t vbat_mv = BatteryMv(Mean(work, kDiagAnalogBattery));
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  for (size_t side = 0; side < 2U; ++side) {
    uint16_t mean[3];
    uint16_t low[3];
    uint16_t high[3];
    for (size_t phase = 0; phase < 3U; ++phase) {
      const DiagAnalogChannel channel =
          kCurrentChannels[1U + side * 3U + phase];
      mean[phase] = Mean(work, channel);
      low[phase] = work->low[channel];
      high[phase] = work->high[channel];
    }
    Reply reply = Sample(diag);
    Value(&reply, "side", side == 0U ? "left" : "right");
    Codes(&reply, "mean", mean, 3);
    Codes(&reply, "min", low, 3);
    Codes(&reply, "max", high, 3);
    Unsigned(&reply, "nfault_high",
             (side == 0U ? inputs.fault_left_high : inputs.fault_right_high)
                 ? 1U
                 : 0U);
    Unsigned(&reply, "vbat_mv", vbat_mv);
    Unsigned(&reply, "zero_valid", 0);
    Emit(diag, &reply);
  }
  if (vbat_mv < kMotorSupplyMinMv) {
    Finish(diag, "FAIL", "no_motor_supply", kFaultFocBus);
  } else {
    // SLVSH07 current sensing requires low-side FET conduction. DRVOFF keeps
    // every FET off here, so raw ADC acquisition is not a zero calibration.
    Finish(diag, "OBSERVE", "outputs_disabled", kFaultNone);
  }
}

static void PowerTest(Diag* diag, uint32_t now_ms) {
  if (CollectRounds(diag, now_ms, kBatteryChannel, 1, kBatteryRounds,
                    kFaultFocBus) != 1) {
    return;
  }
  const DiagWork* const work = &diag->work;
  const uint16_t mean = Mean(work, kDiagAnalogBattery);
  const uint32_t mv = BatteryMv(mean);
  Reply reply = Sample(diag);
  Unsigned(&reply, "code", mean);
  Unsigned(&reply, "vbat_mv", mv);
  Unsigned(&reply, "min_mv", BatteryMv(work->low[kDiagAnalogBattery]));
  Unsigned(&reply, "max_mv", BatteryMv(work->high[kDiagAnalogBattery]));
  Emit(diag, &reply);
  const bool valid = mv >= kBatteryMinMv && mv <= kBatteryMaxMv;
  Finish(diag, valid ? "PASS" : "FAIL", valid ? "in_range" : "out_of_range",
         valid ? kFaultNone : kFaultFocBus);
}

// With DRVOFF asserted the generic FAULT bit is permitted, but OVP, OT,
// OCP/CPUV and SPI fault indications must never be hidden by CLR_FLT.
static bool OutputIcAllowed(uint8_t ic) {
  return (ic & ~(uint32_t)(kDrv8316NoPowerOnReset | kDrv8316Fault)) == 0U;
}
static bool OutputStatusFaulted(uint8_t address, uint8_t data) {
  // STATUS2 alone has a reserved bit 7. STATUS1 (including OTW bit 7) keeps
  // every bit significant. Mask only the decision, never the captured word.
  const uint32_t mask =
      address == kDrv8316Status2 ? kDrv8316Status2FaultMask : 0xffU;
  return (data & mask) != 0U;
}
static bool OutputNfaultHigh(Diag* diag) {
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  return OutputSide(diag) == kDiagDriverLeft ? inputs.fault_left_high
                                             : inputs.fault_right_high;
}
static bool OutputTransfer(Diag* diag, uint8_t side, uint16_t command,
                           uint16_t* response) {
  DiagOutputWork* const output = &diag->work.output;
  output->spi_side = side;
  output->spi_address = (uint8_t)((command >> 9) & 0x3fU);
  output->spi_command = command;
  output->spi_stage = output->stage;
  output->spi_step = diag->work.step;
  output->spi_attempted = true;
  *response = 0;
  output->spi_valid = diag->backend.driver_transfer(side, command, response);
  output->spi_response = *response;
  if (!output->spi_valid) {
    Finish(diag, "FAIL", "spi_io", kFaultFocDriver);
    return false;
  }
  if (!OutputIcAllowed((uint8_t)(*response >> 8))) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return false;
  }
  return true;
}
static void OutputConfigure(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (now_ms - work->phase_ms < kDriverWakeMs) {
    return;
  }
  const MotorFrame* const frame = &kOutputFrames[work->step];
  const uint8_t side = (uint8_t)(OutputSide(diag) ^ (frame->other ? 1U : 0U));
  const uint16_t command = frame->write
                               ? Drv8316MakeWrite(frame->address, frame->data)
                               : Drv8316MakeRead(frame->address);
  uint16_t response = 0;
  if (!OutputTransfer(diag, side, command, &response)) {
    return;
  }
  const uint8_t data = (uint8_t)response;
  if ((!frame->write && frame->address == kDrv8316IcStatus &&
       !OutputIcAllowed(data)) ||
      (frame->check == kCheckCleared &&
       OutputStatusFaulted(frame->address, data))) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  if (frame->check == kCheckReadback && data != frame->data) {
    Finish(diag, "FAIL", "readback", kFaultFocDriver);
    return;
  }
  if (frame->check == kCheckNpor &&
      ((data & kDrv8316NoPowerOnReset) == 0U ||
       ((response >> 8) & kDrv8316NoPowerOnReset) == 0U)) {
    Finish(diag, "FAIL", "npor", kFaultFocDriver);
    return;
  }
  if (++work->step < sizeof(kOutputFrames) / sizeof(kOutputFrames[0])) {
    return;
  }
  if (!diag->backend.bridge_start(OutputSide(diag))) {
    Finish(diag, "FAIL", "start_refused", kFaultFocDriver);
    return;
  }
  // All three phases remain Low while the driver settles and its status is
  // verified. No high phase is allowed in this stage, including a fault clear.
  work->output.stage = kOutputVerify;
  work->phase_ms = now_ms;
  work->step = 0;
}
static void OutputVerify(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  DiagOutputWork* const output = &work->output;
  if (now_ms - work->phase_ms < kFaultPinSettleMs) {
    return;
  }
  uint16_t response = 0;
  if (!OutputTransfer(diag, OutputSide(diag),
                      Drv8316MakeRead(kOutputStatusRegisters[work->step]),
                      &response)) {
    return;
  }
  const uint8_t ic = (uint8_t)(response >> 8);
  const uint8_t data = (uint8_t)response;
  if (ZeroPreparation(diag->active_test)) {
    Reply status = Sample(diag);
    Value(&status, "stage", "zero_verify");
    Unsigned(&status, "register", kOutputStatusRegisters[work->step]);
    Value(&status, "response", "0x");
    Hex(&status, response, 4);
    Unsigned(&status, "retried", output->cleared_after_enable ? 1U : 0U);
    Emit(diag, &status);
  }
  if ((ic & kDrv8316NoPowerOnReset) == 0U ||
      (work->step == 0U &&
       (!OutputIcAllowed(data) || (data & kDrv8316NoPowerOnReset) == 0U)) ||
      (work->step != 0U &&
       OutputStatusFaulted(kOutputStatusRegisters[work->step], data))) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  output->fault_seen |= (ic & kDrv8316Fault) != 0U ||
                        (work->step == 0U && (data & kDrv8316Fault) != 0U);
  if (output->cleared_after_enable && output->fault_seen) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  if (++work->step < sizeof(kOutputStatusRegisters)) {
    return;
  }
  if (output->fault_seen) {
    // Only the generic FAULT with no defined STATUS1/2 fault is eligible.
    // Clear once with all phases Low, then settle and read all three registers
    // again. Any remaining/reappearing fault fails without retry.
    if (!OutputTransfer(diag, OutputSide(diag),
                        Drv8316MakeWrite(kDrv8316Ctrl2, kCtrl2Clear),
                        &response)) {
      return;
    }
    output->cleared_after_enable = true;
    output->fault_seen = false;
    work->step = 0;
    work->phase_ms = now_ms;
    return;
  }
  if (!OutputNfaultHigh(diag)) {
    Finish(diag, "FAIL", "nfault", kFaultFocDriver);
    return;
  }
  // Preserve the actual STATUS2 byte, including any reserved bit, after all
  // checks pass. This records the observation without declaring a test PASS.
  Reply reply = Sample(diag);
  Value(&reply, "stage", "verified");
  Value(&reply, "ic", "0x");
  Hex(&reply, ic, 2);
  Value(&reply, "status2", "0x");
  Hex(&reply, data, 2);
  Unsigned(&reply, "nfault_high", 1);
  Emit(diag, &reply);
  output->stage = kOutputDrive;
  if (ZeroPreparation(diag->active_test)) {
    return;
  }
  output->started_ms = now_ms;
  output->duration_ms = diag->duration_ms - (now_ms - diag->started_ms);
  if (output->duration_ms < 3U) {
    Finish(diag, "FAIL", "timeout", kFaultFocTiming);
  }
}
static void OutputSample(Diag* diag, uint32_t now_ms) {
  const DiagOutputWork* const output = &diag->work.output;
  Reply reply = Sample(diag);
  Value(&reply, "side", OutputSide(diag) == kDiagDriverLeft ? "left" : "right");
  Value(&reply, "phase", kOutputPhaseNames[OutputPhase(diag)]);
  Value(&reply, "stage", output->output_step == 1U ? "high" : "low");
  Unsigned(&reply, "step", output->output_step);
  Unsigned(&reply, "expected_mv",
           output->output_step == 1U ? output->vbat_mv : 0);
  Unsigned(&reply, "vbat_mv", output->vbat_mv);
  Unsigned(&reply, "remaining_ms",
           diag->duration_ms - (now_ms - diag->started_ms));
  if (output->output_step != 1U && output->adc_ready) {
    // SOx are current-sense outputs, not phase voltage measurements. These
    // raw codes do not establish zero calibration or multimeter correctness.
    Codes(&reply, "current_adc", output->current_adc, 3);
  }
  Emit(diag, &reply);
  diag->last_sample_ms = now_ms;
}
static void OutputDrive(Diag* diag, uint32_t now_ms) {
  DiagOutputWork* const output = &diag->work.output;
  const uint32_t elapsed = now_ms - output->started_ms;
  const uint8_t step = (uint8_t)(elapsed * 3U / output->duration_ms);
  if (step > output->output_step + 1U || step > 2U) {
    Finish(diag, "FAIL", "timing", kFaultFocTiming);
    return;
  }
  if (step != output->output_step) {
    const uint8_t mask = (uint8_t)(step == 1U ? 1U << OutputPhase(diag) : 0U);
    if (!diag->backend.bridge_set(OutputSide(diag), mask)) {
      Finish(diag, "FAIL", "output_refused", kFaultFocDriver);
      return;
    }
    output->output_step = step;
    output->adc_index = 0;
    output->adc_ready = false;
    diag->last_sample_ms = now_ms - kSamplePeriodMs;
  }
  if (step != 1U) {
    const DiagAnalogChannel channel =
        kCurrentChannels[1U + OutputSide(diag) * 3U + output->adc_index];
    uint16_t code = 0;
    if (!diag->backend.read_analog(channel, &code) ||
        code > kAdcFullScaleCode) {
      Finish(diag, "FAIL", "adc_io", kFaultFocSample);
      return;
    }
    output->current_adc[output->adc_index] = code;
    if (++output->adc_index == 3U) {
      output->adc_index = 0;
      output->adc_ready = true;
    }
  }
  if (now_ms - diag->last_sample_ms >= kSamplePeriodMs &&
      (step == 1U || output->adc_ready)) {
    OutputSample(diag, now_ms);
  }
}
static void StaticOutputTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  switch (work->output.stage) {
    case kOutputBattery: {
      if (CollectRounds(diag, now_ms, kBatteryChannel, 1, kBatteryRounds,
                        kFaultFocBus) != 1) {
        return;
      }
      const uint32_t mv = BatteryMv(Mean(work, kDiagAnalogBattery));
      if (mv < kBatteryMinMv || mv > kBatteryMaxMv) {
        Finish(diag, "FAIL", "out_of_range", kFaultFocBus);
        return;
      }
      if (!diag->backend.set_output(kDiagSetDriverAwake, 1)) {
        Finish(diag, "FAIL", "wake_refused", kFaultFocDriver);
        return;
      }
      work->output.vbat_mv = mv;
      work->output.stage = kOutputConfig;
      work->phase_ms = now_ms;
      break;
    }
    case kOutputConfig:
      OutputConfigure(diag, now_ms);
      break;
    case kOutputVerify:
      OutputVerify(diag, now_ms);
      break;
    case kOutputDrive:
      OutputDrive(diag, now_ms);
      break;
    default:
      Finish(diag, "FAIL", "state", kFaultUnknown);
      break;
  }
}

static const char* DriverFailure(const DiagWork* work, size_t side) {
  const uint16_t* const response = work->response[side];
  bool answered = false;
  for (size_t i = 0; i < kDiagDriverFrames; ++i) {
    answered = answered || (response[i] != 0x0000U && response[i] != 0xffffU);
  }
  if (!answered) {
    return "no_response";
  }
  for (size_t i = 0; i < kDiagDriverFrames; ++i) {
    const uint8_t data = (uint8_t)(response[i] & 0xffU);
    switch (kDriverFrames[i].check) {
      case kCheckReset:
        if (data != kDriverFrames[i].data) {
          return "reset_values";
        }
        break;
      case kCheckReadback:
        if (data != kDriverFrames[i].data) {
          return "readback";
        }
        break;
      case kCheckNpor:
        if ((data & kDrv8316NoPowerOnReset) == 0U) {
          return "npor_not_cleared";
        }
        break;
      default:
        break;
    }
  }
  return NULL;
}

static void DriverBytes(Reply* reply, const char* name,
                        const uint16_t* response, size_t first, size_t count) {
  Value(reply, name, "");
  for (size_t i = 0; i < count; ++i) {
    if (i > 0U) {
      Append(reply, ",");
    }
    Hex(reply, response[first + i] & 0xffU, 2);
  }
}

static void FinishDriver(Diag* diag) {
  const DiagWork* const work = &diag->work;
  const char* failure = NULL;
  for (size_t side = 0; side < 2U; ++side) {
    const uint16_t* const response = work->response[side];
    Reply reply = Sample(diag);
    Value(&reply, "side", side == 0U ? "left" : "right");
    DriverBytes(&reply, "status", response, 0, 3);
    DriverBytes(&reply, "ctrl", response, 3, 7);
    DriverBytes(&reply, "set", response, 13, 2);
    DriverBytes(&reply, "after", response, 15, 3);
    Unsigned(&reply, "nfault_high", work->nfault[side] != 0U ? 1U : 0U);
    Emit(diag, &reply);
    if (failure == NULL) {
      failure = DriverFailure(work, side);
    }
  }
  Finish(diag, failure == NULL ? "PASS" : "FAIL",
         failure == NULL ? "spi_registers" : failure,
         failure == NULL ? kFaultNone : kFaultFocDriver);
}

static void NextDriverFrame(Diag* diag) {
  DiagWork* const work = &diag->work;
  if (++work->step < kDiagDriverFrames) {
    return;
  }
  work->step = 0;
  work->address = 0;
  if (++work->index < 2U) {
    return;
  }
  FinishDriver(diag);
}

static void DriverTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (now_ms - work->phase_ms < kDriverWakeMs) {
    return;
  }
  if (work->phase != 0U) {
    // nFAULT is sampled one settle period after each status read.
    if (now_ms - work->action_ms < kFaultPinSettleMs) {
      return;
    }
    DiagBoardInputs inputs = {0};
    diag->backend.read_inputs(&inputs);
    const bool high =
        work->index == 0U ? inputs.fault_left_high : inputs.fault_right_high;
    if (high) {
      work->nfault[work->index] =
          (uint8_t)(work->nfault[work->index] | (1U << work->address));
    }
    ++work->address;
    work->phase = 0;
    NextDriverFrame(diag);
    return;
  }
  const DriverFrame* const frame = &kDriverFrames[work->step];
  const uint16_t command = frame->write
                               ? Drv8316MakeWrite(frame->address, frame->data)
                               : Drv8316MakeRead(frame->address);
  uint16_t response = 0;
  if (!diag->backend.driver_transfer(work->index, command, &response)) {
    Finish(diag, "FAIL", "spi_io", kFaultFocDriver);
    return;
  }
  work->response[work->index][work->step] = response;
  if (frame->check == kCheckNpor) {
    work->phase = 1;
    work->action_ms = now_ms;
    return;
  }
  NextDriverFrame(diag);
}

static uint32_t Crc32(uint32_t crc, const uint8_t* data, size_t size) {
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
    }
  }
  return crc;
}

static void FlashTest(Diag* diag) {
  DiagWork* const work = &diag->work;
  const uint32_t size = kFlashSizes[work->index];
  if (work->offset == 0U) {
    work->crc = 0xffffffffU;
  }
  uint8_t data[kDiagFlashChunk];
  const size_t chunk = size - work->offset < kDiagFlashChunk
                           ? size - work->offset
                           : kDiagFlashChunk;
  uint32_t corrected = 0;
  if (!diag->backend.flash_read(
          work->index == 0U ? kDiagFlashParameters : kDiagFlashRecords,
          work->offset, data, chunk, &corrected)) {
    Finish(diag, "FAIL", "read_refused", kFaultNone);
    return;
  }
  work->crc = Crc32(work->crc, data, chunk);
  for (size_t i = 0; i < chunk; ++i) {
    work->erased += data[i] == 0xffU ? 1U : 0U;
  }
  work->corrected += corrected;
  work->offset += (uint32_t)chunk;
  if (work->offset < size) {
    return;
  }
  Reply reply = Sample(diag);
  Value(&reply, "region", kFlashNames[work->index]);
  Unsigned(&reply, "bytes", size);
  Unsigned(&reply, "erased", work->erased);
  Value(&reply, "crc32", "0x");
  Hex(&reply, ~work->crc, 8);
  Unsigned(&reply, "corrected", work->corrected);
  Emit(diag, &reply);
  work->corrected_total += work->corrected;
  work->offset = 0;
  work->erased = 0;
  work->corrected = 0;
  if (++work->index < 2U) {
    return;
  }
  const bool clean = work->corrected_total == 0U;
  Finish(diag, clean ? "PASS" : "FAIL", clean ? "readable" : "ecc_corrected",
         kFaultNone);
}

static void ImuDataSample(Diag* diag) {
  DiagWork* const work = &diag->work;
  ImuRawSample sample = {0};
  if (!Lsm6dsv16xDecodeSample(work->status, work->rx, work->size, &sample)) {
    Finish(diag, "FAIL", "spi_io", kFaultImuTransfer);
    return;
  }
  double squares = 0.0;
  for (size_t i = 0; i < 3U; ++i) {
    squares += (double)sample.accel[i] * (double)sample.accel[i];
  }
  Reply reply = Sample(diag);
  Unsigned(&reply, "ready", sample.ready);
  Signed(&reply, "gx", sample.gyro[0]);
  Signed(&reply, "gy", sample.gyro[1]);
  Signed(&reply, "gz", sample.gyro[2]);
  Signed(&reply, "ax", sample.accel[0]);
  Signed(&reply, "ay", sample.accel[1]);
  Signed(&reply, "az", sample.accel[2]);
  Unsigned(&reply, "accel_mg",
           (uint32_t)(sqrt(squares) * (double)kImuAccelMicroG / 1000.0 + 0.5));
  Emit(diag, &reply);
  ++work->samples;
  work->step = kImuReadStatus;
}

static void ImuDataTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (!work->active) {
    uint8_t tx[kDiagTransferCapacity] = {0};
    size_t size = 2;
    if (work->step < kImuSetupWrites) {
      tx[0] = kImuSetup[work->step][0];
      tx[1] = kImuSetup[work->step][1];
    } else if (work->step == kImuReadConfig) {
      size = 9;
      (void)Lsm6dsv16xMakeRead(kImuCtrl1, 8, tx, size);
    } else if (work->step == kImuReadStatus) {
      if (work->samples > 0U && now_ms - work->action_ms < kImuSamplePeriodMs) {
        return;
      }
      work->action_ms = now_ms;
      (void)Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xStatusReg, 1, tx, size);
    } else {
      size = (size_t)kLsm6dsv16xFrameSize;
      (void)Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xGyroReg, size - 1U, tx,
                               size);
    }
    if (!diag->backend.imu_start(now_ms, tx, size)) {
      Finish(diag, "FAIL", "spi_unavailable", kFaultImuTransfer);
      return;
    }
    work->size = (uint8_t)size;
    work->active = true;
    return;
  }
  const DiagBoardStatus status =
      diag->backend.imu_poll(now_ms, work->rx, work->size);
  if (status == kDiagBoardBusy) {
    return;
  }
  work->active = false;
  if (status != kDiagBoardDone) {
    const bool timeout = status == kDiagBoardTimeout;
    Finish(diag, "FAIL", timeout ? "timeout" : "spi_io",
           timeout ? kFaultImuTransferTimeout : kFaultImuTransfer);
    return;
  }
  if (work->step < kImuSetupWrites) {
    ++work->step;
  } else if (work->step == kImuReadConfig) {
    // rx[1 + n] holds register 0x10 + n.
    const uint8_t* const ctrl = &work->rx[1];
    if (ctrl[0] != 0x06U || ctrl[1] != 0x06U || (ctrl[2] & 0x44U) != 0x44U ||
        (ctrl[5] & 0x0fU) != 0x04U || (ctrl[7] & 0x03U) != 0x01U) {
      Finish(diag, "FAIL", "config_readback", kFaultImuReadback);
      return;
    }
    work->step = kImuReadStatus;
  } else if (work->step == kImuReadStatus) {
    work->status = work->rx[1];
    work->step = kImuReadData;
  } else {
    ImuDataSample(diag);
  }
}

static void OledStart(Diag* diag, uint32_t now_ms, uint8_t address,
                      const uint8_t* data, size_t size) {
  if (!diag->backend.i2c_start(now_ms, address, data, size)) {
    Finish(diag, "FAIL", "i2c_unavailable", kFaultNone);
    return;
  }
  diag->work.active = true;
}

static void OledDone(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  switch (work->phase) {
    case kOledProbe:
      work->address = kOledAddresses[work->index];
      work->phase = kOledInit;
      break;
    case kOledInit:
      work->phase = kOledFill;
      work->step = 0;
      break;
    case kOledFill:
      if (++work->step == kOledFillChunks) {
        work->phase = kOledOn;
      }
      break;
    case kOledOn:
      work->phase = kOledViews;
      work->samples = 0;
      break;
    default: {
      Reply reply = Sample(diag);
      Value(&reply, "address", "0x");
      Hex(&reply, work->address, 2);
      Value(&reply, "view", kOledViewNames[work->samples % 3U]);
      Emit(diag, &reply);
      ++work->samples;
      work->action_ms = now_ms;
      break;
    }
  }
}

static void OledTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (work->active) {
    const DiagBoardStatus status = diag->backend.i2c_poll(now_ms);
    if (status == kDiagBoardBusy) {
      return;
    }
    work->active = false;
    if (status == kDiagBoardNack && work->phase == kOledProbe) {
      if (++work->index >= sizeof(kOledAddresses)) {
        Finish(diag, "FAIL", "no_ack", kFaultNone);
      }
      return;
    }
    if (status != kDiagBoardDone) {
      Finish(diag, "FAIL",
             status == kDiagBoardTimeout ? "i2c_timeout"
             : status == kDiagBoardNack  ? "i2c_nack"
                                         : "i2c_io",
             kFaultNone);
      return;
    }
    OledDone(diag, now_ms);
    return;
  }
  switch (work->phase) {
    case kOledReset:
      if (now_ms - work->phase_ms < kOledResetMs) {
        return;
      }
      if (!diag->backend.set_output(kDiagSetDisplayReset, 1)) {
        Finish(diag, "FAIL", "output_refused", kFaultNone);
        return;
      }
      work->phase = kOledRelease;
      work->phase_ms = now_ms;
      return;
    case kOledRelease:
      if (now_ms - work->phase_ms >= kOledResetMs) {
        work->phase = kOledProbe;
      }
      return;
    case kOledProbe:
      OledStart(diag, now_ms, kOledAddresses[work->index], NULL, 0);
      return;
    case kOledInit:
      OledStart(diag, now_ms, work->address, kOledSetup, sizeof(kOledSetup));
      return;
    case kOledFill: {
      // Repeat an asymmetric 16-row pattern over the whole 128 x 64 RAM.
      uint8_t data[1 + kOledFillBytes] = {0x40};
      for (size_t i = 0; i < kOledFillBytes; ++i) {
        const size_t pixel_byte = work->step * kOledFillBytes + i;
        const size_t column = pixel_byte % 128U;
        const size_t tile_column = column % 32U;
        if ((pixel_byte / 128U) % 2U == 0U) {
          data[1 + i] = tile_column < sizeof(kOledTopLabel)
                            ? kOledTopLabel[tile_column]
                            : 0U;
        } else {
          data[1 + i] =
              (uint8_t)(0x80U | ((column / 8U) % 2U == 0U ? 0x3cU : 0U));
        }
      }
      OledStart(diag, now_ms, work->address, data, sizeof(data));
      return;
    }
    case kOledOn:
      OledStart(diag, now_ms, work->address, kOledDisplayOn,
                sizeof(kOledDisplayOn));
      return;
    default:
      if (work->samples > 0U && now_ms - work->action_ms < kOledViewMs) {
        return;
      }
      OledStart(diag, now_ms, work->address,
                kOledViewCommands[work->samples % 3U],
                sizeof(kOledViewCommands[0]));
      return;
  }
}

static void SignedCodes(Reply* reply, const char* name, const int16_t* values,
                        size_t count) {
  Value(reply, name, "");
  for (size_t i = 0; i < count; ++i) {
    if (i > 0U) {
      Append(reply, ",");
    }
    if (values[i] < 0) {
      Append(reply, "-");
      Number(reply, (uint32_t)(-(int32_t)values[i]));
    } else {
      Number(reply, (uint32_t)values[i]);
    }
  }
}

static uint8_t MotorSide(const Diag* diag) {
  return (diag->active_test == kTestMotorLeft ||
          diag->active_test >= kTestMotorZeroLeft)
             ? (uint8_t)kDiagDriverLeft
             : (uint8_t)kDiagDriverRight;
}

static int32_t CurrentMa(uint16_t code, uint16_t offset) {
  const int64_t delta = (int64_t)code - (int64_t)offset;
  return (int32_t)(delta * (int64_t)kAdcFullScaleMv * 1000 /
                   ((int64_t)kAdcFullScaleCode * kCsaMvPerA));
}

static void MotorConfigure(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  if (now_ms - work->phase_ms < kDriverWakeMs) {
    return;
  }
  const MotorFrame* const frame = &kMotorFrames[work->step];
  const uint8_t side = MotorSide(diag);
  const uint8_t target = frame->other ? (uint8_t)(1U - side) : side;
  const uint16_t command = frame->write
                               ? Drv8316MakeWrite(frame->address, frame->data)
                               : Drv8316MakeRead(frame->address);
  uint16_t response = 0;
  if (!diag->backend.driver_transfer(target, command, &response)) {
    Finish(diag, "FAIL", "spi_io", kFaultFocDriver);
    return;
  }
  const uint8_t data = (uint8_t)(response & 0xffU);
  bool valid = OutputIcAllowed((uint8_t)(response >> 8));
  if (frame->check == kCheckReadback) {
    valid = valid && data == frame->data;
  } else if (frame->check == kCheckCleared) {
    valid = valid && !OutputStatusFaulted(frame->address, data);
  } else if (frame->check == kCheckNpor) {
    valid = valid && (data & kDrv8316NoPowerOnReset) != 0;
  }
  if (!valid) {
    Finish(diag, "FAIL", "drv_config", kFaultFocDriver);
    return;
  }
  if (++work->step < kMotorConfigFrames) {
    return;
  }
  work->motor.stage = kMotorStageOffsets;
  work->index = 0;
  work->samples = 0;
  if (ZeroPreparation(diag->active_test)) {
    work->phase_ms = now_ms;
    return;
  }
  work->motor.zero_started_us = diag->backend.motor_now_us();
  work->motor.last_clock_us = work->motor.zero_started_us;
  work->motor.clock_seen = true;
}

static bool MotorClock(Diag* diag, uint32_t* now_us) {
  DiagMotorWork* motor = &diag->work.motor;
  *now_us = diag->backend.motor_now_us();
  if (motor->clock_seen &&
      *now_us - motor->last_clock_us >= UINT32_C(0x80000000)) {
    Finish(diag, "FAIL", "current_clock", kFaultFocTiming);
    return false;
  }
  motor->clock_seen = true;
  motor->last_clock_us = *now_us;
  return true;
}
static bool ReadMotorFrame(Diag* diag, uint32_t now_us,
                           DiagMotorCurrentFrame* frame) {
  DiagMotorWork* motor = &diag->work.motor;
  const uint32_t hold = now_us - motor->last_current_us;
  if (motor->have_current && hold > motor->maximum_hold_us) {
    motor->maximum_hold_us = hold;
  }
  // Check before reading a newly available frame: recovery after an already
  // exceeded continuous deadline must not erase that unmonitored interval.
  if (motor->have_current && hold >= diag->backend.current_hold_limit_us) {
    Increment(&motor->deadline_misses);
    Finish(diag, "FAIL", "current_deadline", kFaultFocSample);
    return false;
  }
  const bool available = diag->backend.motor_read_frame(MotorSide(diag), frame);
  // The producer may acquire during the callback. Compare capture against a
  // later clock reading, and account for time spent reading before refreshing.
  if (!MotorClock(diag, &now_us)) {
    return false;
  }
  const uint32_t read_hold = now_us - motor->last_current_us;
  if (motor->have_current && read_hold > motor->maximum_hold_us) {
    motor->maximum_hold_us = read_hold;
  }
  if (motor->have_current && read_hold >= diag->backend.current_hold_limit_us) {
    Increment(&motor->deadline_misses);
    Finish(diag, "FAIL", "current_deadline", kFaultFocSample);
    return false;
  }
  bool valid =
      available && frame->valid_mask == 7 &&
      now_us - frame->captured_us < diag->backend.current_hold_limit_us;
  if (valid && motor->have_current) {
    const uint32_t generation =
        frame->generation - motor->last_current_generation;
    const uint32_t elapsed = frame->captured_us - motor->last_capture_us;
    valid = generation != 0 && generation < UINT32_C(0x80000000) &&
            elapsed != 0 && elapsed < UINT32_C(0x80000000);
  }
  for (size_t i = 0; i < 3; ++i) {
    valid = valid && frame->codes[i] <= 4095;
  }
  if (!valid) {
    Increment(&motor->missing_frames);
    Increment(&motor->consecutive_missing);
    if (!motor->have_current) {
      Finish(diag, "FAIL", "current_unavailable", kFaultFocSample);
    }
    return false;
  }
  motor->have_current = true;
  motor->last_current_us = now_us;
  motor->last_capture_us = frame->captured_us;
  motor->last_current_generation = frame->generation;
  motor->consecutive_missing = 0;
  return true;
}

// Zero-current offsets require an enabled, settled, backend-certified zero
// vector and coherent fresh phase frames. All-FET-off SO readings are not used.
static void MotorOffsets(Diag* diag, uint32_t now_ms) {
  const uint8_t side = MotorSide(diag);
  const size_t first = 1U + side * 3U;
  const DiagAnalogChannel channels[4] = {
      kDiagAnalogBattery, kCurrentChannels[first], kCurrentChannels[first + 1U],
      kCurrentChannels[first + 2U]};
  DiagWork* const work = &diag->work;
  DiagMotorWork* const motor = &work->motor;
  uint32_t now_us;
  if (!MotorClock(diag, &now_us)) {
    return;
  }
  if (!motor->zero_ready) {
    if (now_us - motor->zero_started_us >=
        diag->backend.current_hold_limit_us) {
      Finish(diag, "FAIL", "zero_vector_timeout", kFaultFocSample);
      return;
    }
    const DiagBoardStatus status = diag->backend.motor_zero_prepare(side);
    if (status == kDiagBoardBusy) {
      return;
    }
    if (status != kDiagBoardDone) {
      Finish(diag, "NOT_SUPPORTED", "zero_vector_contract", kFaultNone);
      return;
    }
    motor->zero_ready = true;
  }
  DiagBoardInputs zero_inputs = {0};
  diag->backend.read_inputs(&zero_inputs);
  if (!(side == kDiagDriverLeft ? zero_inputs.fault_left_high
                                : zero_inputs.fault_right_high)) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  DiagMotorCurrentFrame frame = {0};
  if (!ReadMotorFrame(diag, now_us, &frame)) {
    return;
  }
  uint16_t battery;
  if (!diag->backend.read_analog(kDiagAnalogBattery, &battery)) {
    Finish(diag, "FAIL", "adc_io", kFaultFocSample);
    return;
  }
  work->sum[kDiagAnalogBattery] += battery;
  for (size_t k = 0; k < 3; ++k) {
    work->sum[channels[k + 1]] += frame.codes[k];
  }
  if (++work->samples < kMotorOffsetRounds) {
    return;
  }
  motor->vbat_mv = BatteryMv(Mean(work, kDiagAnalogBattery));
  bool centered = true;
  for (size_t k = 0; k < 3U; ++k) {
    motor->offset[k] = Mean(work, channels[1U + k]);
    const int32_t error = (int32_t)motor->offset[k] - kCurrentZeroCode;
    centered =
        centered && error >= -kCurrentZeroWindow && error <= kCurrentZeroWindow;
  }
  if (motor->vbat_mv < kBatteryMinMv || motor->vbat_mv > kBatteryMaxMv) {
    Finish(diag, "FAIL", "motor_supply", kFaultFocBus);
    return;
  }
  if (!centered) {
    Finish(diag, "FAIL", "zero_out_of_range", kFaultFocSample);
    return;
  }
  const uint32_t amplitude =
      kMotorTargetMa * kMotorPhaseMilliohm / 1000U * 10000U / motor->vbat_mv;
  motor->amplitude =
      (uint16_t)(amplitude < kMotorMaxAmplitude ? amplitude
                                                : kMotorMaxAmplitude);
  Reply reply = Sample(diag);
  Value(&reply, "stage", "ready");
  Unsigned(&reply, "vbat_mv", motor->vbat_mv);
  Codes(&reply, "offset", motor->offset, 3);
  Unsigned(&reply, "amplitude", motor->amplitude);
  Emit(diag, &reply);
  if (!diag->backend.motor_start(side)) {
    Finish(diag, "FAIL", "start_refused", kFaultFocDriver);
    return;
  }
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  motor->hall_last =
      side == kDiagDriverLeft ? inputs.hall_left : inputs.hall_right;
  motor->hall_seen = (uint8_t)(1U << (motor->hall_last & 7U));
  motor->last_encoder =
      side == kDiagDriverLeft ? inputs.encoder_left : inputs.encoder_right;
  motor->stage = kMotorStageDrive;
  work->phase_ms = now_ms;
  work->active = false;
}

// Sinusoidal phase duties for elapsed drive time t (1/10000 of the period).
static void MotorDuty(uint32_t t, uint16_t full, uint16_t duty[3]) {
  const uint32_t forward_end = kMotorAlignMs + kMotorSweepMs;
  const uint32_t reverse_end = forward_end + kMotorSweepMs;
  double amplitude = (double)full;
  double turns = 0.0;
  if (t < kMotorAlignMs) {
    amplitude = (double)full * (double)t / (double)kMotorAlignMs;
  } else if (t < forward_end) {
    turns = kMotorElectricalHz * (double)(t - kMotorAlignMs) / 1000.0;
  } else if (t < reverse_end) {
    turns = kMotorElectricalHz * (double)(reverse_end - t) / 1000.0;
  } else {
    amplitude = (double)full * (double)(reverse_end + kMotorRampDownMs - t) /
                (double)kMotorRampDownMs;
  }
  const double angle = kTwoPi * turns;
  for (size_t k = 0; k < 3U; ++k) {
    const double value =
        5000.0 + amplitude * sin(angle - kTwoPi * (double)k / 3.0);
    duty[k] = (uint16_t)lround(value);
  }
}

static void MotorTrack(DiagMotorWork* motor, uint8_t hall, uint16_t encoder,
                       uint32_t t) {
  motor->encoder += EncoderDelta(encoder, motor->last_encoder);
  motor->last_encoder = encoder;
  const uint32_t forward_end = kMotorAlignMs + kMotorSweepMs;
  const uint8_t segment = t < kMotorAlignMs                 ? 0U
                          : t < forward_end                 ? 1U
                          : t < forward_end + kMotorSweepMs ? 2U
                                                            : 3U;
  while (motor->segment < segment) {
    ++motor->segment;
    if (motor->segment == 1U) {
      motor->sweep_start = motor->encoder;
    } else if (motor->segment == 2U) {
      motor->encoder_forward = motor->encoder - motor->sweep_start;
      motor->sweep_start = motor->encoder;
    } else {
      motor->encoder_reverse = motor->encoder - motor->sweep_start;
    }
  }
  motor->hall_seen = (uint8_t)(motor->hall_seen | (1U << (hall & 7U)));
  if (hall == motor->hall_last) {
    return;
  }
  const int32_t from = kHallPosition[motor->hall_last & 7U];
  const int32_t to = kHallPosition[hall & 7U];
  motor->hall_last = hall;
  if (from < 0 || to < 0 || segment == 0U || segment == 3U) {
    return;
  }
  const int32_t step = (to - from + 6) % 6;
  if (step == 1) {
    ++motor->hall_net[segment - 1U];
  } else if (step == 5) {
    --motor->hall_net[segment - 1U];
  } else {
    ++motor->hall_jumps;
  }
}

static bool HallSweepsValid(const DiagMotorWork* motor) {
  const int32_t forward = motor->hall_net[0];
  const int32_t reverse = motor->hall_net[1];
  const int32_t forward_steps = forward < 0 ? -forward : forward;
  const int32_t reverse_steps = reverse < 0 ? -reverse : reverse;
  return motor->hall_jumps == 0U && forward_steps >= kHallStepsMin &&
         forward_steps <= kHallStepsMax && reverse_steps >= kHallStepsMin &&
         reverse_steps <= kHallStepsMax && (forward > 0) != (reverse > 0);
}

static bool EncoderSweepsValid(const DiagMotorWork* motor) {
  const int32_t forward = motor->encoder_forward;
  const int32_t reverse = motor->encoder_reverse;
  const int32_t forward_counts = forward < 0 ? -forward : forward;
  const int32_t reverse_counts = reverse < 0 ? -reverse : reverse;
  return forward_counts >= kMotorMinCounts && (forward > 0) != (reverse > 0) &&
         reverse_counts * 10 >= forward_counts * 7 &&
         reverse_counts * 10 <= forward_counts * 13;
}

static void FinishMotor(Diag* diag) {
  const DiagMotorWork* const motor = &diag->work.motor;
  const int32_t forward = motor->encoder_forward < 0 ? -motor->encoder_forward
                                                     : motor->encoder_forward;
  const uint32_t mean_sum = motor->current_samples == 0U
                                ? 0U
                                : motor->sum_ma_total / motor->current_samples;
  const int32_t pole_pairs =
      forward == 0
          ? 0
          : (kMotorSweepTurns * kEncoderCountsPerTurn + forward / 2) / forward;
  Reply reply = Sample(diag);
  Value(&reply, "stage", "summary");
  Value(&reply, "hall_seen", "0x");
  Hex(&reply, motor->hall_seen, 2);
  Signed(&reply, "hall_forward", motor->hall_net[0]);
  Signed(&reply, "hall_reverse", motor->hall_net[1]);
  Unsigned(&reply, "hall_jumps", motor->hall_jumps);
  Signed(&reply, "enc_forward", motor->encoder_forward);
  Signed(&reply, "enc_reverse", motor->encoder_reverse);
  Signed(&reply, "pole_pairs", pole_pairs);
  Codes(&reply, "peak_ma", motor->peak_ma, 3);
  Unsigned(&reply, "sum_ma", mean_sum);
  Unsigned(&reply, "samples", motor->current_samples);
  Emit(diag, &reply);
  bool peaks = motor->current_samples > 0U;
  for (size_t k = 0; k < 3U; ++k) {
    peaks = peaks && motor->peak_ma[k] >= kMotorMinPeakMa;
  }
  const char* failure = NULL;
  uint16_t fault = kFaultEncoder;
  if ((motor->hall_seen & kHallInvalidStates) != 0U) {
    failure = "hall_invalid";
  } else if (motor->hall_seen != kHallValidStates) {
    failure = "hall_states";
  } else if (!HallSweepsValid(motor)) {
    failure = "hall_sequence";
  } else if (!EncoderSweepsValid(motor)) {
    failure = "encoder";
  } else if (!peaks) {
    failure = "no_current";
    fault = kFaultFocSample;
  } else if (mean_sum > kMotorMaxSumMa) {
    failure = "current_sum";
    fault = kFaultFocSample;
  }
  Finish(diag, failure == NULL ? "PASS" : "FAIL",
         failure == NULL ? "rotation" : failure,
         failure == NULL ? kFaultNone : fault);
}

static void MotorDrive(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  DiagMotorWork* const motor = &work->motor;
  const uint8_t side = MotorSide(diag);
  const uint32_t t = now_ms - work->phase_ms;
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  if (!(side == kDiagDriverLeft ? inputs.fault_left_high
                                : inputs.fault_right_high)) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  uint32_t now_us;
  if (!MotorClock(diag, &now_us)) {
    return;
  }
  DiagMotorCurrentFrame frame = {0};
  if (!ReadMotorFrame(diag, now_us, &frame)) {
    return;
  }
  {
    const uint16_t* codes = frame.codes;
    int32_t sum = 0;
    for (size_t k = 0; k < 3U; ++k) {
      const int32_t ma = CurrentMa(codes[k], motor->offset[k]);
      const int32_t magnitude = ma < 0 ? -ma : ma;
      if (magnitude > kMotorTripMa) {
        Finish(diag, "FAIL", "overcurrent", kFaultFocOvercurrent);
        return;
      }
      if (magnitude > motor->peak_ma[k]) {
        motor->peak_ma[k] = (uint16_t)magnitude;
      }
      motor->last_ma[k] = (int16_t)ma;
      sum += ma;
    }
    motor->sum_ma_total += (uint32_t)(sum < 0 ? -sum : sum);
    Increment(&motor->current_samples);
  }
  // No fresh coherent current frame means no new duty at all. Confirmed
  // overcurrent is checked above before a new voltage vector can be applied.
  if (!work->active || now_ms != work->action_ms) {
    work->active = true;
    work->action_ms = now_ms;
    if (t >= kMotorAlignMs + 2U * kMotorSweepMs + kMotorRampDownMs) {
      FinishMotor(diag);
      return;
    }
    uint16_t duty[3];
    MotorDuty(t, motor->amplitude, duty);
    if (!diag->backend.motor_set_duty(side, duty)) {
      Finish(diag, "FAIL", "drive_refused", kFaultFocDriver);
      return;
    }
  }
  diag->backend.read_inputs(&inputs);
  if (!(side == kDiagDriverLeft ? inputs.fault_left_high
                                : inputs.fault_right_high)) {
    Finish(diag, "FAIL", "driver_fault", kFaultFocDriver);
    return;
  }
  MotorTrack(
      motor, side == kDiagDriverLeft ? inputs.hall_left : inputs.hall_right,
      side == kDiagDriverLeft ? inputs.encoder_left : inputs.encoder_right, t);
  if (now_ms - diag->last_sample_ms >= kMotorSamplePeriodMs) {
    diag->last_sample_ms = now_ms;
    Reply reply = Sample(diag);
    Unsigned(&reply, "t_ms", t);
    Unsigned(&reply, "hall", motor->hall_last);
    Signed(&reply, "encoder", motor->encoder);
    SignedCodes(&reply, "current_ma", motor->last_ma, 3);
    Unsigned(&reply, "missing_frames", motor->missing_frames);
    Unsigned(&reply, "consecutive_missing", motor->consecutive_missing);
    Unsigned(&reply, "max_hold_us", motor->maximum_hold_us);
    Unsigned(&reply, "deadline_misses", motor->deadline_misses);
    Emit(diag, &reply);
  }
}

static void MotorTest(Diag* diag, uint32_t now_ms) {
  switch (diag->work.motor.stage) {
    case kMotorStageConfig:
      MotorConfigure(diag, now_ms);
      break;
    case kMotorStageOffsets:
      MotorOffsets(diag, now_ms);
      break;
    default:
      MotorDrive(diag, now_ms);
      break;
  }
}

static void LimitedSummary(Diag* diag, const char* stage) {
  Reply reply = Sample(diag);
  Value(&reply, "stage", stage);
  Unsigned(&reply, "samples", diag->work.limited.samples);
  Unsigned(&reply, "frames", diag->work.limited.frames);
  Unsigned(&reply, "max_interval_us", diag->work.limited.max_interval_us);
  Codes(&reply, "peak_ma", diag->work.limited.peak_ma, 3);
  Signed(&reply, "encoder", diag->work.motor.encoder);
  Value(&reply, "hall_seen", "0x");
  Hex(&reply, diag->work.motor.hall_seen, 2);
  Emit(diag, &reply);
}
static void LimitedPwmTest(Diag* diag, uint32_t now_ms) {
  DiagWork* const work = &diag->work;
  const bool probe = work->limited.stage == kLimitedProbe;
  const uint32_t elapsed =
      now_ms - (probe ? work->limited.started_ms : work->limited.drive_ms);
  if ((probe && elapsed >= kProbeMaxMs) ||
      now_ms - work->limited.started_ms >= kLimitedTotalUs / 1000U) {
    Finish(diag, "FAIL", probe ? "pwm_probe_timeout" : "pwm_total_timeout",
           kFaultFocTiming);
    return;
  }
  DiagBoardPwmObservation frame = {0};
  const DiagBoardStatus status = diag->backend.pwm_observe_poll(&frame);
  if (status == kDiagBoardBusy) {
    return;
  }
  if (status != kDiagBoardDone) {
    diag->backend.safe();
    Reply reply = Sample(diag);
    Value(&reply, "stage", "pwm_fault");
    Unsigned(&reply, "backend_fault", frame.fault_reason);
    Emit(diag, &reply);
    Finish(diag, "FAIL", "pwm_acquisition", kFaultFocSample);
    return;
  }
  const uint32_t now_us = diag->backend.observe_now_us();
  const uint32_t generation = frame.generation - work->limited.generation;
  const uint32_t interval = frame.captured_us - work->limited.capture_us;
  bool valid = frame.valid_mask == 7 && frame.fault_reason == 0 &&
               now_us - frame.captured_us < kLimitedFreshUs &&
               frame.completed_us - frame.captured_us < kLimitedFreshUs &&
               frame.maximum_interval_us < kLimitedFreshUs;
  if (work->limited.samples != 0) {
    valid = valid && generation != 0 && generation < UINT32_C(0x80000000) &&
            interval != 0 && interval < UINT32_C(0x80000000);
  }
  for (size_t k = 0; k < 3; ++k) {
    valid = valid && frame.codes[k] <= 4095;
  }
  if (!valid) {
    Finish(diag, "FAIL", "pwm_frame", kFaultFocSample);
    return;
  }
  work->limited.generation = frame.generation;
  work->limited.capture_us = frame.captured_us;
  work->limited.frames = frame.frames;
  work->limited.max_interval_us = frame.maximum_interval_us;
  ++work->limited.samples;
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  if (!(OutputSide(diag) == kDiagDriverLeft ? inputs.fault_left_high
                                            : inputs.fault_right_high)) {
    Finish(diag, "FAIL", "nfault", kFaultFocDriver);
    return;
  }
  int32_t sum = 0;
  for (size_t k = 0; k < 3; ++k) {
    const int32_t ma = CurrentMa(frame.codes[k], work->motor.offset[k]);
    const uint32_t magnitude = (uint32_t)(ma < 0 ? -ma : ma);
    if (magnitude > (uint32_t)kLimitedTripMa) {
      Finish(diag, "FAIL", "overcurrent", kFaultFocOvercurrent);
      return;
    }
    if (magnitude > work->limited.peak_ma[k]) {
      work->limited.peak_ma[k] = (uint16_t)magnitude;
    }
    sum += ma;
  }
  if (!probe &&
      (sum > (int32_t)kMotorMaxSumMa || sum < -(int32_t)kMotorMaxSumMa)) {
    Finish(diag, "FAIL", "current_sum", kFaultFocSample);
    return;
  }
  if (probe) {
    for (size_t k = 0; k < 3; ++k) {
      work->limited.sum[k] += frame.codes[k];
      if (frame.codes[k] < work->limited.low[k]) {
        work->limited.low[k] = frame.codes[k];
      }
      if (frame.codes[k] > work->limited.high[k]) {
        work->limited.high[k] = frame.codes[k];
      }
    }
    if (elapsed < kProbeMinMs || work->limited.samples < kProbeMinFrames) {
      return;
    }
    uint16_t mean[3];
    bool matched = true;
    for (size_t k = 0; k < 3; ++k) {
      mean[k] = (uint16_t)(work->limited.sum[k] / work->limited.samples);
      const int32_t delta = (int32_t)mean[k] - work->motor.offset[k];
      matched =
          matched && delta >= -kProbeOffsetDelta && delta <= kProbeOffsetDelta;
    }
    if (!matched || (diag->active_test == kTestMotorProbeRight ||
                     diag->active_test == kTestMotorProbeLeft)) {
      diag->backend.safe();
    }
    Reply reply = Sample(diag);
    Value(&reply, "stage", "pwm_zero");
    Codes(&reply, "mean", mean, 3);
    Codes(&reply, "min", work->limited.low, 3);
    Codes(&reply, "max", work->limited.high, 3);
    Unsigned(&reply, "samples", work->limited.samples);
    Unsigned(&reply, "max_interval_us", frame.maximum_interval_us);
    Emit(diag, &reply);
    if (!matched || (diag->active_test == kTestMotorProbeRight ||
                     diag->active_test == kTestMotorProbeLeft)) {
      Finish(diag, matched ? "OBSERVE" : "FAIL",
             matched ? "pwm_probe_only" : "pwm_zero_mismatch",
             matched ? kFaultNone : kFaultFocSample);
      return;
    }
    memcpy(work->motor.offset, mean, sizeof(mean));
    if (!diag->backend.set_output(kDiagSetBuzzerHz, kLimitedBeepHz)) {
      Finish(diag, "FAIL", "buzzer_refused", kFaultNone);
      return;
    }
    work->limited.stage = kLimitedBeep;
    work->limited.drive_ms = now_ms;
    work->action_ms = now_ms - 1U;
    work->motor.last_encoder =
        (OutputSide(diag) == kDiagDriverLeft ? inputs.encoder_left
                                             : inputs.encoder_right);
    work->motor.hall_seen =
        (uint8_t)(1U << ((OutputSide(diag) == kDiagDriverLeft
                              ? inputs.hall_left
                              : inputs.hall_right) &
                         7U));
    const uint32_t amplitude = kLimitedTargetMa * kMotorPhaseMilliohm / 1000U *
                               10000U / work->motor.vbat_mv;
    work->motor.amplitude = (uint16_t)(amplitude < 500U ? amplitude : 500U);
    reply = Sample(diag);
    Value(&reply, "stage", "start_beep");
    Unsigned(&reply, "amplitude", work->motor.amplitude);
    Unsigned(&reply, "target_ma", kLimitedTargetMa);
    Unsigned(&reply, "duration_ms",
             kLimitedAlignMs + kLimitedSweepMs + kLimitedRampMs);
    Unsigned(&reply, "beep_ms", kLimitedBeepMs);
    Emit(diag, &reply);
    return;
  }
  // Keep all three duties equal during the cue, while the same current/fault
  // checks above remain active. Start the motion clock only after silencing.
  if (work->limited.stage == kLimitedBeep) {
    if (elapsed >= kLimitedBeepMs) {
      if (!diag->backend.set_output(kDiagSetBuzzerHz, 0)) {
        Finish(diag, "FAIL", "buzzer_refused", kFaultNone);
        return;
      }
      work->limited.stage = kLimitedDrive;
      work->limited.drive_ms = now_ms;
      work->motor.last_encoder =
          (OutputSide(diag) == kDiagDriverLeft ? inputs.encoder_left
                                               : inputs.encoder_right);
      work->action_ms = now_ms - 1U;
    }
    return;
  }
  work->motor.encoder +=
      EncoderDelta((OutputSide(diag) == kDiagDriverLeft ? inputs.encoder_left
                                                        : inputs.encoder_right),
                   work->motor.last_encoder);
  work->motor.last_encoder =
      (OutputSide(diag) == kDiagDriverLeft ? inputs.encoder_left
                                           : inputs.encoder_right);
  work->motor.hall_seen |= (uint8_t)(1U << ((OutputSide(diag) == kDiagDriverLeft
                                                 ? inputs.hall_left
                                                 : inputs.hall_right) &
                                            7U));
  if ((OutputSide(diag) == kDiagDriverLeft ? inputs.hall_left
                                           : inputs.hall_right) == 0 ||
      (OutputSide(diag) == kDiagDriverLeft ? inputs.hall_left
                                           : inputs.hall_right) == 7) {
    Finish(diag, "FAIL", "hall_invalid", kFaultEncoder);
    return;
  }
  // Even the final poll must inspect a fresh frame and nFAULT before an
  // ordinary completion; a newly latched fault cannot become OBSERVE.
  if (elapsed >= kLimitedAlignMs + kLimitedSweepMs + kLimitedRampMs) {
    diag->backend.safe();
    LimitedSummary(diag, "summary");
    Finish(diag, "OBSERVE", "limited_spin_only", kFaultNone);
    return;
  }
  if (now_ms == work->action_ms) {
    return;
  }
  work->action_ms = now_ms;
  double amplitude = work->motor.amplitude;
  double turns = 0;
  if (elapsed < kLimitedAlignMs) {
    amplitude *= (double)elapsed / kLimitedAlignMs;
  } else if (elapsed < kLimitedAlignMs + kLimitedSweepMs) {
    turns = kMotorElectricalHz * (double)(elapsed - kLimitedAlignMs) / 1000.0;
  } else {
    turns = kMotorElectricalHz * (double)kLimitedSweepMs / 1000.0;
    amplitude *=
        (double)(kLimitedAlignMs + kLimitedSweepMs + kLimitedRampMs - elapsed) /
        kLimitedRampMs;
  }
  uint16_t duty[3];
  for (size_t k = 0; k < 3; ++k) {
    duty[k] = (uint16_t)lround(
        5000.0 + amplitude * sin(kTwoPi * turns - kTwoPi * (double)k / 3.0));
  }
  if (!diag->backend.pwm_observe_duty(duty)) {
    Finish(diag, "FAIL", "pwm_duty_refused", kFaultFocSample);
    return;
  }
  if (now_ms - diag->last_sample_ms >= kMotorSamplePeriodMs) {
    diag->last_sample_ms = now_ms;
    LimitedSummary(diag, "limited_drive");
  }
}

// Raw static zero observation: timestamps bound software conversions only.
// Completion shuts down; this path never calls MotorStart or MotorOffsets.
static void MotorZeroTest(Diag* diag, uint32_t now_ms) {
  DiagWork* work = &diag->work;
  if (work->limited.stage != 0) {
    LimitedPwmTest(diag, now_ms);
    return;
  }
  if (work->motor.stage == kMotorStageConfig) {
    MotorConfigure(diag, now_ms);
    return;
  }
  if (!work->zero.started) {
    uint16_t battery = 0;
    if (!diag->backend.read_analog(kDiagAnalogBattery, &battery) ||
        battery > 4095) {
      Finish(diag, "FAIL", "adc_io", kFaultFocSample);
      return;
    }
    work->motor.vbat_mv = BatteryMv(battery);
    if (work->motor.vbat_mv < kBatteryMinMv ||
        work->motor.vbat_mv > kBatteryMaxMv) {
      Finish(diag, "FAIL", "motor_supply", kFaultFocBus);
      return;
    }
    if (!diag->backend.zero_observe_start(OutputSide(diag))) {
      Finish(diag, "FAIL", "zero_start_refused", kFaultFocDriver);
      return;
    }
    work->zero.started = true;
    work->zero.enabled_ms = now_ms;
    work->phase_ms = now_ms;
    work->step = 0;
    work->output.stage = kOutputVerify;
    for (size_t k = 0; k < 3; ++k) {
      work->zero.low[k] = UINT16_MAX;
    }
    work->zero.min_interval_us = UINT32_MAX;
    return;
  }
  // The absolute enable deadline includes both verification passes and the
  // one permitted generic-fault clear. Clearing never extends this window.
  if (now_ms - work->zero.enabled_ms >= kZeroObserveLimitUs / 1000U) {
    Finish(diag, "FAIL", "zero_timeout", kFaultFocTiming);
    return;
  }
  if (work->output.stage == kOutputVerify) {
    OutputVerify(diag, now_ms);
    return;
  }
  DiagBoardInputs inputs = {0};
  diag->backend.read_inputs(&inputs);
  if (!(OutputSide(diag) == kDiagDriverLeft ? inputs.fault_left_high
                                            : inputs.fault_right_high)) {
    Finish(diag, "FAIL", "nfault", kFaultFocDriver);
    return;
  }
  if (now_ms - work->zero.enabled_ms < kCurrentSettleMs) {
    return;
  }
  DiagBoardZeroObservation frame = {0};
  const DiagBoardStatus status = diag->backend.zero_observe_poll(&frame);
  if (status == kDiagBoardBusy) {
    return;
  }
  if (status != kDiagBoardDone) {
    Finish(diag, "FAIL", "zero_adc", kFaultFocSample);
    return;
  }
  const uint32_t conversion = frame.completed_us - frame.started_us;
  const uint32_t interval = frame.started_us - work->zero.last_us;
  const uint32_t generation = frame.generation - work->zero.generation;
  bool valid = conversion < UINT32_C(0x80000000) &&
               frame.started_us - frame.enabled_us >= kZeroObserveDelayUs &&
               frame.completed_us - frame.enabled_us < kZeroObserveLimitUs;
  if (work->samples != 0) {
    valid = valid && generation != 0 && generation < UINT32_C(0x80000000) &&
            interval != 0 && interval < UINT32_C(0x80000000);
  }
  for (size_t k = 0; k < 3; ++k) {
    valid = valid && frame.codes[k] <= 4095;
  }
  if (!valid) {
    Finish(diag, "FAIL", "zero_frame", kFaultFocSample);
    return;
  }
  if (work->samples == 0) {
    work->zero.first_us = frame.started_us;
  } else {
    if (interval < work->zero.min_interval_us) {
      work->zero.min_interval_us = interval;
    }
    if (interval > work->zero.max_interval_us) {
      work->zero.max_interval_us = interval;
    }
  }
  work->zero.last_us = frame.started_us;
  work->zero.generation = frame.generation;
  if (conversion > work->zero.max_conversion_us) {
    work->zero.max_conversion_us = conversion;
  }
  for (size_t k = 0; k < 3; ++k) {
    work->zero.sum[k] += frame.codes[k];
    if (frame.codes[k] < work->zero.low[k]) {
      work->zero.low[k] = frame.codes[k];
    }
    if (frame.codes[k] > work->zero.high[k]) {
      work->zero.high[k] = frame.codes[k];
    }
  }
  if (++work->samples < kZeroObserveRounds) {
    return;
  }
  uint16_t mean[3];
  bool centered = true;
  for (size_t k = 0; k < 3; ++k) {
    mean[k] = (uint16_t)(work->zero.sum[k] / work->samples);
    centered = centered && mean[k] >= kCurrentZeroCode - kCurrentZeroWindow &&
               mean[k] <= kCurrentZeroCode + kCurrentZeroWindow;
  }
  // A limited PWM command consumes its own arm and repeats both zero checks.
  // Ordinary zero observation always shuts down here.
  if (!LimitedPwm(diag->active_test) || !centered) {
    diag->backend.safe();
  }
  Reply reply = Sample(diag);
  Value(&reply, "stage", "raw_zero");
  Codes(&reply, "mean", mean, 3);
  Codes(&reply, "min", work->zero.low, 3);
  Codes(&reply, "max", work->zero.high, 3);
  Unsigned(&reply, "samples", work->samples);
  Unsigned(&reply, "vbat_mv", work->motor.vbat_mv);
  Emit(diag, &reply);
  reply = Sample(diag);
  Value(&reply, "stage", "timing");
  Unsigned(&reply, "span_us", work->zero.last_us - work->zero.first_us);
  Unsigned(&reply, "min_interval_us", work->zero.min_interval_us);
  Unsigned(&reply, "max_interval_us", work->zero.max_interval_us);
  Unsigned(&reply, "max_conversion_us", work->zero.max_conversion_us);
  Value(&reply, "rotation",
        LimitedPwm(diag->active_test) ? "pending_probe" : "not_authorized");
  Emit(diag, &reply);
  if (centered && LimitedPwm(diag->active_test)) {
    memcpy(work->motor.offset, mean, sizeof(mean));
    if (!diag->backend.pwm_observe_start(
            OutputSide(diag), mean,
            (diag->active_test == kTestMotorSpinRight ||
             diag->active_test == kTestMotorSpinLeft)
                ? kLimitedTotalUs
                : kProbeMaxMs * 1000U)) {
      Finish(diag, "FAIL", "pwm_start_refused", kFaultFocDriver);
      return;
    }
    work->limited.stage = kLimitedProbe;
    work->limited.started_ms = now_ms;
    work->action_ms = now_ms;
    for (size_t k = 0; k < 3; ++k) {
      work->limited.low[k] = UINT16_MAX;
    }
    return;
  }
  Finish(diag, centered ? "OBSERVE" : "FAIL",
         centered ? "raw_zero_only" : "zero_out_of_range",
         centered ? kFaultNone : kFaultFocSample);
}

static void BuzzerTest(Diag* diag, uint32_t now_ms, uint32_t elapsed_ms) {
  DiagWork* const work = &diag->work;
  const uint32_t slot = elapsed_ms / kBuzzerSlotMs;
  const uint32_t hz = elapsed_ms % kBuzzerSlotMs < kBuzzerToneMs
                          ? kBuzzerTonesHz[slot % 3U]
                          : 0U;
  if (!work->active || hz != work->offset) {
    if (!diag->backend.set_output(kDiagSetBuzzerHz, hz)) {
      Finish(diag, "FAIL", "output_refused", kFaultNone);
      return;
    }
    work->offset = hz;
    work->active = true;
  }
  if (now_ms - diag->last_sample_ms >= kSamplePeriodMs) {
    diag->last_sample_ms = now_ms;
    Reply reply = Sample(diag);
    Unsigned(&reply, "frequency_hz", work->offset);
    Emit(diag, &reply);
  }
}

void DiagPoll(Diag* diag, uint32_t now_ms) {
  if (diag == NULL || !diag->initialized || diag->active_test == 0U) {
    return;
  }
  const uint32_t gap_ms = now_ms - diag->last_poll_ms;
  const uint32_t elapsed_ms = now_ms - diag->started_ms;
  if (gap_ms >= UINT32_C(0x80000000)) {
    Finish(diag, "FAIL", "clock", kFaultUnknown);
    return;
  }
  diag->last_poll_ms = now_ms;
  if (gap_ms > diag->max_gap_ms) {
    diag->max_gap_ms = gap_ms;
  }
  Increment(&diag->polls);
  DiagBoardInfo info = {0};
  diag->backend.read_info(&info);
  if ((info.outputs & ~kCases[diag->active_test].outputs) != 0U) {
    Finish(diag, "FAIL", "unsafe_outputs", kFaultFocDriver);
    return;
  }
  const bool automatic = Automatic(diag->active_test);
  if (StaticOutput(diag->active_test)) {
    const DiagOutputWork* const output = &diag->work.output;
    // Check the live fault input even on the deadline poll before deciding
    // whether this was an ordinary manual observation or a hardware failure.
    if (output->stage == kOutputDrive && !OutputNfaultHigh(diag)) {
      Finish(diag, "FAIL", "nfault", kFaultFocDriver);
      return;
    }
    if (elapsed_ms >= diag->duration_ms) {
      const bool complete = output->stage == kOutputDrive &&
                            output->output_step == 2U && output->adc_ready;
      Finish(diag, complete ? "OBSERVE" : "FAIL",
             complete ? "operator_required" : "timeout",
             complete ? kFaultNone : kFaultFocTiming);
      return;
    }
    StaticOutputTest(diag, now_ms);
    return;
  }
  // The current-input observation still requires all 32 rounds to complete.
  if ((automatic || diag->active_test == kTestCurrent) &&
      elapsed_ms >= diag->duration_ms) {
    Finish(diag, "FAIL", "timeout", TimeoutFault(diag->active_test));
    return;
  }
  switch (diag->active_test) {
    case kTestBoard:
      BoardTest(diag, &info);
      break;
    case kTestImu:
      ImuIdentityTest(diag, now_ms);
      break;
    case kTestLine:
    case kTestLineSettle:
      LineTest(diag, now_ms);
      break;
    case kTestOptics:
    case kTestOpticsLoad:
      OpticsTest(diag, now_ms, elapsed_ms);
      break;
    case kTestOpticsWave:
      OpticsWaveTest(diag, now_ms);
      break;
    case kTestCurrent:
      CurrentTest(diag, now_ms);
      break;
    case kTestDriver:
      DriverTest(diag, now_ms);
      break;
    case kTestPower:
      PowerTest(diag, now_ms);
      break;
    case kTestFlash:
      FlashTest(diag);
      break;
    case kTestImuData:
      ImuDataTest(diag, now_ms);
      break;
    case kTestOled:
      OledTest(diag, now_ms);
      break;
    case kTestBuzzer:
      BuzzerTest(diag, now_ms, elapsed_ms);
      break;
    case kTestSuction:
      if (now_ms - diag->last_sample_ms >= kSamplePeriodMs) {
        diag->last_sample_ms = now_ms;
        Reply reply = Sample(diag);
        Unsigned(&reply, "duty_percent", kSuctionDutyPercent);
        Unsigned(&reply, "frequency_hz", 20000);
        Emit(diag, &reply);
      }
      break;
    case kTestMotorProbeLeft:
    case kTestMotorProbeRight:
    case kTestMotorSpinLeft:
    case kTestMotorSpinRight:
    case kTestMotorZeroLeft:
    case kTestMotorZeroRight:
      MotorZeroTest(diag, now_ms);
      break;
    case kTestMotorLeft:
    case kTestMotorRight:
      MotorTest(diag, now_ms);
      break;
    default:
      ManualTest(diag, now_ms, &info, elapsed_ms);
      break;
  }
  if (diag->active_test != 0U && !automatic &&
      elapsed_ms >= diag->duration_ms) {
    Finish(diag, "OBSERVE", "operator_required", kFaultNone);
  }
}

bool DiagQueuePush(DiagQueue* queue, const char* line, size_t size) {
  if (queue == NULL || line == NULL || size == 0U) {
    return false;
  }
  if (size > kDiagReplyCapacity || line[size - 1U] != '\n' ||
      size > kDiagQueueCapacity - queue->size) {
    Increment(&queue->dropped_lines);
    return false;
  }
  for (size_t i = 0; i < size; ++i) {
    queue->bytes[(queue->head + queue->size + i) % kDiagQueueCapacity] =
        (uint8_t)line[i];
  }
  queue->size += size;
  return true;
}
const uint8_t* DiagQueuePeek(const DiagQueue* queue, size_t* size) {
  if (size == NULL) {
    return NULL;
  }
  *size = 0;
  if (queue == NULL || queue->size == 0U) {
    return NULL;
  }
  const size_t contiguous = kDiagQueueCapacity - queue->head;
  *size = queue->size < contiguous ? queue->size : contiguous;
  return &queue->bytes[queue->head];
}
void DiagQueueConsume(DiagQueue* queue, size_t size) {
  if (queue == NULL || size > queue->size) {
    return;
  }
  queue->head = (queue->head + size) % kDiagQueueCapacity;
  queue->size -= size;
}
