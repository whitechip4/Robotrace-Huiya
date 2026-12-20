#include "diag_app.h"

#include <string.h>

#include "main.h"

DiagMailbox gDiagMailbox;
DiagTransportStats gDiagTransportStats;
DiagLastResult gDiagLastResult;
static Diag diag;
static DiagQueue uart_queue;
static DiagQueue trace_queue;
static uint32_t previous_uart_errors;
static bool initialized;

// Idle-only SS VM readout. Diagnostics own every peripheral first.
// Safe holds display reset low, so every return to idle starts a fresh reset
// sequence after one second. No ADC, I2C or display GPIO access while running.
enum {
  kVmWait,
  kVmReset,
  kVmWake,
  kVmProbe,
  kVmSetup,
  kVmSample,
  kVmAddress,
  kVmPixels,
  kVmOn
};
static struct {
  uint8_t pixels[192], packet[17];
  uint32_t phase_ms, sample_ms;
  uint16_t offset;
  uint8_t state, address;
  bool restart, pending;
} vm_display;
static const uint32_t kVmPeriodMs = 1000;
static const uint32_t kVmResetMs = 2;
static const uint8_t kVmSetupBytes[] = {
    0x00, 0xae, 0xd5, 0x80, 0xa8, 0x0f, 0xd3, 0x00, 0x40,
    0x8d, 0x14, 0xa1, 0xc8, 0xda, 0x02, 0x81, 0xaf, 0xd9,
    0xf1, 0xdb, 0x20, 0xa4, 0xa6, 0x20, 0x00};
static const uint8_t kVmAddressBytes[] = {0x00, 0x21, 0, 95, 0x22, 0, 1};
static const uint8_t kVmOnBytes[] = {0x00, 0xaf};
static const uint8_t kVmDigits[10][5] = {
    {0x3e, 0x51, 0x49, 0x45, 0x3e}, {0, 0x42, 0x7f, 0x40, 0},
    {0x42, 0x61, 0x51, 0x49, 0x46}, {0x21, 0x41, 0x45, 0x4b, 0x31},
    {0x18, 0x14, 0x12, 0x7f, 0x10}, {0x27, 0x45, 0x45, 0x45, 0x39},
    {0x3c, 0x4a, 0x49, 0x49, 0x30}, {0x01, 0x71, 0x09, 0x05, 0x03},
    {0x36, 0x49, 0x49, 0x49, 0x36}, {0x06, 0x49, 0x49, 0x29, 0x1e}};
static void VmGlyph(size_t x, char character) {
  static const uint8_t v[5] = {0x1f, 0x20, 0x40, 0x20, 0x1f};
  static const uint8_t m[5] = {0x7f, 0x02, 0x0c, 0x02, 0x7f};
  static const uint8_t dot[5] = {0, 0x60, 0x60, 0, 0};
  const uint8_t* glyph = character >= '0' && character <= '9'
                             ? kVmDigits[(size_t)(character - '0')]
                         : character == 'V' ? v
                         : character == 'M' ? m
                         : character == '.' ? dot
                                            : NULL;
  if (glyph != NULL) {
    memcpy(&vm_display.pixels[x], glyph, 5);
  }
}
static void VmRender(uint16_t code) {
  const uint32_t mv = (uint32_t)code * 3300U * 11U / 4095U;
  char text[] = "VM 00.000 V";
  text[3] = mv < 10000U ? ' ' : (char)('0' + mv / 10000U);
  text[4] = (char)('0' + mv / 1000U % 10U);
  text[6] = (char)('0' + mv / 100U % 10U);
  text[7] = (char)('0' + mv / 10U % 10U);
  text[8] = (char)('0' + mv % 10U);
  memset(vm_display.pixels, 0, sizeof(vm_display.pixels));
  for (size_t i = 0; i < sizeof(text) - 1U; ++i) {
    VmGlyph(i * 6U, text[i]);
  }
}
static void DiagnosticSafe(void) {
  OpticsProbeSafe();
  DiagBoardSafe();
  vm_display.restart = true;
  vm_display.pending = false;
}
static void VmRetry(uint32_t now_ms) {
  vm_display.state = kVmWait;
  vm_display.phase_ms = now_ms;
  vm_display.pending = false;
}
static bool VmStart(uint32_t now_ms, const uint8_t* data, size_t size) {
  if (!DiagBoardI2cStart(now_ms, vm_display.address, data, size)) {
    VmRetry(now_ms);
    return false;
  }
  vm_display.pending = true;
  return true;
}
static void VmDisplayPoll(uint32_t now_ms) {
  if (diag.active_test != 0U) {
    return;
  }
  if (vm_display.restart) {
    vm_display.restart = false;
    VmRetry(now_ms);
  }
  if (vm_display.pending) {
    const DiagBoardStatus status = DiagBoardI2cPoll(now_ms);
    if (status == kDiagBoardBusy) {
      return;
    }
    vm_display.pending = false;
    if (status != kDiagBoardDone) {
      if (vm_display.state == kVmProbe && vm_display.address == 0x3c) {
        vm_display.address = 0x3d;
        (void)VmStart(now_ms, NULL, 0);
      } else {
        VmRetry(now_ms);
      }
      return;
    }
    if (vm_display.state == kVmProbe) {
      vm_display.state = kVmSetup;
    } else if (vm_display.state == kVmSetup) {
      vm_display.state = kVmSample;
    } else if (vm_display.state == kVmAddress) {
      vm_display.state = kVmPixels;
    } else if (vm_display.state == kVmPixels) {
      vm_display.offset = (uint16_t)(vm_display.offset + 16U);
      if (vm_display.offset == sizeof(vm_display.pixels)) {
        vm_display.state = kVmOn;
      }
    } else if (vm_display.state == kVmOn) {
      vm_display.state = kVmSample;
    }
    return;
  }
  switch (vm_display.state) {
    case kVmWait:
      if (now_ms - vm_display.phase_ms < kVmPeriodMs) {
        return;
      }
      if (!DiagBoardSetOutput(kDiagSetDisplayReset, 0)) {
        VmRetry(now_ms);
        return;
      }
      vm_display.phase_ms = now_ms;
      vm_display.state = kVmReset;
      return;
    case kVmReset:
      if (now_ms - vm_display.phase_ms < kVmResetMs) {
        return;
      }
      if (!DiagBoardSetOutput(kDiagSetDisplayReset, 1)) {
        VmRetry(now_ms);
        return;
      }
      vm_display.phase_ms = now_ms;
      vm_display.state = kVmWake;
      return;
    case kVmWake:
      if (now_ms - vm_display.phase_ms < kVmResetMs) {
        return;
      }
      vm_display.address = 0x3c;
      vm_display.state = kVmProbe;
      (void)VmStart(now_ms, NULL, 0);
      return;
    case kVmSetup:
      (void)VmStart(now_ms, kVmSetupBytes, sizeof(kVmSetupBytes));
      return;
    case kVmSample: {
      if (vm_display.offset != 0 &&
          now_ms - vm_display.sample_ms < kVmPeriodMs) {
        return;
      }
      uint16_t code = 0;
      if (!DiagBoardReadAnalog(kDiagAnalogBattery, &code) || code > 4095U) {
        VmRetry(now_ms);
        return;
      }
      VmRender(code);
      vm_display.sample_ms = now_ms;
      vm_display.offset = 0;
      vm_display.state = kVmAddress;
      (void)VmStart(now_ms, kVmAddressBytes, sizeof(kVmAddressBytes));
      return;
    }
    case kVmPixels:
      vm_display.packet[0] = 0x40;
      memcpy(&vm_display.packet[1], &vm_display.pixels[vm_display.offset], 16);
      (void)VmStart(now_ms, vm_display.packet, sizeof(vm_display.packet));
      return;
    case kVmOn:
      (void)VmStart(now_ms, kVmOnBytes, sizeof(kVmOnBytes));
      return;
    default:
      VmRetry(now_ms);
      return;
  }
}

static bool Emit(void* context, const char* line, size_t size) {
  (void)context;
  if (size >= 7U && size <= kDiagReplyCapacity &&
      memcmp(line, "RESULT ", 7) == 0) {
    ++gDiagLastResult.sequence;
    __DMB();
    for (size_t i = 0; i < size; ++i) {
      gDiagLastResult.line[i] = line[i];
    }
    gDiagLastResult.line[size] = 0;
    gDiagLastResult.length = (uint32_t)size;
    __DMB();
    ++gDiagLastResult.sequence;
  }
  // Both calls must execute: one full/disconnected output never blocks the
  // other one. Dropping a new complete line preserves existing queue framing.
  const bool uart = DiagQueuePush(&uart_queue, line, size);
  const bool trace = DiagQueuePush(&trace_queue, line, size);
  return uart || trace;
}

void DiagAppInit(void) {
  initialized = false;
  memset(&vm_display, 0, sizeof(vm_display));
  uart_queue = (DiagQueue){0};
  trace_queue = (DiagQueue){0};
  gDiagMailbox = (DiagMailbox){0};
  gDiagTransportStats = (DiagTransportStats){0};
  gDiagLastResult = (DiagLastResult){0};
  DiagBoardInit();
  const DiagBackend backend = {
      .safe = DiagnosticSafe,
      .read_inputs = DiagBoardReadInputs,
      .read_info = DiagBoardReadInfo,
      .set_leds = DiagBoardSetLeds,
      .set_output = DiagBoardSetOutput,
      .read_analog = DiagBoardReadAnalog,
      .line_settle = DiagBoardLineSettle,
      .optics_run = OpticsProbeRun,
      .line_start = DiagBoardLineStart,
      .line_poll = DiagBoardLinePoll,
      .driver_transfer = DiagBoardDriverTransfer,
      .imu_start = DiagBoardImuStart,
      .imu_poll = DiagBoardImuPoll,
      .i2c_start = DiagBoardI2cStart,
      .i2c_poll = DiagBoardI2cPoll,
      .flash_read = DiagBoardFlashRead,
      .motor_start = DiagBoardMotorStart,
      .motor_set_duty = DiagBoardMotorSetDuty,
      .motor_read_currents = DiagBoardMotorReadCurrents,
      // Rotation remains unsupported: JEOS polling below has no acquisition
      // timestamp/common PWM generation proof, no validated hold duration and
      // no enabled settled zero-vector calibration producer. Do not substitute
      // register-read time for capture time or turn raw SO observations into
      // calibrated driving permission. Other diagnostics remain available.
      .pwm_observe_start = DiagBoardPwmObserveStart,
      .pwm_observe_poll = DiagBoardPwmObservePoll,
      .pwm_observe_duty = DiagBoardPwmObserveDuty,
      .observe_now_us = DiagBoardMotorNowUs,
      .zero_observe_start = DiagBoardZeroObserveStart,
      .zero_observe_poll = DiagBoardZeroObservePoll,
      .bridge_start = DiagBoardBridgeStart,
      .bridge_set = DiagBoardBridgeSet,
      .emit = Emit};
  initialized = DiagInit(&diag, &backend);
  DiagBoardInputs inputs = {0};
  DiagBoardReadInputs(&inputs);
  previous_uart_errors = inputs.uart_errors;
}

static void Mailbox(uint32_t now_ms) {
  const uint32_t request = gDiagMailbox.request;
  if (request == gDiagMailbox.acknowledged) {
    return;
  }
  __DMB();
  const uint32_t length = gDiagMailbox.length;
  if (length == 0U || length > kDiagCommandCapacity) {
    if (gDiagMailbox.rejected < UINT32_MAX) {
      ++gDiagMailbox.rejected;
    }
    DiagCommand(&diag, NULL, 0, now_ms);
  } else {
    uint8_t command[kDiagCommandCapacity];
    for (uint32_t i = 0; i < length; ++i) {
      command[i] = gDiagMailbox.command[i];
    }
    __DMB();
    // The writer must publish request last and leave the pending payload
    // alone. If it changes during our copy, retry on the next poll.
    if (request != gDiagMailbox.request || length != gDiagMailbox.length) {
      return;
    }
    DiagCommand(&diag, command, length, now_ms);
  }
  __DMB();
  gDiagMailbox.acknowledged = request;
}

static void Drain(DiagQueue* queue,
                  size_t (*write)(const uint8_t* data, size_t size)) {
  size_t size = 0;
  const uint8_t* data = DiagQueuePeek(queue, &size);
  if (size > 16U) {
    size = 16U;
  }
  if (size == 0U) {
    return;
  }
  const size_t written = write(data, size);
  if (written <= size) {
    DiagQueueConsume(queue, written);
  }
}

void DiagAppPoll(uint32_t now_ms) {
  (void)DiagBoardMotorNowUs();
  if (!initialized) {
    return;
  }
  uint8_t input[16];
  const size_t received = DiagBoardReadUart(input, sizeof(input));
  DiagBoardInputs inputs = {0};
  DiagBoardReadInputs(&inputs);
  if (inputs.uart_errors != previous_uart_errors) {
    DiagReceiveError(&diag);
    previous_uart_errors = inputs.uart_errors;
  }
  if (received <= sizeof(input)) {
    DiagReceive(&diag, input, received, now_ms);
  }
  Mailbox(now_ms);
  DiagPoll(&diag, now_ms);
  VmDisplayPoll(now_ms);
  Drain(&uart_queue, DiagBoardWriteUart);
  Drain(&trace_queue, DiagBoardWriteTrace);
  gDiagTransportStats.uart_pending = (uint32_t)uart_queue.size;
  gDiagTransportStats.trace_pending = (uint32_t)trace_queue.size;
  gDiagTransportStats.uart_dropped_lines = uart_queue.dropped_lines;
  gDiagTransportStats.trace_dropped_lines = trace_queue.dropped_lines;
  gDiagTransportStats.both_dropped_lines = diag.dropped_lines;
  gDiagTransportStats.uart_rx_errors = inputs.uart_errors;
}

_Noreturn void DiagAppRun(void) {
  DiagAppInit();
  for (;;) {
    DiagAppPoll(HAL_GetTick());
  }
}
