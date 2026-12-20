#ifndef HUIYA_CORE_INC_DIAG_BOARD_H_
#define HUIYA_CORE_INC_DIAG_BOARD_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Diagnostic firmware only. Use from one superloop after the generated GPIO,
// ADC1/2, I2C1, SPI3/4, timer and USART1 initializers. No callback, IRQ or
// RTOS ownership. No call waits longer than 100 us; USART1 has no RX FIFO, so
// longer waits could lose command bytes.
typedef struct {
  bool button_high;
  bool fault_left_high;
  bool fault_right_high;
  uint8_t hall_left;
  uint8_t hall_right;
  uint16_t encoder_left;
  uint16_t encoder_right;
  uint32_t uart_errors;
} DiagBoardInputs;

// Outputs that energize or power something, derived from registers and static
// bridge ownership (all-low still conducts). Zero is the state DiagBoardSafe
// establishes. Status LEDs are not listed.
enum {
  kDiagOutputDriverAwake = 1U << 0,    // DRV nSLEEP high
  kDiagOutputDriverEnabled = 1U << 1,  // DRVOFF low or INL_EN high
  kDiagOutputMotorLeft = 1U << 2,      // TIM1, a left PWM pin, or static drive
  kDiagOutputMotorRight = 1U << 3,     // TIM8, a right PWM pin, or static drive
  kDiagOutputSuction = 1U << 4,        // TIM2 or the suction pin
  kDiagOutputBuzzer = 1U << 5,         // TIM15 or the buzzer pin
  kDiagOutputSensorLeds = 1U << 6,     // line / corner / goal LED groups
  kDiagOutputDisplay = 1U << 7,        // OLED RES# released
  kDiagOutputExternalPower = 1U << 8   // J9 EXT_3V3 load switch
};

typedef struct {
  uint32_t uid[3];
  uint32_t device_id;
  uint32_t flash_kib;
  uint32_t core_hz;
  // Register verification only; this cannot prove the external power stage.
  uint32_t outputs;
  bool safe_outputs;  // outputs == 0
} DiagBoardInfo;

typedef enum {
  kDiagBoardIdle,
  kDiagBoardBusy,
  kDiagBoardDone,
  kDiagBoardTimeout,
  kDiagBoardIoError,
  kDiagBoardNack
} DiagBoardStatus;

// Starts only manual encoder counting, the DWT cycle counter (sets
// DEMCR.TRCENA; ITM/TPIU stay debugger-owned) and calibrated, DMA-free ADC1/2.
// Motor, suction and buzzer outputs stay disabled. Hall inputs use polling;
// UART and SPI transfers never wait for an external device.
void DiagBoardInit(void);

// Aborts owned SPI/I2C transactions and line scans, turns off LEDs, puts the
// gate drivers to sleep and inhibits every output listed above. Encoder
// counters continue to permit manual movement inspection.
void DiagBoardSafe(void);
void DiagBoardReadInputs(DiagBoardInputs* output);
void DiagBoardReadInfo(DiagBoardInfo* output);

// Bits 0..2 drive STATUS_LED_0..2; unrelated pins are untouched.
void DiagBoardSetLeds(uint8_t mask);

typedef enum {
  kDiagSetDriverAwake,    // 0/1: nSLEEP only; refused unless DRVOFF is high
  kDiagSetBuzzerHz,       // 100..10000 Hz 50% duty on TIM15, 0 = off
  kDiagSetDisplayReset,   // 1 releases OLED RES#, 0 holds the reset
  kDiagSetExternalPower,  // 0/1: J9 EXT_3V3 load switch
  kDiagSetSuctionPercent  // Only 0 (off) or 2 (20 kHz, 2%) for bring-up
} DiagBoardOutput;
// False for an unknown output or value; nothing is changed then.
bool DiagBoardSetOutput(DiagBoardOutput output, uint32_t value);

#ifdef HUIYA_SUCTION_TEST
// Dedicated held-button image only: fixed 20 kHz / 10%, never a command.
bool DiagBoardSetSuctionTest(bool enabled);
#endif

typedef enum {
  kDiagAnalogBattery,  // VBAT_MON = VM_SW / 11
  kDiagAnalogLeftU,    // DRV8316C SOx: AVDD/2 + gain * low-side current
  kDiagAnalogLeftV,
  kDiagAnalogLeftW,
  kDiagAnalogRightU,
  kDiagAnalogRightV,
  kDiagAnalogRightW,
  kDiagAnalogMarkerCi,
  kDiagAnalogMarkerCo,
  kDiagAnalogMarkerGi,
  kDiagAnalogMarkerGo,
  kDiagAnalogCount
} DiagAnalogChannel;
// One software-triggered 12-bit regular conversion (3.3 V full scale), at
// most 40 us. False if the ADC is not ready or the conversion misses 100 us.
bool DiagBoardReadAnalog(DiagAnalogChannel channel, uint16_t* code);

enum { kDiagLineChannels = 16, kDiagMarkerChannels = 4 };
enum { kDiagLedLine = 1U, kDiagLedCorner = 2U, kDiagLedGoal = 4U };
typedef struct {
  uint16_t line[kDiagLineChannels];      // ADS7953 Range 2 codes, 1 mV/LSB
  uint16_t marker[kDiagMarkerChannels];  // MCU codes: CI, CO, GI, GO
  uint16_t channel_errors;  // bit n: the CHn frame returned another address
  // Per sample, CH0..CH15 then CI, CO, GI, GO, in 0.1 us from just before
  // the LED switch: upper bounds of each sample's time after the switch.
  // An ADS7953 channel is sampled at the CS fall of the frame
  // that returns it, stamped after that frame; a marker by its conversion
  // end, stamped where the end is seen.
  uint16_t sample_01us[kDiagLineChannels + kDiagMarkerChannels];
} DiagBoardLineScan;
// Lights the selected LED groups (0 = all off), waits 100 us, reads the 16
// ADS7953 channels (18 manual-mode frames, first two discarded, CS high
// >= 11 us between frames) and the 4 marker channels, then turns the LEDs off.
// Each poll performs at most one SPI frame or one conversion. Deadline 20 ms.
// The settle test: accepts 20, 30, 50, 100, 300 or 1000 us
// while idle, and the next scan then reads in one poll near the production
// order and pace: from the settle end, CI/GI and CO/GO on ADC1/ADC2 alongside
// the 18 frames 2 us apart. It is not the production path (software CS and
// marker starts), so the recorded sample times, not the settle, are compared
// with production. Safe and the end of a scan restore 100 us and
// the normal scan.
bool DiagBoardLineSettle(uint32_t settle_us);
bool DiagBoardLineStart(uint32_t now_ms, uint8_t leds);
DiagBoardStatus DiagBoardLinePoll(uint32_t now_ms, DiagBoardLineScan* output);

enum { kDiagDriverLeft, kDiagDriverRight };
// One 16-bit frame to one DRV8316C with the generated SPI3 profile (mode 1,
// 5 MHz). Refused while an IMU transaction owns SPI3 or the bus is active.
bool DiagBoardDriverTransfer(uint8_t side, uint16_t command,
                             uint16_t* response);

// Non-blocking IMU transaction of 2..16 bytes on SPI3 (mode 0, 8-bit, 5 MHz),
// then the saved DRV profile is restored. Requires disabled/unowned SPI3.
// now_ms is a wrapping monotonic 32-bit millisecond counter; poll frequently.
// The conservative setup/hold waits are 1 ms, total deadline 20 ms. Done
// copies all received bytes once (rx[0] is the command-phase byte); other
// outcomes leave rx untouched. NULL or a different size cancels with IoError.
bool DiagBoardImuStart(uint32_t now_ms, const uint8_t* tx, size_t size);
DiagBoardStatus DiagBoardImuPoll(uint32_t now_ms, uint8_t* rx, size_t size);

// Static no-load bridge check with the motor disconnected. The engine first
// wakes/configures both drivers and verifies 3x PWM on this side and DRV_OFF
// on the opposite side. Requires DRVOFF high, INL_EN low, both motor timers
// stopped and all six PWM pins plain low GPIO outputs. Starts with all three
// target inputs low, then releases DRVOFF and raises INL_EN last. No timer or
// injected ADC is started. Exclusive with the open-loop motor test below.
bool DiagBoardBridgeStart(uint8_t side);
// Bits 0/1/2 select U/V/W. Only 0, 1, 2, 4 are accepted on the started side.
// Every transition clears all three inputs before setting the selected one.
// Invalid side, mask or ownership leaves the outputs unchanged. Safe aborts
// this test with DRVOFF first and clears ownership.
bool DiagBoardBridgeSet(uint8_t side, uint8_t high_mask);

// Open-loop drive for motor_left/motor_right only. The engine first wakes both
// DRV8316C and configures them over SPI: 3x PWM on the tested side, DRV_OFF on
// the other. Start order: compares at 50%, update event, injected current ADC
// armed, PWM counter and outputs, PWM pins to the timer, then DRVOFF low and
// INL_EN high last. DiagBoardSafe stops it with DRVOFF first. False while the
// drivers sleep, for a second motor, or while that ADC is busy.
bool DiagBoardMotorStart(uint8_t side);
// Phase duties in 1/10000 of the PWM period, clamped to 30..70% so the low-side
// FETs still conduct when TIM1/TIM8 CH4 triggers the current sample.
bool DiagBoardMotorSetDuty(uint8_t side, const uint16_t duty[3]);
// Newest PWM-synchronized U/V/W current-sense codes; false until another set
// has been converted since the previous call.
bool DiagBoardMotorReadCurrents(uint8_t side, uint16_t codes[3]);

// Selected-side static zero observation, separate from rotation permission.
// Caller must first configure/read back both DRVs exactly as BridgeStart
// requires. Start enables all selected low-side FETs; no PWM or rotation
// follows. Poll after a 100 us observation delay yields individual
// software-triggered triplets. started_us precedes software start; completed_us
// is the JEOS poll upper bound, not a claimed hardware capture timestamp. No
// settling/window certification or calibrated-current permission is implied.
// Always call Safe after collecting data; Poll also inhibits outputs at 100 ms
// or nFAULT low. All calls are single-superloop owned and nonblocking. Service
// NowUs every superloop iteration (DWT wrap must not be missed, about 15 s at
// 280 MHz).
typedef struct {
  uint16_t codes[3];
  uint32_t generation, started_us, completed_us;
  uint32_t enabled_us;  // Absolute timestamp after static all-low enable.
} DiagBoardZeroObservation;
uint32_t DiagBoardMotorNowUs(void);
bool DiagBoardZeroObserveStart(uint8_t side);
DiagBoardStatus DiagBoardZeroObservePoll(DiagBoardZeroObservation* output);

// Restricted first motor bring-up only. Requires the verified static
// zero observation to be active. Offsets come from its 32 fresh triplets.
// Start transitions to 20 kHz, 50% equal duty. No driving hold contract is
// granted to motor_left/motor_right. Limits: 45..55% duty, 11 s absolute
// duration, 100 us missing-completion deadline and 1 A raw-current trip.
// IRQ-based protection depends on CPU/interrupt service; it is not independent
// hardware.
typedef struct {
  uint16_t codes[3];
  uint32_t generation, captured_us, completed_us, frames;
  uint32_t maximum_interval_us, fault_reason;
  uint8_t valid_mask;
} DiagBoardPwmObservation;
enum {
  kDiagPwmFaultNone,
  kDiagPwmFaultDriver,
  kDiagPwmFaultCurrent,
  kDiagPwmFaultDeadline,
  kDiagPwmFaultWindow,
  kDiagPwmFaultDuration
};
bool DiagBoardPwmObserveStart(uint8_t side, const uint16_t offsets[3],
                              uint32_t duration_us);
bool DiagBoardPwmObserveDuty(const uint16_t duty[3]);
DiagBoardStatus DiagBoardPwmObservePoll(DiagBoardPwmObservation* output);
void DiagBoardPwmAdcIrq(void);
void DiagBoardPwmTimerIrq(uint8_t side);

// Non-blocking I2C1 master write of 0..32 bytes (0 probes the address only).
// Data is copied; each poll moves at most one byte. Deadline 20 ms. A NACK or
// bus error resets the peripheral.
bool DiagBoardI2cStart(uint32_t now_ms, uint8_t address, const uint8_t* data,
                       size_t size);
DiagBoardStatus DiagBoardI2cPoll(uint32_t now_ms);

typedef enum { kDiagFlashParameters, kDiagFlashRecords } DiagFlashRegion;
enum {
  kDiagFlashParameterBytes = 16 * 1024,
  kDiagFlashRecordBytes = 1024 * 1024
};
// Read-only copy from a reserved region; nothing erases or programs Flash.
// corrected is 1 if the bank flagged a corrected single-bit ECC error during
// this read. A double-bit error raises a bus fault before returning.
bool DiagBoardFlashRead(DiagFlashRegion region, uint32_t offset, uint8_t* data,
                        size_t size, uint32_t* corrected);

// Each call services at most 16 bytes and returns immediately if not ready.
// UART remains the generated 115200 baud, 8N1 setting. A framing/noise/parity/
// overrun error discards the affected byte and increments uart_errors.
size_t DiagBoardReadUart(uint8_t* data, size_t capacity);
size_t DiagBoardWriteUart(const uint8_t* data, size_t size);

// ITM stimulus port 0. The debugger owns SWO/TPIU setup. Returns zero without a
// configured, ready trace port; never waits for a probe or alters trace setup.
size_t DiagBoardWriteTrace(const uint8_t* data, size_t size);

#endif  // HUIYA_CORE_INC_DIAG_BOARD_H_
