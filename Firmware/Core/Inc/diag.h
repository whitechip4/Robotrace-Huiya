#ifndef HUIYA_CORE_INC_DIAG_H_
#define HUIYA_CORE_INC_DIAG_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "diag_board.h"
#include "optics_probe.h"

enum {
  kDiagCommandCapacity = 64,
  kDiagReplyCapacity = 256,
  kDiagOpticsEdgeBins = 8,
  kDiagOpticsLengthBins = 16,
  kDiagQueueCapacity = 2048,
  kDiagTransferCapacity = 16,
  kDiagFlashChunk = 256,
  kDiagDriverFrames = 18
};

// The engine owns sequencing and decisions. The adapter owns actual registers,
// time acquisition and output transport; all callbacks must return promptly.
typedef struct {
  uint16_t codes[3];
  uint32_t generation;  // Common completed PWM/ADC generation for all 3 phases.
  uint32_t
      captured_us;     // Acquisition time, NEVER the later register-read time.
  uint8_t valid_mask;  // Exactly 7 for a coherent, electrically valid triplet.
} DiagMotorCurrentFrame;
typedef struct {
  void (*safe)(void);
  void (*read_inputs)(DiagBoardInputs* output);
  void (*read_info)(DiagBoardInfo* output);
  void (*set_leds)(uint8_t mask);
  bool (*set_output)(DiagBoardOutput output, uint32_t value);
  bool (*read_analog)(DiagAnalogChannel channel, uint16_t* code);
  bool (*line_settle)(uint32_t settle_us);
  bool (*line_start)(uint32_t now_ms, uint8_t leds);
  DiagBoardStatus (*line_poll)(uint32_t now_ms, DiagBoardLineScan* scan);
  bool (*driver_transfer)(uint8_t side, uint16_t command, uint16_t* response);
  bool (*imu_start)(uint32_t now_ms, const uint8_t* tx, size_t size);
  DiagBoardStatus (*imu_poll)(uint32_t now_ms, uint8_t* rx, size_t size);
  bool (*i2c_start)(uint32_t now_ms, uint8_t address, const uint8_t* data,
                    size_t size);
  DiagBoardStatus (*i2c_poll)(uint32_t now_ms);
  bool (*flash_read)(DiagFlashRegion region, uint32_t offset, uint8_t* data,
                     size_t size, uint32_t* corrected);
  bool (*motor_start)(uint8_t side);
  bool (*motor_set_duty)(uint8_t side, const uint16_t duty[3]);
  bool (*motor_read_currents)(uint8_t side, uint16_t codes[3]);
  // Optional safe motor-test contract. A JEOS poll alone cannot certify the
  // timestamp or common generation; a real producer must snapshot all phases
  // at completion in a valid sensing window. Legacy raw reads never qualify.
  bool (*motor_read_frame)(uint8_t side, DiagMotorCurrentFrame* frame);
  uint32_t (*motor_now_us)(
      void);  // Same wrapping microsecond clock as capture.
  // Backend owns a defined enabled zero vector (all low-side FETs on), SO
  // settling and validity. Busy until settled, Done only when all are verified.
  // Must be bounded/nonblocking and leave the other motor disabled. A missing
  // callback explicitly makes rotation tests unsupported; DRVOFF/all-FET-off
  // Regular ADC observations cannot establish current zero offsets.
  DiagBoardStatus (*motor_zero_prepare)(uint8_t side);
  // Explicitly validated hardware limit, never a guessed default. Zero or
  // >=2^31 disables motor tests. Other diagnostics do not require this
  // contract.
  uint32_t current_hold_limit_us;
  // Independent raw zero observation; never grants rotation permission.
  bool (*pwm_observe_start)(uint8_t side, const uint16_t offsets[3],
                            uint32_t duration_us);
  DiagBoardStatus (*pwm_observe_poll)(DiagBoardPwmObservation* observation);
  bool (*pwm_observe_duty)(const uint16_t duty[3]);
  uint32_t (*observe_now_us)(void);
  bool (*zero_observe_start)(uint8_t side);
  DiagBoardStatus (*zero_observe_poll)(DiagBoardZeroObservation* observation);
  bool (*bridge_start)(uint8_t side);
  bool (*bridge_set)(uint8_t side, uint8_t high_mask);
  // Optional. One bounded transfer inside the call (optics_probe.h).
  bool (*optics_run)(const OpticsProbeRequest* request,
                     OpticsProbeResult* result);
  bool (*emit)(void* context, const char* line, size_t size);
  void* context;
} DiagBackend;

// Open-loop rotation test state (motor_left / motor_right).
typedef struct {
  uint32_t vbat_mv;
  uint32_t current_samples;
  uint32_t last_current_us, last_capture_us, last_current_generation;
  uint32_t last_clock_us, zero_started_us;
  uint32_t missing_frames, consecutive_missing, maximum_hold_us,
      deadline_misses;
  uint32_t sum_ma_total;  // sum over samples of |Iu + Iv + Iw|
  int32_t encoder;        // counts accumulated since the drive started
  int32_t sweep_start;
  int32_t encoder_forward;
  int32_t encoder_reverse;
  int32_t hall_net[2];  // signed Hall steps in the forward/reverse sweep
  int16_t last_ma[3];
  uint16_t offset[3];
  uint16_t peak_ma[3];
  uint16_t amplitude;  // phase duty amplitude, 1/10000 of the period
  uint16_t last_encoder;
  uint16_t hall_jumps;
  uint8_t hall_seen;  // bit n: Hall code n was read
  uint8_t hall_last;
  uint8_t segment;  // 0 align, 1 forward, 2 reverse, 3 ramp-down
  uint8_t stage;
  bool clock_seen, have_current, zero_ready;
} DiagMotorWork;

// Motor-disconnected, static phase-output observation. No timer/PWM is used.
typedef struct {
  uint32_t vbat_mv;
  uint32_t started_ms;
  uint32_t duration_ms;
  uint16_t current_adc[3];
  // Last attempted SPI frame, captured before any failure shuts the board down.
  uint16_t spi_command;
  uint16_t spi_response;
  uint8_t spi_side;
  uint8_t spi_address;
  uint8_t spi_stage;
  uint8_t spi_step;
  uint8_t stage;
  uint8_t output_step;
  uint8_t adc_index;
  bool fault_seen;
  bool cleared_after_enable;
  bool adc_ready;
  bool spi_attempted;
  bool spi_valid;
} DiagOutputWork;

// Scratch state of the running test; Run clears it.
typedef struct {
  uint32_t phase_ms;
  uint32_t action_ms;
  uint32_t offset;
  uint32_t crc;
  uint32_t erased;
  uint32_t corrected;
  uint32_t corrected_total;
  uint32_t sum[kDiagAnalogCount];
  uint16_t low[kDiagAnalogCount];
  uint16_t high[kDiagAnalogCount];
  uint16_t samples;
  uint16_t response[2][kDiagDriverFrames];
  uint8_t nfault[2];
  uint8_t phase;
  uint8_t step;
  uint8_t index;
  uint8_t address;
  uint8_t size;
  uint8_t status;
  uint8_t rx[kDiagTransferCapacity];
  bool active;
  DiagMotorWork motor;
  DiagOutputWork output;
  struct {
    uint32_t sum[3], first_us, last_us, generation, enabled_ms;
    uint32_t min_interval_us, max_interval_us, max_conversion_us;
    uint16_t low[3], high[3];
    bool started;
  } zero;
  struct {
    uint32_t started_ms, drive_ms, generation, capture_us, samples;
    uint32_t sum[3], frames, max_interval_us;
    uint16_t low[3], high[3], peak_ma[3];
    uint8_t stage;
  } limited;
  struct {
    uint64_t cycles_sum;
    // Transfers made, and those that reached EOT. Transfers without their
    // load only count in runs, load and the error counters.
    uint32_t runs, timed;
    uint32_t unchecked, marker_eot;
    // Transfers that asked for the marker copies near off_us, and how each
    // ended: both words done, words left, a copy missing, or ADC OVR.
    uint32_t marker_asked, marker_done, marker_missing, marker_adc;
    uint32_t injected_min, words_min, lag_min, lag_max;
    uint32_t position_min[2], position_max[2];
    uint32_t spi, dma, tag, timeout, copy, copy_dma, led, marker_late, load;
    uint32_t cycles_min, cycles_max, start_max, marker_min, marker_max;
    uint16_t on_min, on_max, off_min, off_max, marker_left[2];
    // Line RX NDTR near LED on and 2 us later, then LED off; transfer length.
    // The end bins also hold everything outside.
    uint32_t edge[4][kDiagOpticsEdgeBins], length[kDiagOpticsLengthBins];
    uint16_t edge_base[4];  // set from the first value
    uint32_t received_bytes, received_ms, load_phase;
    // One step of the rise waveform.
    uint32_t sum[kOpticsFrames];
    uint16_t first[kOpticsFrames];
    uint32_t flags;
    uint8_t step, repeats, valid;
  } optics;
} DiagWork;

typedef struct {
  DiagBackend backend;
  char command[kDiagCommandCapacity];
  size_t command_size;
  uint32_t started_ms;
  uint32_t last_poll_ms;
  uint32_t last_sample_ms;
  uint32_t duration_ms;
  uint32_t sample_sequence;
  uint32_t polls;
  uint32_t max_gap_ms;
  uint32_t received_bytes;
  uint32_t dropped_lines;
  uint32_t armed_ms;
  DiagBoardInputs previous_inputs;
  DiagWork work;
  OpticsProbeRequest optics;
  uint8_t active_test;
  bool optics_broken;  // a probe peripheral is not free: no test until reset
  bool armed;
  bool unloaded_armed;
  bool reject_line;
  bool initialized;
} Diag;

bool DiagInit(Diag* diag, const DiagBackend* backend);
// Commands: info, list, status, stop, arm [unloaded], run <test> [duration_ms],
// optics <on_us> <off_us> <marker_us>.
// optics sets the times used by run optics, optics_load and optics_wave: LED
// on, LED off and the marker ADC start, from the start of the transfer.
// motor_left/motor_right/motor_zero_right start within 10 s after `arm`; each
// consumes the arm. The operator sends `arm` after lifting both wheels.
// motor_zero_right reports raw static triplets and shuts down, without granting
// rotation permission or using the rotation hold/current contract.
// output_left/right_u/v/w require `arm unloaded` with both motors disconnected.
// The two permits are exclusive; any test start or stop cancels them. Static
// output durations are 3000..30000 ms; other tests accept 100..30000 ms.
// Receive any fragment of the UART stream; invalid bytes/overflow discard the
// entire current line through LF. No prefix of a rejected line is executed.
void DiagReceive(Diag* diag, const uint8_t* data, size_t size, uint32_t now_ms);
void DiagReceiveError(Diag* diag);
// Independent complete line for SWD mailbox input (including LF). This does
// not splice debugger data into a partial UART command.
void DiagCommand(Diag* diag, const uint8_t* data, size_t size, uint32_t now_ms);
void DiagPoll(Diag* diag, uint32_t now_ms);

// One producer/consumer in the same superloop. Full queues drop a whole line,
// keeping existing framing intact. Each transport has its own queue/counter.
typedef struct {
  uint8_t bytes[kDiagQueueCapacity];
  size_t head;
  size_t size;
  uint32_t dropped_lines;
} DiagQueue;
bool DiagQueuePush(DiagQueue* queue, const char* line, size_t size);
const uint8_t* DiagQueuePeek(const DiagQueue* queue, size_t* size);
void DiagQueueConsume(DiagQueue* queue, size_t size);

#endif  // HUIYA_CORE_INC_DIAG_H_
