#ifndef HUIYA_CORE_INC_DEVICE_BOARD_H_
#define HUIYA_CORE_INC_DEVICE_BOARD_H_
#include "lsm6dsv16x.h"
// Single sensor-task owner, except the IMU stream below, which owns SPI3 from
// its interrupts while it runs. Calls copy all TX data; poll never waits.
typedef enum {
  kDeviceBoardIdle,
  kDeviceBoardBusy,
  kDeviceBoardDone,
  kDeviceBoardIoError,
  kDeviceBoardTimeout,
  kDeviceBoardNack
} DeviceBoardStatus;
typedef struct {
  bool button_high, fault_left_high, fault_right_high;
  uint16_t encoder_left, encoder_right;
} DeviceBoardInputs;
void DeviceBoardInit(void);
void DeviceBoardReadInputs(DeviceBoardInputs* output);
bool DeviceBoardImuAvailable(void);
// timeout_us is the pure driver's configured transfer deadline, 3..3000 us.
// Caller enables DWT CYCCNT before use; CS setup/hold use physical cycle marks.
bool DeviceBoardImuStart(uint64_t now_us, const Lsm6dsv16xRequest* request,
                         uint64_t timeout_us);
// Waits out the 1 us CS guard of an IMU transfer that is in its setup or hold
// phase. True if it was in one of them, so the next poll advances it. This
// lets one service do what took one 50 us wake per phase.
bool DeviceBoardImuWaitGuard(void);
DeviceBoardStatus DeviceBoardImuPoll(uint64_t now_us, uint8_t* rx, size_t size);
void DeviceBoardImuCancel(void);
// Longest completed IMU transfer (start to Done, us) since power-on.
extern volatile uint32_t gDeviceBoardImuMaxUs;
// 7-bit address; zero-length address probes supported; at most 32 bytes.
bool DeviceBoardI2cStart(uint64_t now_us, uint8_t address, const uint8_t* data,
                         size_t size);
DeviceBoardStatus DeviceBoardI2cPoll(uint64_t now_us);
void DeviceBoardI2cCancel(void);
void DeviceBoardDisplayReset(bool released);
// SPI3 lock: one try-lock, owned by the IMU or the
// driver IC, taken and returned by the sensor task only, per DRV sequence.
// Lock: false at once if already held or a task IMU transfer is in flight;
// with the stream on it masks both stream interrupts and aborts the read in
// flight (as DeviceBoardImuStreamStop), never waiting for it.
bool DeviceBoardDriverLock(void);
// The one return, on completion, timeout, cancel or fault; idempotent. Ends a
// frame in flight, restores SPI3 for the IMU and restarts a stream the lock
// stopped. True once that stream has read a new sample (or none was stopped);
// false leaves the restart or the sample owed to the next call, never a stop.
bool DeviceBoardDriverRelease(void);
// The lock is held, or its stream restart is still owed.
bool DeviceBoardDriverLocked(void);
// Nonblocking 16-bit DRV frame; the first frame of a sequence takes the lock
// (false if it cannot). The SPI profile is restored after every frame.
bool DeviceBoardDriverStart(uint64_t now_us, uint8_t side, uint16_t command);
DeviceBoardStatus DeviceBoardDriverPoll(uint64_t now_us, uint16_t* response);

// IMU acquisition in the background. Once the driver is ready,
// TIM12 ticks every kDeviceBoardImuStreamPeriodUs; its interrupt starts one
// DMA read of STATUS_REG to OUTZ_H_A (1Eh..2Dh) when SPI3 is free, and the
// SPI3 end-of-transfer interrupt takes the DWT time and publishes the frame.
// While the stream runs, task-side IMU transfers are refused; a DRV sequence
// stops it through the lock above and restarts it on return.
enum {
  kDeviceBoardImuFrameBytes = 16,  // STATUS_REG..OUTZ_H_A, no command byte.
  kDeviceBoardImuStreamPeriodUs = 500,
  kDeviceBoardImuStreamTimeoutUs = 300,
  // A gap between new samples counted as long (record only; the desk check's
  // pass value, Software/tools/hw/imu_stream_check.py MAX_GAP_US).
  kDeviceBoardImuLongGapUs = 1100
};
typedef struct {
  uint32_t sequence;     // Changes with every published frame.
  uint32_t done_cycles;  // DWT CYCCNT when the transfer was seen complete.
  // [0] STATUS_REG with its sample bits (0 accel, 1 gyro) set by the board's
  // decision: the chip's flag, or the output differing from the
  // previous good frame. [4..9] G, [10..15] XL.
  uint8_t data[kDeviceBoardImuFrameBytes];
} DeviceBoardImuFrame;
// Counts since power-on except max_gap_us, which restarts with the stream.
// Read over SWD and by the UART STATUS IMU command.
typedef struct {
  uint32_t ticks;  // Timer periods while streaming.
  // Transfers completed. Published are those with a new sample or a bad
  // STATUS; a frame with neither never overwrites one not yet taken.
  uint32_t frames;
  uint32_t new_samples;  // Frames with a gyro or accel sample (flag or change).
  uint32_t not_ready;    // Frames with neither a flag nor a changed output.
  uint32_t skipped_busy;  // Periods skipped: SPI3 used by another transfer.
  uint32_t overruns;      // Periods skipped: the previous read still running.
  uint32_t errors;      // Total of start_errors, transfer_errors and timeouts.
  uint32_t max_gap_us;  // Longest gap between frames with a new sample.
  // Gaps over kDeviceBoardImuLongGapUs: a reader takes the difference of two
  // reads, so it measures its own window (max_gap_us cannot).
  uint32_t long_gaps;
  // Record only.
  uint32_t start_errors;      // Reads that could not start (SPI3 not ready).
  uint32_t transfer_errors;   // Reads that ended in a bus or DMA error.
  uint32_t timeouts;          // Reads abandoned at the 300 us deadline.
  uint32_t timer_finished;    // Reads finished by the next period, not the end.
  uint32_t status_gyro_only;  // Good frames whose STATUS flags were 0x02.
  uint32_t status_accel_only;  // Good frames whose STATUS flags were 0x01.
  // Frames where a changed output added a sample bit STATUS did not have.
  uint32_t new_by_change;
  // Frames with a new gyro sample. A sample landing mid-read is counted in
  // new_samples twice (accel then gyro frame) but here once: the ODR.
  uint32_t new_gyro;
} DeviceBoardImuStreamStats;
extern volatile DeviceBoardImuStreamStats gDeviceBoardImuStream;
// Task side. Start fails while any SPI3 transfer is in flight. Stop masks
// both interrupts first, then aborts a read in flight; it never waits.
bool DeviceBoardImuStreamStart(void);
void DeviceBoardImuStreamStop(void);
bool DeviceBoardImuStreamActive(void);
// Copies the newest frame if its sequence differs from *seen and updates
// *seen. Safe against the interrupts (sequence lock); false if nothing new or
// the copy kept being overwritten.
bool DeviceBoardImuStreamTake(uint32_t* seen, DeviceBoardImuFrame* output);
// A frame's done_cycles on the caller's microsecond clock: now_us stands for
// DWT cycles_now. The lag is rounded down; a frame that ended after
// cycles_now (signed difference across the DWT wrap) is stamped now_us.
uint64_t DeviceBoardImuReceivedUs(uint64_t now_us, uint32_t cycles_now,
                                  uint32_t done_cycles, uint32_t cycles_per_us);
// Interrupt side, priority 7. True when a frame was published, so the caller
// wakes the sensor task.
bool DeviceBoardImuStreamTimerIrq(void);
bool DeviceBoardImuStreamSpiIrq(void);
#endif
