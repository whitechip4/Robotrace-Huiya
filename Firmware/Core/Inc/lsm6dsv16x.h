#ifndef HUIYA_CORE_INC_LSM6DSV16X_H_
#define HUIYA_CORE_INC_LSM6DSV16X_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "imu_latest.h"

typedef enum {
  kLsm6dsv16xStopped,
  kLsm6dsv16xStarting,
  kLsm6dsv16xReady,
  kLsm6dsv16xFaulted
} Lsm6dsv16xStatus;

typedef enum {
  kLsm6dsv16xNoFault,
  kLsm6dsv16xIdentityFault,
  kLsm6dsv16xReadbackFault,
  kLsm6dsv16xTransferFault,
  kLsm6dsv16xTransferTimeout,
  kLsm6dsv16xStartupTimeout,
  kLsm6dsv16xSampleTimeout,
  kLsm6dsv16xClockFault,
  kLsm6dsv16xTokenExhausted
} Lsm6dsv16xFault;

// No implicit range or board timing defaults. ODR is fixed at 1.92 kHz,
// high-performance, FIFO bypass, primary 4-wire SPI, BDU and IF_INC enabled.
// Valid ranges: accel 2/4/8/16 g; gyro 125/250/500/1000/2000/4000 dps.
// Timings must be nonzero. The caller must validate boot/settling waits against
// the device and board; test timings are not production settings.
typedef struct {
  int32_t accel_range_g;
  int32_t gyro_range_dps;
  uint64_t boot_wait_us;
  uint64_t settle_wait_us;
  uint64_t poll_interval_us;
  uint64_t transfer_timeout_us;
  uint64_t sample_timeout_us;
  uint64_t startup_timeout_us;
  // Wait after a sample before reading the status again, shorter than the
  // output data period: no new sample can be ready sooner. Zero uses
  // poll_interval_us.
  uint64_t sample_wait_us;
  // While running, a late or failed read is dropped and retried until no
  // sample arrived for this long; only then it faults. Zero faults at once.
  uint64_t stall_timeout_us;
  // Once ready, issue no reads: the board reads STATUS..accel in the
  // background and the owner passes each frame to Lsm6dsv16xAcceptFrame.
  // False keeps the status-then-sample reads. Needs a nonzero
  // stall_timeout_us.
  bool stream_frames;
} Lsm6dsv16xConfig;

// STATUS_REG (1Eh) to OUTZ_H_A (2Dh), without the command byte.
enum { kLsm6dsv16xStreamFrameSize = 16 };

typedef struct {
  uint64_t token;
  size_t size;
  // Full-duplex frame including command; unused bytes are zero.
  uint8_t tx[13];
} Lsm6dsv16xRequest;

// Caller-owned, single execution context. Fields are private except status,
// fault and pending (diagnostics/abort decision). Do not share with an ISR.
// The transport owns its copied request and RX storage until hardware drains.
typedef struct {
  Lsm6dsv16xStatus status;
  Lsm6dsv16xFault fault;
  bool pending;
  bool initialized;
  Lsm6dsv16xConfig config;
  ImuLatest latest;
  uint64_t last_now_us;
  uint64_t started_us;
  uint64_t wait_since_us;
  uint64_t status_wait_us;
  uint64_t issued_us;
  uint64_t sample_since_us;
  uint64_t last_good_us;  // Entering ready or the last accepted sample.
  uint32_t dropped_reads;  // Diagnostics: reads given up and retried.
  // Diagnostics: status or sample bytes the chip cannot send (floating MISO).
  uint32_t floating_reads;
  bool drain;              // The pending read must be cancelled, then retried.
  // A read was dropped (failed, floating, late) since the last good sample.
  bool dropped_since_good;
  // The fault is a SampleTimeout where every read worked and STATUS only said
  // "no new sample". Kept through the restart; cleared on
  // entering Ready or by any other fault.
  bool no_sample_only;
  // the fault began at the stall check (no good sample for
  // stall_timeout_us, whatever the reads did). Kept through the restart and
  // its bus or timeout faults; cleared on entering Ready or by an identity,
  // readback, clock or token fault.
  bool stalled;
  uint64_t token;
  size_t transfer_size;
  size_t config_index;
  int32_t step;
  uint8_t ready_bits;
  uint8_t accel_fs;
  uint8_t gyro_fs;
} Lsm6dsv16x;

// Construct once, only with no transport/callback referencing this instance.
// Invalid config leaves state unchanged. No hardware access or allocation.
bool Lsm6dsv16xInit(Lsm6dsv16x* state, const Lsm6dsv16xConfig* config);

// Explicit start/restart from Stopped/Faulted, after stable power and primary
// bank ownership. Fails while a request is outstanding. Keeps token/generation
// continuity; invalidates previous readings. now_us is monotonic and extended.
bool Lsm6dsv16xStart(Lsm6dsv16x* state, uint64_t now_us);

// Call periodically even if the shared bus is busy, to enforce deadlines.
// bus_granted means the sole bus owner has reserved IMU CS/mode0-or-3/8-bit
// access and can start this request immediately. Returns at most one request;
// false leaves output untouched. Poll never touches output after returning.
// On Faulted + pending, cancel/drain the transport before completing it below.
bool Lsm6dsv16xPoll(Lsm6dsv16x* state, uint64_t now_us, bool bus_granted,
                    Lsm6dsv16xRequest* output);

// Report once, only AFTER SPI EOT/CS release (or cancellation has drained DMA).
// Even writes return a full-duplex frame of the requested size on success.
// Matching completion releases pending; stale/duplicate tokens are ignored.
// At or after a deadline: discard, fault, invalidate; never publish late data.
// For a cancelled/failed transfer pass success=false, rx=NULL, size=0.
// true means a valid completion advanced the sequence, not necessarily a
// sample.
bool Lsm6dsv16xComplete(Lsm6dsv16x* state, uint64_t token, uint64_t now_us,
                        bool success, const uint8_t* rx, size_t size);

// Copy only from the owning context. Caller supplies max sample age and must
// implement coherent publication to other tasks separately. Time is MCU receive
// time, not the physical measurement instant. No reinitialization on read.
// Microseconds until a poll may issue the next transfer; 0 means poll now and
// UINT32_MAX means nothing until a restart (faulted or stopped).
uint32_t Lsm6dsv16xNextPollUs(const Lsm6dsv16x* state, uint64_t now_us);
bool Lsm6dsv16xSnapshot(const Lsm6dsv16x* state, uint64_t now_us,
                        uint64_t max_age_us, ImuSnapshot* output);

// True while faulted (or restarting after it) only because samples stopped
// arriving: every read worked and STATUS said "not ready".
// A transfer failure, floating read, readback or identity fault is false.
bool Lsm6dsv16xNoSampleOnly(const Lsm6dsv16x* state);
// faulted or restarting after a stall-check outage, including
// one with failed or hung reads. See `stalled`.
bool Lsm6dsv16xStalled(const Lsm6dsv16x* state);

// Ready with stream_frames: the board reads, the owner hands over frames.
bool Lsm6dsv16xStreaming(const Lsm6dsv16x* state);
// One frame read in the background, received_us the time its transfer ended
// on the owner's clock. A sample is published with that time; STATUS without
// a sample is ignored; a floating read is counted and dropped. Enforces the
// stall deadline like Poll. True when a sample was published.
bool Lsm6dsv16xAcceptFrame(Lsm6dsv16x* state, uint64_t now_us,
                           uint64_t received_us, const uint8_t* frame,
                           size_t size);
// Background reads that failed since the last call: dropped, like a failed
// read, so a stall after them is not a "samples only stopped" fault.
void Lsm6dsv16xStreamDropped(Lsm6dsv16x* state, uint32_t count);

#endif  // HUIYA_CORE_INC_LSM6DSV16X_H_
