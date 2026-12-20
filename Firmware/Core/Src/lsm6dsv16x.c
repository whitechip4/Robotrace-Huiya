#include "lsm6dsv16x.h"

#include "lsm6dsv16x_protocol.h"

typedef enum {
  kBootWait,
  kIdentity,
  kStopAccel,
  kStopGyro,
  kReset,
  kResetCheck,
  kResetWait,
  kConfigWrite,
  kConfigRead,
  kSettleWait,
  kDiscard,
  kStatus,
  kStatusWait,
  kSample,
  // Ready, with reads done by the board in the background:
  // nothing is issued; Lsm6dsv16xAcceptFrame takes the frames.
  kStream
} Step;

// ST DS13510 Rev 4: IF_CFG, CTRL3/4/6/8/1/2. Configure after SW_RESET;
// FIFO and unused embedded/EIS/OIS functions retain their reset defaults.
static const uint8_t kRegisters[] = {0x03, 0x12, 0x13, 0x15, 0x17, 0x10, 0x11};
static const uint8_t kValues[] = {0x01, 0x44, 0x08, 0x00, 0x00, 0x0a, 0x0a};
static const size_t kSettingCount = sizeof(kRegisters) / sizeof(kRegisters[0]);

// STATUS_REG (DS13510 Rev 4, 9.28): bit 6 is fixed 0; OIS_DRDY, GDA_EIS and
// AH_QVARDA stay 0 while OIS, EIS and Qvar keep their reset (off) settings.
// A floating MISO (solder crack, lost IMU power; the IMU is soldered to the
// board) reads 0xff, so any of these set means the byte did not come from the
// chip.
static const uint8_t kStatusZeroBits = 0x78U;

// All twelve output bytes 0xff: -1 LSB on every gyro and accel axis, which a
// chip under gravity cannot report. A floating MISO reads exactly this.
static bool FloatingFrame(const uint8_t* rx, size_t size) {
  for (size_t i = 1; i < size; ++i) {
    if (rx[i] != 0xffU) {
      return false;
    }
  }
  return true;
}

static uint8_t Setting(const Lsm6dsv16x* state) {
  if (state->config_index == 3) {
    return state->gyro_fs;
  }
  if (state->config_index == 4) {
    return state->accel_fs;
  }
  return kValues[state->config_index];
}

static bool Fail(Lsm6dsv16x* state, Lsm6dsv16xFault fault) {
  // an outage stays one through bus and timeout faults, and
  // through the identity and readback faults of the restarts in it; only the
  // next Ready ends it. A clock or token fault ends it at once.
  if (fault == kLsm6dsv16xClockFault || fault == kLsm6dsv16xTokenExhausted) {
    state->stalled = false;
  }
  // Keep the first cause and pending ownership until the transport drains.
  if (state->status != kLsm6dsv16xFaulted) {
    state->fault = fault;
    state->status = kLsm6dsv16xFaulted;
    state->no_sample_only = false;
    ImuLatestInvalidate(&state->latest);
  }
  return false;
}

// A read that cannot be used, while samples are still recent.
static bool MayRetry(const Lsm6dsv16x* state) {
  return state->status == kLsm6dsv16xReady &&
         state->config.stall_timeout_us != 0 &&
         (state->step == kStatus || state->step == kSample ||
          state->step == kStream);
}

// Drops the read: the next status poll decides what to fetch.
static void Retry(Lsm6dsv16x* state, uint64_t now_us) {
  ++state->dropped_reads;
  state->dropped_since_good = true;
  state->drain = false;
  state->step = kStatusWait;
  state->status_wait_us = state->config.poll_interval_us;
  state->wait_since_us = now_us;
}

static bool AdvanceClock(Lsm6dsv16x* state, uint64_t now_us) {
  if (state->status == kLsm6dsv16xFaulted ||
      state->status == kLsm6dsv16xStopped) {
    return false;
  }
  if (now_us < state->last_now_us) {
    return Fail(state, kLsm6dsv16xClockFault);
  }
  state->last_now_us = now_us;
  return true;
}

static bool Tick(Lsm6dsv16x* state, uint64_t now_us) {
  if (!AdvanceClock(state, now_us)) {
    return false;
  }
  if (state->status == kLsm6dsv16xStarting &&
      now_us - state->started_us >= state->config.startup_timeout_us) {
    return Fail(state, kLsm6dsv16xStartupTimeout);
  }
  if (state->status == kLsm6dsv16xReady &&
      state->config.stall_timeout_us != 0 &&
      now_us - state->last_good_us >= state->config.stall_timeout_us) {
    // Samples only stopped when no read was dropped and none is hanging.
    const bool hung = state->drain ||
                      (state->pending && now_us - state->issued_us >=
                                             state->config.transfer_timeout_us);
    const bool no_sample = !state->dropped_since_good && !hung;
    Fail(state, kLsm6dsv16xSampleTimeout);
    state->no_sample_only = no_sample;
    state->stalled = true;
    return false;
  }
  const bool sample_expired =
      state->step == kSample &&
      now_us - state->sample_since_us >= state->config.sample_timeout_us;
  const bool transfer_expired =
      state->pending &&
      now_us - state->issued_us >= state->config.transfer_timeout_us;
  if (!sample_expired && !transfer_expired) {
    return true;
  }
  if (MayRetry(state)) {
    // The caller drains a pending read; a stale sample is never published.
    if (state->pending) {
      state->drain = true;
    } else {
      Retry(state, now_us);
    }
    return false;
  }
  return Fail(state, sample_expired ? kLsm6dsv16xSampleTimeout
                                    : kLsm6dsv16xTransferTimeout);
}

bool Lsm6dsv16xInit(Lsm6dsv16x* state, const Lsm6dsv16xConfig* config) {
  if (state == NULL || config == NULL || config->boot_wait_us == 0 ||
      config->settle_wait_us == 0 || config->poll_interval_us == 0 ||
      config->transfer_timeout_us == 0 || config->sample_timeout_us == 0 ||
      config->startup_timeout_us <= config->boot_wait_us ||
      config->startup_timeout_us - config->boot_wait_us <=
          config->settle_wait_us ||
      // Background frames are only checked against the stall deadline.
      (config->stream_frames && config->stall_timeout_us == 0)) {
    return false;
  }
  static const int32_t kAccelRanges[] = {2, 4, 8, 16};
  static const int32_t kGyroRanges[] = {125, 250, 500, 1000, 2000, 4000};
  static const uint8_t kGyroFs[] = {0, 1, 2, 3, 4, 12};
  static const float kAccelSensitivity[] = {0.061f, 0.122f, 0.244f, 0.488f};
  static const float kGyroSensitivity[] = {4.375f, 8.75f, 17.5f, 35, 70, 140};
  static const float kMps2PerMg = 0.00980665f;
  static const float kRadPerMillidegree = 0.000017453292519943295f;
  Lsm6dsv16x next = {0};
  ImuConversion conversion = {0};
  for (size_t i = 0; i < sizeof(kAccelRanges) / sizeof(kAccelRanges[0]); ++i) {
    if (config->accel_range_g == kAccelRanges[i]) {
      next.accel_fs = (uint8_t)i;
      conversion.accel_mps2_per_lsb = kAccelSensitivity[i] * kMps2PerMg;
    }
  }
  for (size_t i = 0; i < sizeof(kGyroRanges) / sizeof(kGyroRanges[0]); ++i) {
    if (config->gyro_range_dps == kGyroRanges[i]) {
      next.gyro_fs = kGyroFs[i];
      conversion.gyro_rad_s_per_lsb = kGyroSensitivity[i] * kRadPerMillidegree;
    }
  }
  if (!ImuLatestInit(&next.latest, &conversion)) {
    return false;
  }
  next.config = *config;
  next.initialized = true;
  next.status = kLsm6dsv16xStopped;
  *state = next;
  return true;
}

bool Lsm6dsv16xStart(Lsm6dsv16x* state, uint64_t now_us) {
  if (state == NULL || !state->initialized || state->pending ||
      (state->status != kLsm6dsv16xStopped &&
       state->status != kLsm6dsv16xFaulted)) {
    return false;
  }
  if (now_us < state->last_now_us) {
    return Fail(state, kLsm6dsv16xClockFault);
  }
  ImuLatestInvalidate(&state->latest);
  state->last_now_us = now_us;
  state->started_us = now_us;
  state->wait_since_us = now_us;
  state->config_index = 0;
  state->ready_bits = 0;
  state->step = kBootWait;
  state->status_wait_us = state->config.poll_interval_us;
  state->status = kLsm6dsv16xStarting;
  state->fault = kLsm6dsv16xNoFault;
  state->drain = false;
  return true;
}

bool Lsm6dsv16xPoll(Lsm6dsv16x* state, uint64_t now_us, bool bus_granted,
                    Lsm6dsv16xRequest* output) {
  if (state == NULL || !state->initialized || !Tick(state, now_us) ||
      state->pending || !bus_granted || output == NULL) {
    return false;
  }
  // Wait states consume no CPU between calls and never add to a timestamp.
  const uint64_t elapsed = now_us - state->wait_since_us;
  if (state->step == kBootWait) {
    if (elapsed < state->config.boot_wait_us) {
      return false;
    }
    state->step = kIdentity;
  } else if (state->step == kResetWait || state->step == kStatusWait) {
    const uint64_t wait = state->step == kStatusWait
                              ? state->status_wait_us
                              : state->config.poll_interval_us;
    if (elapsed < wait) {
      return false;
    }
    state->step = state->step == kResetWait ? kResetCheck : kStatus;
  } else if (state->step == kSettleWait) {
    if (elapsed < state->config.settle_wait_us) {
      return false;
    }
    state->step = kDiscard;
  } else if (state->step == kStream) {
    return false;
  }
  Lsm6dsv16xRequest next = {0};
  next.size = 2;
  switch (state->step) {
    case kIdentity:
      next.tx[0] = (uint8_t)(kLsm6dsv16xWhoAmIReg | 0x80);
      break;
    case kStopAccel:
      next.tx[0] = 0x10;
      break;
    case kStopGyro:
      next.tx[0] = 0x11;
      break;
    case kReset:
      next.tx[0] = 0x12;
      next.tx[1] = 0x01;
      break;
    case kResetCheck:
      next.tx[0] = 0x92;
      break;
    case kConfigWrite:
      next.tx[0] = kRegisters[state->config_index];
      next.tx[1] = Setting(state);
      break;
    case kConfigRead:
      next.tx[0] = (uint8_t)(kRegisters[state->config_index] | 0x80U);
      break;
    case kStatus:
      next.tx[0] = (uint8_t)(kLsm6dsv16xStatusReg | 0x80);
      break;
    case kDiscard:
    case kSample:
      next.size = (size_t)kLsm6dsv16xFrameSize;
      if (!Lsm6dsv16xMakeRead((uint8_t)kLsm6dsv16xGyroReg, next.size - 1,
                              next.tx, sizeof(next.tx))) {
        return Fail(state, kLsm6dsv16xTransferFault);
      }
      break;
    default:
      return Fail(state, kLsm6dsv16xTransferFault);
  }
  if (state->token == UINT64_MAX) {
    return Fail(state, kLsm6dsv16xTokenExhausted);
  }
  next.token = ++state->token;
  state->issued_us = now_us;
  state->transfer_size = next.size;
  state->pending = true;
  *output = next;
  return true;
}

bool Lsm6dsv16xComplete(Lsm6dsv16x* state, uint64_t token, uint64_t now_us,
                        bool success, const uint8_t* rx, size_t size) {
  if (state == NULL || !state->initialized || !state->pending ||
      token != state->token) {
    return false;
  }
  // A bad read counts as dropped even when the stall fault fires in this Tick.
  if (!success || rx == NULL || size != state->transfer_size ||
      (state->step == kStatus && (rx[1] & kStatusZeroBits) != 0U) ||
      (state->step == kSample && FloatingFrame(rx, size))) {
    state->dropped_since_good = true;
  }
  const bool in_time = Tick(state, now_us);
  state->pending = false;  // Caller guarantees this transport has drained.
  if (state->drain) {
    Retry(state, now_us);
    return false;
  }
  if (!in_time) {
    return false;
  }
  // A byte the chip cannot send (floating MISO) is an unusable read: dropped
  // and retried like a failed transfer, so one bad read never stops the run;
  // if it lasts the stall time the driver faults and restarts (WHO_AM_I then
  // fails), and the supervisor goes Fatal after 3 s without a sample.
  const bool floating =
      success && rx != NULL && size == state->transfer_size &&
      ((state->step == kStatus && (rx[1] & kStatusZeroBits) != 0U) ||
       (state->step == kSample && FloatingFrame(rx, size)));
  if (floating) {
    ++state->floating_reads;
  }
  if (!success || rx == NULL || size != state->transfer_size || floating) {
    if (MayRetry(state)) {
      Retry(state, now_us);
      return false;
    }
    return Fail(state, kLsm6dsv16xTransferFault);
  }
  state->wait_since_us = now_us;
  switch (state->step) {
    case kIdentity:
      if (rx[1] != kLsm6dsv16xWhoAmIValue) {
        return Fail(state, kLsm6dsv16xIdentityFault);
      }
      state->step = kStopAccel;
      break;
    case kStopAccel:
      state->step = kStopGyro;
      break;
    case kStopGyro:
      state->step = kReset;
      break;
    case kReset:
      state->step = kResetCheck;
      break;
    case kResetCheck:
      state->step = (rx[1] & 1U) != 0 ? kResetWait : kConfigWrite;
      break;
    case kConfigWrite:
      state->step = kConfigRead;
      break;
    case kConfigRead:
      // Complete register values include documented reset values for unused
      // fields. Changed settings must not silently alter sample scaling.
      if (rx[1] != Setting(state)) {
        return Fail(state, kLsm6dsv16xReadbackFault);
      }
      ++state->config_index;
      state->step =
          state->config_index < kSettingCount ? kConfigWrite : kSettleWait;
      break;
    case kDiscard:
      state->status = kLsm6dsv16xReady;
      state->step = state->config.stream_frames ? kStream : kStatus;
      state->last_good_us = now_us;
      state->dropped_since_good = false;
      state->no_sample_only = false;
      state->stalled = false;
      break;
    case kStatus:
      state->ready_bits = (uint8_t)(rx[1] & 3U);
      state->step = state->ready_bits != 0 ? kSample : kStatusWait;
      state->status_wait_us = state->config.poll_interval_us;
      state->sample_since_us = now_us;
      break;
    case kSample: {
      ImuRawSample sample;
      if (!Lsm6dsv16xDecodeSample(state->ready_bits, rx, size, &sample) ||
          ImuLatestAccept(&state->latest, &sample, now_us) != kImuUpdated) {
        return Fail(state, kLsm6dsv16xTransferFault);
      }
      state->last_good_us = now_us;
      state->dropped_since_good = false;
      state->step = kStatusWait;
      state->status_wait_us = state->config.sample_wait_us != 0
                                  ? state->config.sample_wait_us
                                  : state->config.poll_interval_us;
      break;
    }
    default:
      return Fail(state, kLsm6dsv16xTransferFault);
  }
  return true;
}

uint32_t Lsm6dsv16xNextPollUs(const Lsm6dsv16x* state, uint64_t now_us) {
  if (state == NULL || !state->initialized || state->pending ||
      now_us < state->wait_since_us) {
    return 0;
  }
  if (state->status == kLsm6dsv16xFaulted ||
      state->status == kLsm6dsv16xStopped) {
    return UINT32_MAX;  // Nothing to poll until a restart.
  }
  uint64_t wait;
  switch (state->step) {
    case kBootWait:
      wait = state->config.boot_wait_us;
      break;
    case kResetWait:
      wait = state->config.poll_interval_us;
      break;
    case kSettleWait:
      wait = state->config.settle_wait_us;
      break;
    case kStatusWait:
      wait = state->status_wait_us;
      break;
    case kStream:
      // Frames wake the owner; only the stall deadline needs a wake.
      wait = state->config.stall_timeout_us;  // Nonzero: Init checks it.
      if (now_us < state->last_good_us) {
        return 0;
      }
      {
        const uint64_t since = now_us - state->last_good_us;
        const uint64_t left = since >= wait ? 0 : wait - since;
        return left > UINT32_MAX ? UINT32_MAX : (uint32_t)left;
      }
    default:
      return 0;
  }
  const uint64_t elapsed = now_us - state->wait_since_us;
  if (elapsed >= wait) {
    return 0;
  }
  const uint64_t left = wait - elapsed;
  return left > UINT32_MAX ? UINT32_MAX : (uint32_t)left;
}

bool Lsm6dsv16xSnapshot(const Lsm6dsv16x* state, uint64_t now_us,
                        uint64_t max_age_us, ImuSnapshot* output) {
  return state != NULL && state->initialized &&
         ImuLatestSnapshot(&state->latest, now_us, max_age_us, output);
}

bool Lsm6dsv16xStreaming(const Lsm6dsv16x* state) {
  return state != NULL && state->initialized &&
         state->status == kLsm6dsv16xReady && state->step == kStream;
}

void Lsm6dsv16xStreamDropped(Lsm6dsv16x* state, uint32_t count) {
  if (!Lsm6dsv16xStreaming(state) || count == 0U) {
    return;
  }
  state->dropped_reads += count;
  state->dropped_since_good = true;
}

bool Lsm6dsv16xAcceptFrame(Lsm6dsv16x* state, uint64_t now_us,
                           uint64_t received_us, const uint8_t* frame,
                           size_t size) {
  if (!Lsm6dsv16xStreaming(state) || frame == NULL ||
      size != kLsm6dsv16xStreamFrameSize || !AdvanceClock(state, now_us)) {
    return false;
  }
  // The owner polls for stalls after draining the completed DMA frame.
  // Judge the gap from the hardware receipt time, even after a late wake.
  // [0] STATUS_REG, [1] reserved, [2..3] OUT_TEMP, [4..15] gyro then accel:
  // from [3] on it is the 13-byte sample frame with [3] as its command slot.
  const uint8_t* sample_frame = &frame[3];
  const uint8_t status = frame[0];
  if ((status & kStatusZeroBits) != 0U ||
      FloatingFrame(sample_frame, (size_t)kLsm6dsv16xFrameSize)) {
    ++state->floating_reads;
    ++state->dropped_reads;
    state->dropped_since_good = true;
    return false;
  }
  const uint8_t ready = (uint8_t)(status & 3U);
  if (ready == 0U) {
    return false;  // No new sample since the last read: not a failure.
  }
  // The board's time can lag one rounding behind the last one taken.
  if (received_us > now_us) {
    received_us = now_us;
  }
  if (received_us < state->last_good_us) {
    received_us = state->last_good_us;
  }
  ImuRawSample sample;
  if (!Lsm6dsv16xDecodeSample(ready, sample_frame, (size_t)kLsm6dsv16xFrameSize,
                              &sample) ||
      ImuLatestAccept(&state->latest, &sample, received_us) != kImuUpdated) {
    return Fail(state, kLsm6dsv16xTransferFault);
  }
  state->last_good_us = received_us;
  state->dropped_since_good = false;
  return true;
}

bool Lsm6dsv16xStalled(const Lsm6dsv16x* state) {
  return state != NULL && state->initialized && state->stalled &&
         (state->status == kLsm6dsv16xFaulted ||
          state->status == kLsm6dsv16xStarting);
}

bool Lsm6dsv16xNoSampleOnly(const Lsm6dsv16x* state) {
  return state != NULL && state->initialized && state->no_sample_only &&
         (state->status == kLsm6dsv16xFaulted ||
          state->status == kLsm6dsv16xStarting);
}
