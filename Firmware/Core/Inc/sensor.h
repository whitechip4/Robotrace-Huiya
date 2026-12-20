#ifndef HUIYA_SENSOR_H
#define HUIYA_SENSOR_H
#include <stdbool.h>
#include <stdint.h>
enum { kSensorChannels = 20 };
/* Settle times. The LED is on for the ON settle and the ON
   scan only, so the ON settle is the photo-transistor settle plus a small
   margin. Robot (diag line_settle against the 300 us plateau):
   white settles from 50 us, black (the lowest photocurrent, standing in for
   the raised board) needs about 112 us from the LED on for CH0 and the
   markers, as the GP2S700HCP's response (20 us typical, 100 us maximum with
   RL = 1 kOhm) slows at low light. 120 us is the production value,
   provisional until the frame check (spec step 4). Build with
   -DHUIYA_SENSOR_ON_SETTLE_US=100 for that check. */
#ifndef HUIYA_SENSOR_ON_SETTLE_US
#define HUIYA_SENSOR_ON_SETTLE_US 120
#endif
/* The OFF settle is the same photo-transistor decay seen the other way, so
   it is never shorter than the ON settle. It is
   outside the LED window; it follows the ON settle unless set apart. */
#ifndef HUIYA_SENSOR_OFF_SETTLE_US
#define HUIYA_SENSOR_OFF_SETTLE_US HUIYA_SENSOR_ON_SETTLE_US
#endif
/* In a set both settles are timed by the hardware: the ON
   settle by TIM17 and the SPI4 frame count (sensor_board.h), the OFF settle
   by the board's start, which refuses a start within it of the previous
   scheduled LED off. */
enum {
  kSensorOffSettleUs = HUIYA_SENSOR_OFF_SETTLE_US,
  kSensorOnSettleUs = HUIYA_SENSOR_ON_SETTLE_US
};
/* A set past its expected end, a release still busy, a battery read and a
   fault's battery read are looked at every kSensorSlowRepollUs:
   never a busy loop in the owner's task. */
enum { kSensorSlowRepollUs = 50 };
// Up to 300 us keeps the runtime's LED cap (twice its estimate) below 1 ms.
_Static_assert(kSensorOnSettleUs >= 20 && kSensorOnSettleUs <= 300,
               "ON settle outside 20..300 us");
_Static_assert(kSensorOffSettleUs >= kSensorOnSettleUs &&
                   kSensorOffSettleUs <= 300,
               "OFF settle shorter than the ON settle or above 300 us");
typedef enum { kSensorBusy, kSensorDone, kSensorError } SensorStatus;
/* One set: one OFF
   and one ON scan of the 16 line channels in one SPI4 transfer, plus the four
   marker conversions of each, with the LED switched by the hardware. `number`
   is the board's set number (never 0, increasing by one per started set);
   `permit` the request number the start carried. Times are raw DWT cycles:
   right after the start, and the centre of the ON holds (the set's time).
   `cause` is the board's bit set of why it is invalid (sensor_board.h,
   kSensorBoardSet*); valid only with no cause. */
typedef struct {
  uint32_t number, permit;
  uint32_t start_cycles, time_cycles, length_cycles, cause;
  bool valid;
  uint16_t off[kSensorChannels], on[kSensorChannels];
} SensorSet;
// The flag held by SensorIo.take (battery or a fault retry), not by a set.
enum { kSensorHeldTaken = UINT32_MAX };
/* Causes counted one by one (Sensor.causes): bit i of SensorSet.cause.
   The board defines eight (spi, dma, tag, length, marker late, marker
   missing, suspect, timeout). */
enum { kSensorCauses = 8 };
/* The board, as sensorTask sees it. A set may be started by anyone holding
   the permit (controlTask right after its step, sensorTask itself); only
   sensorTask polls and releases it. */
typedef struct {
  void* context;
  // sensorTask's own start (screen period, backup); false: refused.
  bool (*start)(void*, uint32_t permit);
  // The flag alone, for a battery read or a fault retry; false: busy.
  bool (*take)(void*);
  // The request number starts must carry; 0 lets nothing start.
  void (*set_permit)(void*, uint32_t permit);
  // Who holds the flag: 0 nobody, kSensorHeldTaken take(), else a set number.
  uint32_t (*held)(void*);
  /* The held set: Busy until it is complete or overdue, then Done (valid)
     or Error (invalid, cause set), the same again until the release. */
  SensorStatus (*set_poll)(void*, SensorSet*);
  /* Returns the flag: Busy (kept, call again), Done (hardware idle) or
     Error (SPI4 not idle: starts refused until a later release, after
     take, reads it back idle). `failed`: count toward the board's reset. */
  SensorStatus (*release)(void*, bool failed);
  // Flag held, no set running (or the set polled): one battery conversion.
  bool (*battery_start)(void*);
  SensorStatus (*battery_poll)(void*, uint16_t*);
  // The time now on the clock of SensorPoll's now_us. NULL uses now_us.
  uint32_t (*now)(void*);
  /* -03: the held set's start on the clock of
     `now`, the clock and the set's age from one clock read, never before
     the real start; false: none, a take, or
     its start still being written. NULL: false (the notice's time). */
  bool (*held_start)(void*, uint32_t* start_us);
} SensorIo;
typedef struct {
  /* period_us: sensorTask's own starts (the runtime times them).
     pulse_max_us: the LED cap the board enforces, kept for the status.
     set_us: start to a set's expected end (the board's overdue time).
     battery_timeout_us: a battery conversion not done by then fails.
     fault_retry_us: a failed release is tried again when the next set is
     due (once), then every fault_retry_us. Zero keeps
     the fault.
     done_us: start to the earliest a set can be complete: a set
     still busy is looked at again then, before set_us. Zero: set_us only;
     else below set_us. */
  uint32_t period_us, pulse_max_us, set_us, battery_timeout_us;
  uint32_t fault_retry_us, done_us;
} SensorConfig;
typedef struct {
  uint32_t generation, completed_us;
  uint16_t off[20], on[20];
} SensorPair;
typedef enum {
  kSensorIdle,
  // A set holds the flag: polled until complete, then released.
  kSensorAcquiring,
  // A release busy (the LED not yet off by itself, a stop settling).
  kSensorStopping,
  // A battery conversion with the flag held (with a polled set, or alone).
  kSensorBattery,
  // A release failed: retried by take() and a release.
  kSensorFault
} SensorPhase;
/* SWD (`swd_peek.py sensor`): the word map is asserted in runtime_board.c.
   Counters:
   completed: sets published (valid, of the current permit, not aborted);
   aborted: valid sets not published (SensorAbort, a quiesce, or a permit
   that changed while they ran), not in failed;
   skipped: SensorRequest not tried (not Idle, or no permit);
   scan_refused: sensorTask's own starts the board refused (busy, settle,
   not ready; the board counts each reason);
   cut: invalid sets, each once; causes[i]: invalid sets with cause bit i
   (a set may have several);
   battery_refused / battery_errors / battery_timeouts: battery reads that
   could not start (the flag busy, the ADC busy), failed or timed out;
   stop_errors: releases that ended in Error (a fault); stop_retries: the
   fault's retries; unreleased: valid sets not published because their
   release ended in Error (also in stop_errors, not in completed).
   failed = cut + battery_refused + battery_errors + battery_timeouts +
   stop_errors. None of them stops anything. */
typedef struct {
  SensorIo io;
  SensorConfig config;
  SensorPhase phase;
  // The newest set number seen, and the request number of the starts.
  uint32_t generation, permit;
  // The phase's start (io clock): a set's notice, a release, a battery
  // start, a fault; and the battery request's time.
  uint32_t mark_us, battery_requested_us;
  uint32_t completed, failed, skipped, aborted, scan_refused, cut;
  uint32_t causes[kSensorCauses];
  uint32_t battery_refused, battery_errors, battery_timeouts;
  uint32_t stop_errors, stop_retries;
  // The last published set: its time (DWT cycles) and start→EOT length.
  uint32_t pair_cycles, length_cycles;
  bool fresh, battery_requested, battery_fresh;
  // The set held now is not published (SensorAbort, a quiesce).
  bool discard;
  // The set held was invalid with a cause toward the board's reset.
  bool set_failed;
  // The fault's early retry is spent, and no release has been Done since.
  bool stop_retried;
  uint16_t battery_code;
  SensorPair pair;
  // A polled valid set, published when its release is done.
  SensorSet candidate;
  bool candidate_held;
  /* a poll of the held set has begun at its earliest
     end (done_us); until then the next wake is the shortest. */
  bool done_looked;
  uint32_t unreleased;
  /* battery conversions done but at either end of the
     12-bit range (0 or kSensorBatteryCodeTop): not taken, the last code
     stays; not in failed. */
  uint32_t battery_dropped;
} Sensor;
enum { kSensorBatteryCodeTop = 4095 };
bool SensorInit(Sensor*, const SensorConfig*, const SensorIo*);
/* Period and LED cap of sensorTask's own starts.
   Accepted in Idle only, as before; false changes nothing. */
bool SensorSetTiming(Sensor*, uint32_t period_us, uint32_t pulse_max_us);
/* The request number every start must carry, for a new demand (0: none).
   A set already running for another number is not published. In a fault
   the board keeps 0 until a release is done (only sensorTask's retry
   takes the flag); that release passes this number on. */
void SensorSetPermit(Sensor*, uint32_t permit);
/* sensorTask's own start of a set (screen period, backup), Idle only and
   with a permit; false: skipped or refused (counted). */
bool SensorRequest(Sensor*, uint32_t now_us);
void SensorPoll(Sensor*, uint32_t now_us);
/* The set held now, if any, is not published: counted in aborted when it
   completes valid. A set is never cancelled (design 10): it ends by itself
   within the board's overdue time. */
void SensorAbort(Sensor*, uint32_t now_us);
/* Intentional optical quiesce (motor or storage exclusive): permit 0, so
   nothing starts, and the set held, if any, is not published. Idle once the
   last set is released, the hardware confirmed idle by that release. False
   in a fault (counters kept). */
bool SensorQuiesce(Sensor*, uint32_t now_us);
bool SensorTake(Sensor*, SensorPair*);
/* A battery read is due (the runtime's period). now_us starts its wait for
   a set to share the flag; a request already pending keeps its time. */
void SensorRequestBattery(Sensor*, uint32_t now_us);
bool SensorTakeBattery(Sensor*, uint16_t*);
/* Microseconds from now_us until SensorPoll has work: a battery read due
   (alone after kSensorBatteryAloneUs without a set), a held set at its
   expected end (then every kSensorSlowRepollUs), a busy release or a battery
   conversion (every kSensorSlowRepollUs), a fault's retry. UINT32_MAX while
   nothing is pending (the owner times its starts; a set started elsewhere
   wakes the owner by its interrupt). */
uint32_t SensorNextWakeUs(const Sensor*, uint32_t now_us);
/* A battery read waits for a set to share its flag for this long, then takes
   the flag alone: the backup start's 2 ms,
   so a run's sets lose no start to the battery while they come. */
enum { kSensorBatteryAloneUs = 2000 };
#endif
