// The outside state of the primary run record: one 32-bit word holds the generation g and the state, and every
// transition is a compare-and-swap (LDREX/STREX on the MCU), so only the
// winner moves. A second word, written by the record task alone, returns the
// record's storage: the next generation starts only after the record task
// has published g there, after its last write to the storage.
//
//   Idle(0)          boot.
//   Recording(g)     control, RunRecordStatePrepare (the board's arm). The
//                    record task owns the storage (RunRecordBeginRun on).
//   Finalizing(g)    control, from Recording(g), in the period it published
//                    the ring's end (RunRecordQueueEnd) after the drive Off.
//   Sealed(g)        record task, from Finalizing(g), RunRecordFinish done.
//   Failed(g, why)   record task (a refused finish, a loss) from Recording(g)
//                    or Finalizing(g); or the control watch (below).
//
// Watches, both kept by the control task on the run clock from the Off
// period, not by the record task's round:
//   - completion: 1 s after Off still Recording(g) or Finalizing(g) ->
//     Failed(g, deadline). A completion that comes later loses the swap;
//     the record task then throws its result away (RunRecordAbort).
//   - return: 3 s after Off (completion 1 s + return 2 s) without the return
//     of g, whatever the final state or the record task's heartbeat ->
//     the return expiry is latched in the word until power-off: the storage
//     is never used again, Prepare refuses, readers say the record cannot be
//     read, and the supervisor makes it Fatal. A return after it is unused.
//
// Readers (the result screen, UART) read the word. The UART takes a lease
// on Sealed(g) only once g is returned; it lapses 2 s after the last
// request and Prepare does not pass a live lease. A reader checks the lease
// after each copy (RunRecordStateLeaseHeld) and drops the copy when it lapsed.
//
// Two contracts of the caller:
//   - Off is the section 1.3 Off: the first Off after the run started, not
//     the output being off between the arm and the start. Calling it right
//     after the arm starts the watches early: a wait above 3 s then turns
//     the run Fatal in the middle.
//   - Every now_us comes from one monotonic clock since boot. A clock that
//     goes back wraps the unsigned difference of the watches: Fatal at once.
//
// Writers of the word: control (Prepare, Finalize, the watches), the record
// task (Close) and the UART (the lease bit). Portable C11 atomics, no
// allocation; the caller owns the state.
#ifndef HUIYA_CORE_INC_RUN_RECORD_STATE_H_
#define HUIYA_CORE_INC_RUN_RECORD_STATE_H_

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kRecordIdle = 0,
  kRecordRecording = 1,
  kRecordFinalizing = 2,
  kRecordSealed = 3,
  kRecordFailed = 4,
  kRecordDiscarded = 5  // Explicit operator discard; generation retained.
} RunRecordPhase;

typedef enum {
  kRecordFailNone = 0,
  kRecordFailFinish = 1,    // The record task: a refused finish or a loss.
  kRecordFailDeadline = 2,  // The control watch: not complete Off + 1 s.
} RunRecordFail;

// The watches and the lease, on the run clock (us).
enum {
  kRunRecordCompleteUs = 1000000,  // Off -> Sealed or Failed.
  kRunRecordReturnUs = 3000000,    // Off -> returned (1 s + 2 s).
  kRunRecordLeaseUs = 2000000      // The last UART request -> lapse.
};
// The generation is 24 bits of the word; it wraps to 1 (UART reserves 0).
enum { kRunRecordGenerationMask = 0xFFFFFFu };

typedef struct {
  _Atomic uint32_t word;      // g << 8 | expired << 7 | leased << 6 | ...
  _Atomic uint32_t returned;  // The record task: the last g handed back.
  _Atomic uint32_t lease_deadline_ms;  // The UART: the clock in ms, wraps.
  // The control task only.
  uint64_t off_us;
  uint32_t off_generation;  // The generation whose Off the watches follow.
  bool off_seen;       // The Off period of this generation came.
  bool returned_seen;  // The return came before its deadline.
} RunRecordState;

typedef struct {
  uint32_t generation;
  RunRecordPhase phase;
  RunRecordFail fail;
  bool returned;        // The record task returned this generation.
  bool return_expired;  // Latched: the storage is never read or reused.
  bool leased;
  // Sealed, returned and not expired: the UART may take a lease.
  bool readable;
} RunRecordStateView;

typedef enum {
  kRecordPrepared = 0,
  kRecordPrepareBusy,         // Recording or Finalizing.
  kRecordPrepareNotReturned,  // The record task still owns the storage.
  kRecordPrepareLeased,       // A UART lease is live.
  kRecordPrepareFatal,        // The return expired: until power-off.
  kRecordPrepareInvalid
} RunRecordPrepareResult;

typedef enum {
  kRecordLeaseGranted = 0,  // Taken or renewed for 2 s.
  kRecordLeaseNoRecord,     // Not Sealed (none, running, Failed: the view).
  kRecordLeaseWaitReturn,   // Sealed but not returned yet.
  kRecordLeaseUnreadable,   // The return expired.
  kRecordLeaseInvalid
} RunRecordLeaseResult;

// Boot: Idle(0), generation 0 returned.
void RunRecordStateInit(RunRecordState* state);

// ---- Control task. ----
// The next nonzero generation as Recording, from Idle, Sealed, Failed or
// Discarded with g returned, no live lease (a lapsed one is cleared here) and
// no return expiry. `generation` receives the new generation when prepared.
RunRecordPrepareResult RunRecordStatePrepare(RunRecordState* state,
                                             uint64_t now_us,
                                             uint32_t* generation);
// The Off period (the drive stopped): starts both watches of the current
// generation once, whatever its phase (a record task may have failed it
// early and still owe the return). false: Idle, no generation prepared.
bool RunRecordStateOff(RunRecordState* state, uint64_t now_us);
// In the period the ring's end was published: Recording(g) -> Finalizing(g).
// false: lost the swap (no longer Recording, e.g. Failed by the record task).
bool RunRecordStateFinalize(RunRecordState* state);
// Every control period: the completion and return watches.
void RunRecordStateWatch(RunRecordState* state, uint64_t now_us);

// ---- Record task. ----
// The record task of generation g may write the storage: g is the word's
// generation and not returned yet. A host test checks every write with it.
bool RunRecordStateMayWrite(const RunRecordState* state, uint32_t generation);
// Finalizing(g): the record task may run RunRecordFinish for g now.
bool RunRecordStateFinalizing(const RunRecordState* state, uint32_t generation);
// The record task's result for g: complete -> Sealed(g) from Finalizing(g);
// not complete -> Failed(g, finish) from Recording(g) or Finalizing(g).
// false: lost the swap (already Failed, another generation): the caller
// throws the result away (RunRecordAbort) before it returns the storage.
bool RunRecordStateClose(RunRecordState* state, uint32_t generation,
                         bool complete);
// After the last write to the storage: publishes g as returned (a release
// store: the DMB comes before it).
void RunRecordStateReturn(RunRecordState* state, uint32_t generation);

// ---- Readers. ----
RunRecordStateView RunRecordStateRead(const RunRecordState* state);
// The return expired: the supervisor makes it Fatal.
bool RunRecordStateFatal(const RunRecordState* state);
// UART: takes or renews the lease of Sealed(g) (2 s from now).
RunRecordLeaseResult RunRecordStateLease(RunRecordState* state, uint64_t now_us,
                                         uint32_t* generation);
// UART, after each copy from the storage: the lease of g still holds.
bool RunRecordStateLeaseHeld(const RunRecordState* state, uint32_t generation,
                             uint64_t now_us);
// UART: gives the lease of g back.
void RunRecordStateLeaseEnd(RunRecordState* state, uint32_t generation);
bool RunRecordStateDiscard(RunRecordState* state, uint64_t now_us);
bool RunRecordStateReading(const RunRecordState* state, uint64_t now_us);

// ---- Flash -> RAM load, the background while stopped. ----
// Recording(g+1) under the same conditions as Prepare, so the record is not
// readable, Prepare answers Busy and the loader owns the storage. The
// control task's fields are not touched: the watches stay on the generation
// of the last Off (off_generation) and never act on a loaded generation, so
// a load never runs into the completion or return deadline.
RunRecordPrepareResult RunRecordStateLoadBegin(RunRecordState* state,
                                               uint64_t now_us,
                                               uint32_t* generation);
// Recording(g) -> Sealed(g) when the load passed, Discarded(g) otherwise.
// Then RunRecordStateReturn(g) after the last write to the storage.
bool RunRecordStateLoadEnd(RunRecordState* state, uint32_t generation,
                           bool loaded);

#endif  // HUIYA_CORE_INC_RUN_RECORD_STATE_H_
