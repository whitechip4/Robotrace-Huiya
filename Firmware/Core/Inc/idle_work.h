// The stopped-state work arbiter: one
// owner at a time among the work that must not overlap while the robot is
// stopped. One 32-bit word holds the owner and every change is a
// compare-and-swap, so background and uartTask (both Low 8) may claim
// concurrently and only one wins. Pure C11 atomics, no RTOS, no I/O; the
// caller owns the state.
//
//   owner \ request   plan    store/inject/uart/tune   run start
//   none              take    take                     take
//   plan              BUSY    BUSY                     cancel the plan, then
//                                                      take (StartRun)
//   store/.../tune    BUSY    BUSY                     BUSY
//   run               BUSY    BUSY                     BUSY
//
// Reads (UART GET/STATUS, OBJ READ of a sealed record, the OLED) never claim;
// the record read lease (RunRecordStateLease, 2 s) stays a read.
// The run is released after the drive is off (the caller's Off), or at once
// when the start is abandoned before any drive (planner_task.h StartRun).
//
// UART changes: this arbiter decides which stopped work may run (the
// source); MotorBoardUartAcquire stays the motor board's own gate against
// sensor-owner commands. Take kIdleUart first, then MotorBoardUartAcquire;
// when the gate refuses, release kIdleUart. Give back in the reverse order
// (MotorBoardUartRelease, then kIdleUart), also when the gate's lease
// lapses. The wiring and its test are.
#ifndef HUIYA_CORE_INC_IDLE_WORK_H_
#define HUIYA_CORE_INC_IDLE_WORK_H_

#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kIdleNone = 0,
  kIdlePlan,    // plannerTask has a command (planner_task.h).
  kIdleStore,   // Flash save, startup check, Flash -> RAM load.
  kIdleInject,  // SWD RAM record injection.
  kIdleUart,    // The stopped ownership lent to UART: SET/SAVE/LOAD, raw
                // catalog 2 (MotorBoardUartAcquire's mutations).
  kIdleTune,    // Stopped tuning: calibration, parameter edits on the robot.
  kIdleRun,     // A run, from its granted start until the drive is off
                // or the start is abandoned before any drive.
  kIdleKinds
} IdleWorkKind;

typedef struct {
  _Atomic uint32_t owner;
} IdleWork;

void IdleWorkInit(IdleWork* work);
// None -> kind. false (BUSY) when another owner holds it, kind is kIdleNone,
// kIdleRun or out of range, or work is NULL. A run starts only through
// PlannerTaskStartRun, which cancels a plan in progress first.
bool IdleWorkClaim(IdleWork* work, IdleWorkKind kind);
// None -> kIdleRun. For PlannerTaskStartRun only (planner_task.c), after it
// has made sure plannerTask does not own the arbiter.
bool IdleWorkClaimRun(IdleWork* work);
// kind -> None only; false (nothing changed) when kind is not the owner.
bool IdleWorkRelease(IdleWork* work, IdleWorkKind kind);
IdleWorkKind IdleWorkOwner(const IdleWork* work);

#endif  // HUIYA_CORE_INC_IDLE_WORK_H_
