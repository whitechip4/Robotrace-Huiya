#ifndef HUIYA_CORE_INC_FAULT_H_
#define HUIYA_CORE_INC_FAULT_H_
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Stable external IDs. Never renumber/reuse a released ID.
typedef enum {
  kFaultNone = 0x0000,
  kFaultGyroCalConfig = 0x1101,
  kFaultGyroCalClock = 0x1102,
  kFaultGyroCalTimeout = 0x1103,
  kFaultImuIdentity = 0x1201,
  kFaultImuReadback = 0x1202,
  kFaultImuTransfer = 0x1203,
  kFaultImuTransferTimeout = 0x1204,
  kFaultImuStartupTimeout = 0x1205,
  kFaultImuSampleTimeout = 0x1206,
  kFaultImuClock = 0x1207,
  kFaultImuToken = 0x1208,
  kFaultFocNotCalibrated = 0x2001,
  kFaultFocDriver = 0x2002,
  kFaultFocSample = 0x2003,
  kFaultFocBus = 0x2004,
  kFaultFocOvercurrent = 0x2005,
  kFaultFocInput = 0x2006,
  kFaultFocTiming = 0x2007,
  kFaultVelocityInput = 0x3001,
  kFaultVelocitySample = 0x3002,
  kFaultVelocityTiming = 0x3003,
  kFaultVelocityNotReady = 0x3004,
  kFaultEncoder = 0x3101,
  kFaultGyro = 0x3102,
  kFaultLineLost = 0x3103,
  kFaultLineSample = 0x3104,
  kFaultGateInput = 0x4001,
  kFaultGateTiming = 0x4002,
  kFaultGateReverse = 0x4003,
  kFaultGateEvent = 0x4004,
  kFaultGateOverrun = 0x4005,
  kFaultGateRollback = 0x4006,
  kFaultRouteGuard = 0x4101,
  // Historical diagnostic for older logs.
  kFaultRouteStart = 0x4102,
  kFaultRecordInput = 0x5001,
  kFaultRecordOdometry = 0x5002,
  kFaultRecordTiming = 0x5003,
  kFaultRecordReverse = 0x5004,
  kFaultRecordPoints = 0x5005,
  kFaultRecordEvents = 0x5006,
  kFaultRecordEvent = 0x5007,
  kFaultRecordGap = 0x5008,
  kFaultRecordAccept = 0x5009,
  kFaultUnknown = 0xffff,
} FaultCode;
typedef struct {
  uint16_t code;
  char label[40];
  char source[28];
  char action[48];
} FaultEntry;
typedef struct {
  uint16_t code;
  uint16_t
      detail;  // Local fault or instance; interpretation is source-specific.
  uint64_t first_us;
} FaultRecord;
extern const FaultEntry kFaultEntries[];
extern const size_t kFaultEntryCount;
const FaultEntry* FaultLookup(uint16_t code);
// First cause wins. Caller owns synchronization (one record per ISR/task,
// merged by the supervisor); these functions do not disable interrupts.
void FaultRaise(FaultRecord* record, uint16_t code, uint16_t detail,
                uint64_t now_us);
bool FaultClear(FaultRecord* record, bool drive_disabled);
#endif  // HUIYA_CORE_INC_FAULT_H_
