#ifndef HUIYA_CORE_INC_FAULT_MAP_H_
#define HUIYA_CORE_INC_FAULT_MAP_H_
#include "fault.h"
#include "gyro_cal.h"
uint16_t FaultFromGyroCal(GyroCalFault fault);
#include "lsm6dsv16x.h"
uint16_t FaultFromImu(Lsm6dsv16xFault fault);
#include "foc.h"
uint16_t FaultFromFoc(FocFault fault);
#include "velocity.h"
uint16_t FaultFromVelocity(VelocityFault fault);
#include "run_gate.h"
uint16_t FaultFromGate(RunGateFault fault);
#include "route_record.h"
uint16_t FaultFromRecord(RouteRecordFault fault);
#endif  // HUIYA_CORE_INC_FAULT_MAP_H_
