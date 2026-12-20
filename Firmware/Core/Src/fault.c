#include "fault.h"

// Explicit section + linker KEEP retain IDs and text even before target
// supervisor integration. Arrays embed strings: no RAM pointers or copies.
const FaultEntry kFaultEntries[] __attribute__((section(".fault_catalog"),
                                                used)) = {
    {kFaultNone, "No machine error", "supervisor", "No action"},
    {kFaultGyroCalConfig, "Invalid gyro calibration config", "gyro_cal.c",
     "Check calibration parameters"},
    {kFaultGyroCalClock, "Gyro calibration clock fault", "gyro_cal.c",
     "Check monotonic clock"},
    {kFaultGyroCalTimeout, "Gyro calibration timed out", "gyro_cal.c",
     "Keep still and restart calibration"},
    {kFaultImuIdentity, "IMU identity mismatch", "lsm6dsv16x.c",
     "Check power, wiring and part"},
    {kFaultImuReadback, "IMU register mismatch", "lsm6dsv16x.c",
     "Check SPI and configuration"},
    {kFaultImuTransfer, "IMU transfer failed", "lsm6dsv16x.c",
     "Check SPI DMA and bus ownership"},
    {kFaultImuTransferTimeout, "IMU transfer timed out", "lsm6dsv16x.c",
     "Check SPI DMA completion"},
    {kFaultImuStartupTimeout, "IMU startup timed out", "lsm6dsv16x.c",
     "Check power and initialization"},
    {kFaultImuSampleTimeout, "IMU sample timed out", "lsm6dsv16x.c",
     "Check sensor and bus scheduling"},
    {kFaultImuClock, "IMU clock fault", "lsm6dsv16x.c",
     "Check monotonic clock"},
    {kFaultImuToken, "IMU token exhausted", "lsm6dsv16x.c",
     "Restart only with transport drained"},
    {kFaultFocNotCalibrated, "Motor angle not calibrated", "foc.c",
     "Calibrate before enabling motor"},
    {kFaultFocDriver, "Motor driver nFAULT", "foc.c",
     "Check driver status and wiring"},
    {kFaultFocSample, "FOC current sample invalid", "foc.c",
     "Check ADC freshness and sequence"},
    {kFaultFocBus, "Motor bus voltage invalid", "foc.c",
     "Check battery and bus voltage"},
    {kFaultFocOvercurrent, "Motor overcurrent", "foc.c",
     "Inspect motor and current sensing"},
    {kFaultFocInput, "FOC command invalid", "foc.c", "Check current command"},
    {kFaultFocTiming, "FOC deadline missed", "foc.c", "Check ISR scheduling"},
    {kFaultVelocityInput, "Velocity command invalid", "velocity.c",
     "Check upstream control status"},
    {kFaultVelocitySample, "Velocity sample invalid", "velocity.c",
     "Check encoder and gyro snapshots"},
    {kFaultVelocityTiming, "Velocity deadline missed", "velocity.c",
     "Check control scheduling"},
    {kFaultVelocityNotReady, "Motor drive not permitted", "velocity.c",
     "Complete startup and safety checks"},
    {kFaultEncoder, "Encoder sample invalid", "velocity adapter",
     "Check encoders and timestamps"},
    {kFaultGyro, "Gyro sample invalid", "velocity adapter",
     "Check IMU status and timestamps"},
    {kFaultLineLost, "Line loss timeout", "line_track.c",
     "Inspect line and steering response"},
    {kFaultLineSample, "Line sample invalid", "line_track.c",
     "Check ADC sequence and freshness"},
    {kFaultGateInput, "Run supervisor input invalid", "run_gate.c",
     "Check marker and motion snapshots"},
    {kFaultGateTiming, "Run supervisor deadline missed", "run_gate.c",
     "Check control scheduling"},
    {kFaultGateReverse, "Unexpected reverse distance", "run_gate.c",
     "Check encoders and drive direction"},
    {kFaultGateEvent, "Marker event stream invalid", "run_gate.c",
     "Check event sequence and timestamps"},
    {kFaultGateOverrun, "Goal stop distance exceeded", "run_gate.c",
     "Check braking and distance sensing"},
    {kFaultGateRollback, "Rolled back into goal line", "run_gate.c",
     "Check braking and hold control"},
    {kFaultRouteStart, "Start alignment unavailable", "route_start.c",
     "Check start line observations and placement"},
    {kFaultRouteGuard, "Advanced route guard stop", "route_guard.c",
     "Inspect visibility, pose and guard reason"},
    {kFaultRecordInput, "Route input invalid", "route_record.c",
     "Check recording snapshots"},
    {kFaultRecordOdometry, "Route odometry invalid", "route_record.c",
     "Check encoder and gyro snapshots"},
    {kFaultRecordTiming, "Route timestamp invalid", "route_record.c",
     "Check record scheduling and clock"},
    {kFaultRecordReverse, "Reverse during route recording", "route_record.c",
     "Discard route and check drive"},
    {kFaultRecordPoints, "Route point buffer full", "route_record.c",
     "Increase interval or shorten route"},
    {kFaultRecordEvents, "Route event buffer full", "route_record.c",
     "Inspect marker stream"},
    {kFaultRecordEvent, "Route event invalid", "route_record.c",
     "Inspect marker sequence"},
    {kFaultRecordGap, "Route point gap above 0.1 m", "route_record.c",
     "Check record polling and encoders"},
    {kFaultRecordAccept, "Route record not acceptable", "route_record.c",
     "Inspect record density and events"},
    {kFaultUnknown, "Unknown machine error", "supervisor",
     "Check firmware and fault detail"},
};
const size_t kFaultEntryCount =
    sizeof(kFaultEntries) / sizeof(kFaultEntries[0]);

const FaultEntry* FaultLookup(uint16_t code) {
  for (size_t i = 0; i < kFaultEntryCount; ++i) {
    if (kFaultEntries[i].code == code) {
      return &kFaultEntries[i];
    }
  }
  return &kFaultEntries[kFaultEntryCount - 1];
}
void FaultRaise(FaultRecord* r, uint16_t code, uint16_t detail,
                uint64_t now_us) {
  if (r != NULL && r->code == kFaultNone && code != kFaultNone) {
    r->code = FaultLookup(code)->code;
    r->detail = detail;
    r->first_us = now_us;
  }
}
bool FaultClear(FaultRecord* r, bool drive_disabled) {
  if (r == NULL || !drive_disabled) {
    return false;
  }
  *r = (FaultRecord){0};
  return true;
}
