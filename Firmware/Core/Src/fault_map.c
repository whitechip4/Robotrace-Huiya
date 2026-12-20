#include "fault_map.h"

uint16_t FaultFromGyroCal(GyroCalFault fault) {
  switch (fault) {
    case kGyroCalNoFault:
      return kFaultNone;
    case kGyroCalBadConfig:
      return kFaultGyroCalConfig;
    case kGyroCalClockFault:
      return kFaultGyroCalClock;
    case kGyroCalTimeout:
      return kFaultGyroCalTimeout;
    default:
      return kFaultUnknown;
  }
}

uint16_t FaultFromImu(Lsm6dsv16xFault fault) {
  switch (fault) {
    case kLsm6dsv16xNoFault:
      return kFaultNone;
    case kLsm6dsv16xIdentityFault:
      return kFaultImuIdentity;
    case kLsm6dsv16xReadbackFault:
      return kFaultImuReadback;
    case kLsm6dsv16xTransferFault:
      return kFaultImuTransfer;
    case kLsm6dsv16xTransferTimeout:
      return kFaultImuTransferTimeout;
    case kLsm6dsv16xStartupTimeout:
      return kFaultImuStartupTimeout;
    case kLsm6dsv16xSampleTimeout:
      return kFaultImuSampleTimeout;
    case kLsm6dsv16xClockFault:
      return kFaultImuClock;
    case kLsm6dsv16xTokenExhausted:
      return kFaultImuToken;
    default:
      return kFaultUnknown;
  }
}

uint16_t FaultFromFoc(FocFault fault) {
  switch (fault) {
    case kFocNoFault:
      return kFaultNone;
    case kFocNotCalibrated:
      return kFaultFocNotCalibrated;
    case kFocDriverFault:
      return kFaultFocDriver;
    case kFocInvalidSample:
      return kFaultFocSample;
    case kFocBusFault:
      return kFaultFocBus;
    case kFocOvercurrent:
      return kFaultFocOvercurrent;
    case kFocInvalidInput:
      return kFaultFocInput;
    case kFocTimingFault:
      return kFaultFocTiming;
    default:
      return kFaultUnknown;
  }
}

uint16_t FaultFromVelocity(VelocityFault fault) {
  switch (fault) {
    case kVelocityNoFault:
      return kFaultNone;
    case kVelocityInvalidInput:
      return kFaultVelocityInput;
    case kVelocityInvalidSample:
      return kFaultVelocitySample;
    case kVelocityTimingFault:
      return kFaultVelocityTiming;
    case kVelocityNotReady:
      return kFaultVelocityNotReady;
    default:
      return kFaultUnknown;
  }
}

uint16_t FaultFromGate(RunGateFault fault) {
  switch (fault) {
    case kGateNoFault:
      return kFaultNone;
    case kGateInvalidInput:
      return kFaultGateInput;
    case kGateTimingFault:
      return kFaultGateTiming;
    case kGateReverseFault:
      return kFaultGateReverse;
    case kGateEventFault:
    // (a): the same code; the detail (the RunGateFault) tells
    // an expired Gate, a sequence gap and a capture loss apart.
    case kGateEventExpired:
    case kGateSequenceGap:
    case kGateCaptureLost:
      return kFaultGateEvent;
    case kGateOverrun:
      return kFaultGateOverrun;
    case kGateRollback:
      return kFaultGateRollback;
    default:
      return kFaultUnknown;
  }
}

uint16_t FaultFromRecord(RouteRecordFault fault) {
  switch (fault) {
    case kRouteNoFault:
      return kFaultNone;
    case kRouteAborted:
      return kFaultNone;  // User Abort is not a failure.
    case kRouteInvalidInput:
      return kFaultRecordInput;
    case kRouteOdometryFault:
      return kFaultRecordOdometry;
    case kRouteTimingFault:
      return kFaultRecordTiming;
    case kRouteReversed:
      return kFaultRecordReverse;
    case kRoutePointOverflow:
      return kFaultRecordPoints;
    case kRouteEventOverflow:
      return kFaultRecordEvents;
    case kRouteEventFault:
      return kFaultRecordEvent;
    case kRoutePointGap:
      return kFaultRecordGap;
    case kRouteNotAccepted:
      return kFaultRecordAccept;
    default:
      return kFaultUnknown;
  }
}
