#include "trace_codes.h"

#if HUIYA_TRACE_ENABLED
static const TraceCodeInfo kCodes[] = {
    {kTraceCurrentFreshness, "current_freshness", "age_us", "flags"},
    {kTraceCurrentDeadline, "current_deadline", "elapsed_us", "budget_us"},
    {kTraceFocFault, "foc_fault", "fault_code", "flags"},
    {kTraceCurrentSaturation, "current_saturation", "requested_mA",
     "limited_mA"},
    {kTraceLineState, "line_state", "state", "lost"},
    {kTraceTrackingError, "tracking_error", "error_0p1mm", "flags"},
    {kTraceSlipState, "slip_state", "previous_state", "state"},
    {kTraceObservationAge, "observation_age", "age_us", "flags"},
    {kTraceCorrectionDecision, "correction_decision", "event_id", "decision"},
    {kTraceRunState, "run_state", "previous_state", "state"},
    {kTraceStopRequest, "stop_request", "reason", "flags"},
    {kTraceQualityState, "quality_state", "previous_degraded", "degraded"},
    {kTracePhaseMismatch, "phase_mismatch", "previous_mismatch", "mismatch"},
    {kTracePoseUpdate, "pose_update", "previous_active", "active"},
    {kTraceManualTrigger, "manual_trigger", "reason", "flags"},
    {kTraceFaultTrigger, "fault_trigger", "fault_code", "flags"},
    {kTraceImportantTrigger, "important_trigger", "reason", "flags"},
};

size_t TraceCodeCount(void) { return sizeof(kCodes) / sizeof(kCodes[0]); }

const TraceCodeInfo* TraceCodeAt(size_t index) {
  return index < TraceCodeCount() ? &kCodes[index] : NULL;
}

const TraceCodeInfo* TraceCodeLookup(uint16_t code) {
  for (size_t i = 0; i < TraceCodeCount(); ++i) {
    if (kCodes[i].code == code) {
      return &kCodes[i];
    }
  }
  return NULL;
}
#endif  // HUIYA_TRACE_ENABLED
