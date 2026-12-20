#ifndef HUIYA_CORE_INC_FOC_H_
#define HUIYA_CORE_INC_FOC_H_

#include <stdbool.h>
#include <stdint.h>

typedef enum {
  kFocNoFault,
  kFocNotCalibrated,
  kFocDriverFault,
  kFocInvalidSample,
  kFocBusFault,
  kFocOvercurrent,
  kFocInvalidInput,
  kFocTimingFault
} FocFault;

// All limits/gains are supplied by the caller. No adopted motor defaults.
// Current is amplitude-invariant dq (balanced phase peak, not phase RMS).
typedef struct {
  uint32_t period_us;
  uint32_t max_step_us;
  uint32_t max_sample_age_us;
  float kp_v_per_a;
  float ki_v_per_as;
  float current_limit_a;
  float trip_current_a;
  float min_bus_v;
  float max_bus_v;
  float min_duty;
  float max_duty;
} FocConfig;

typedef struct {
  float phase_a[3];  // U/V/W, amps; current offsets removed by the adapter.
  float electrical_angle_rad;  // Calibrated rotor d-axis relative to U.
  float bus_v;
  float id_ref_a;
  float iq_ref_a;
  uint64_t sampled_us;
  uint32_t generation;
  bool sample_valid;  // Adapter checks complete sequence, window and overrun.
  bool calibrated;    // Successful current-boot angle calibration, not storage.
  bool driver_fault;  // nFAULT polled by the caller; no SPI or IRQ here.
  bool enable;
  // Known q-axis voltage (resistive drop and back-EMF) added to the PI output, so
  // the current loop only trims the rest. The duty then divides by the measured
  // bus, which holds the applied voltage as the battery sags. Zero disables it.
  float vq_ff_v;
} FocInput;

typedef struct {
  float duty[3];
  float id_a;
  float iq_a;
  float vd_v;
  float vq_v;
  float id_ref_a;
  float iq_ref_a;
  bool enabled;
  bool saturated;
  FocFault fault;
} FocOutput;

typedef struct {
  FocConfig config;
  float integral_d_v;
  float integral_q_v;
  uint64_t last_us;
  uint32_t last_generation;
  bool has_sample;
  bool initialized;
  FocFault fault;
} Foc;

// Invalid config leaves state unchanged. Reinitialize only after the adapter
// confirms drive outputs disabled; this explicitly clears a latched fault.
bool FocInit(Foc* state, const FocConfig* config);

// One bounded calculation; no I/O, allocation, wait or RTOS dependency.
// Returns true for a valid disabled or active step, false for faults/bad args.
// Output is always disabled on failure if output != NULL. enabled=false MUST
// make the adapter disable the drive, not merely apply zero compare values.
// Faults latch until explicit initialization. Normal disable clears PI state.
// Stall/thermal/watchdog policy and alignment sequencing are separate modules.
bool FocStep(Foc* state, const FocInput* input, uint64_t now_us,
             FocOutput* output);

#endif  // HUIYA_CORE_INC_FOC_H_
