#ifndef HUIYA_CORE_INC_UI_H_
#define HUIYA_CORE_INC_UI_H_

#include "line_cal.h"
#include "operation.h"
#include "sound_player.h"

typedef struct {
  OperationMaintenance maintenance;
  OperationPrimary primary;
  uint32_t motor_warning_nonce;
  uint8_t motor_side;
  bool motor_active, motor_bench_active, motor_calibrated, motor_foc;
  bool motor_calibration_available[2];
  float motor_speed_rad_s, motor_iq_a;
  float motor_speed_lr[2], motor_iq_lr[2];
  uint32_t motor_requested_mask;
  int8_t motor_forward_sign[2];
  bool motor_calibration_only, motor_angle_done, motor_angle_passed;
  uint32_t motor_angle_completed, motor_angle_quality;
  uint32_t motor_phase, motor_fault;
  bool pressed;
  bool run_active;  // External first run owns Armed/Running stop controls.
  bool sound_dropped;  // UiSound.ordinary_dropped of the last period.
  bool marker_mirror; // marker.mirror now.
  bool peripheral_ready, peripheral_fault;
  bool gyro_ready, gyro_failed;
  // NULL when no complete, fresh optical pair is available.
  const SensorPair* optical;
#if HUIYA_TUNING_ENABLED
  OperationTune tune;
#endif
} UiInput;

typedef struct {
  Operation operation;
  LineCal calibration;
  LineCal held_calibration; // before the Settings "Line cal".
  uint32_t last_generation;
  uint32_t last_motor_warning_nonce;
  uint32_t last_pair_us;
  bool have_generation;
  LineCalPartial partial; // calibration's, until the choice.
} Ui;

// Single owner for motor notice, battery alarm and ordinary UI sounds.
typedef struct {
  SoundPlayer player;
  uint32_t last_alarm_ms, last_motor_nonce;
  bool motor_notice, battery_notice, have_alarm;
  // The last step's ordinary request lost to a motor or battery warning (a
  // disabled step drops it on purpose and does not set this).
  bool ordinary_dropped;
} UiSound;
void UiSoundInit(UiSound* sound);
// enabled permits ordinary/motor sounds; a fresh battery_alarm is independent.
// Ack is nonzero only on a newly started motor notice with nonzero output.
// The board must additionally verify actual TIM15 output before forwarding it.
uint32_t UiSoundStep(UiSound* sound, SoundId ordinary_request,
                     uint32_t motor_warning_nonce, bool motor_warning_start,
                     bool battery_alarm, uint32_t now_ms, bool enabled,
                     uint32_t* warning_ack_nonce);

// Shared orchestration for the real background task and the PC UI fixture.
bool UiInit(Ui* ui, uint32_t now_ms, bool pressed);
const OperationResult* UiStep(Ui* ui, const UiInput* input, uint32_t now_ms,
                              uint32_t now_us);
// A new run needs the display. A run already under way does not stop for it:
// the display restarts by itself and only the supervisor's fatal ends the run.
static inline bool UiPeripheralReady(bool sensors_ready, bool oled_ready,
                                     bool motor_active) {
  return sensors_ready && (oled_ready || motor_active);
}
#endif
