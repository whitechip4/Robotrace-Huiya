#ifndef HUIYA_CORE_INC_PANEL_DEMO_H_
#define HUIYA_CORE_INC_PANEL_DEMO_H_

#include <stdbool.h>
#include <stdint.h>

// Auto-start OLED panel sample (HuiyaPanel). Powers up, shows live IMU data
// and relative attitude on the OLED, keeps all three status indicators on,
// and sounds the buzzer while SW1 (active-low USER_BUTTON) is held. Motors,
// suction, sensor (IR) LEDs and external power are never energized here.

typedef enum {
  kPanelDemoInit = 0,
  kPanelDemoCalibrating = 1,
  kPanelDemoRunning = 2,
  kPanelDemoError = 3
} PanelDemoStateId;

// SWD observation snapshot written by the panel superloop. sequence wraps
// around the field update to make torn reads detectable.
typedef struct {
  uint32_t sequence;
  uint32_t state;  // PanelDemoStateId
  uint32_t page;
  uint32_t button;
  uint32_t samples;
  uint32_t imu_errors;
  uint32_t error_code;  // kPanelError* from panel_view.h, 0 when healthy
  uint32_t attitude_valid;
  uint32_t display_ok;
  float accel_g[3];
  float gyro_dps[3];
  float roll_deg, pitch_deg, yaw_deg;
} PanelDemoStatus;

extern volatile PanelDemoStatus gPanelDemoStatus;

// Call PanelDemoInit once after the CubeMX peripheral initializers; it runs
// DiagBoardInit/DiagBoardSafe itself and lights all three indicators.
void PanelDemoInit(uint32_t now_ms);
// Non-blocking superloop step; call as fast as possible. No busy waits, no
// RTOS, no interrupts owned by the sample.
void PanelDemoPoll(uint32_t now_ms);
_Noreturn void PanelDemoRun(void);

#endif  // HUIYA_CORE_INC_PANEL_DEMO_H_
