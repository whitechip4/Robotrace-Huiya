#ifndef HUIYA_CORE_INC_RUNTIME_BOARD_H_
#define HUIYA_CORE_INC_RUNTIME_BOARD_H_
#include "device.h"
#include "device_board.h"
#include "sensor.h"

// SWD inspection: read sequence before/after the struct, accept equal even
// values only. Task consumers use RuntimeBoardRead under a bounded RTOS lock.
typedef struct {
  uint32_t sequence;
  uint64_t now_us;
  DeviceSnapshot device;
  DeviceBoardInputs inputs;
  SensorPair optical;
  uint16_t battery_code;
  bool battery_valid, optical_enabled, optical_valid;
  bool acquisition_ready;
  bool motor_acquisition_pause_requested, motor_acquisition_pause;
  float battery_v;
  uint64_t battery_received_us;
  uint32_t sensor_phase, sensor_completed, sensor_failed, sensor_skipped;
  uint32_t sensor_stop_retries;
  // Failed scans by cause; the board's split is gSensorBoardFaults.
  uint32_t sensor_scan_refused, sensor_scan_errors, sensor_scan_timeouts;
  /* The other causes of sensor_failed (with the scans and gRuntimeBoardLed
     .cut they sum to it), and the pairs aborted on purpose when the optics
     demand ended (not failures). */
  uint32_t sensor_arm_refused, sensor_battery_refused, sensor_battery_errors;
  uint32_t sensor_battery_timeouts, sensor_aborted;
  uint32_t sensor_stop_errors, sensor_stop_timeouts;
  /* optical_enabled: a consumer wants the pairs; optical_demands: how many times one began or handed
     over (optics_demand.h). */
  uint32_t optical_demands;
  /* Sensor task waits that ended by their 3-tick bound: a wake
     that was lost, or one more than 2 ms late. Either is worth a look. */
  uint32_t wake_wait_timeouts;
  /* Battery conversions at either end of the range, dropped as missing.
     It took the former spare
     word: the service counters below stay at size - 24 with the tail padding
     sample_pc.py expects (asserted in runtime_board.c). */
  uint32_t sensor_battery_dropped;
  uint32_t service_calls, max_service_cycles, long_service_count;
  uint32_t wake_count, missed_wakes;
} RuntimeBoardStatus;
extern volatile RuntimeBoardStatus gRuntimeBoardStatus;
/* The optical sets, for SWD
   (`swd_peek.py gRuntimeBoardLed`), refreshed every 1 ms. pairs: sets
   published; last_us, max_us: start→EOT of the last and the longest set
   taken (a record: the EOT interrupt's delay is in it); mean_us: the LED-on of
   a set, fixed by TIM17 (165 us; 0 before the first set); cut: invalid sets,
   never published. The cap, ON settle and ADS7953 frame in force tell which
   image it is. */
typedef struct {
  uint32_t pairs, last_us, max_us, mean_us, cut, cap_us, on_settle_us;
  uint32_t frame_ns;
} RuntimeBoardLedStatus;
extern volatile RuntimeBoardLedStatus gRuntimeBoardLed;
// What the supervisor reads, with no critical section: the sequence guards a
// copy of these fields. False if the writer stayed busy.
typedef struct {
  uint32_t sequence, sensor_completed, optical_demands;
  uint64_t now_us, imu_received_us, battery_received_us;
  float battery_v;
  bool imu_ready, acquisition_paused, battery_valid, optical_enabled,
      oled_ready;
} RuntimeBoardPeekView;
bool RuntimeBoardPeek(RuntimeBoardPeekView* output);

bool RuntimeBoardInit(void);
void RuntimeBoardStep(void);
// Background task only. Copies protect ownership against sensorTask preemption.
void RuntimeBoardRead(RuntimeBoardStatus* output);
void RuntimeBoardSetUi(const char rows[2][kPanelRowBytes], bool optical,
                       bool restart_gyro);
// TIM7 is the handwritten, reserved service wake source (5 us to 1 ms ahead,
// rescheduled every pass), not FOC.
void RuntimeBoardStartWake(void);
void RuntimeBoardWake(void);
/* controlTask, right after its step: starts an optical set when a run's demand holds a
   permit (always in the timing image); refused and counted by the board
   while the flag is held. Production images only. */
void RuntimeBoardOpticsControlSignal(void);
/* The sensor task's wait ended by its bound with no wake: counts
   it in wake_wait_timeouts; the task then runs a pass as for a wake. */
void RuntimeBoardWaitTimeout(void);
#endif
