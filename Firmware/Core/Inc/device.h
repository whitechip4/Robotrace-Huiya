#ifndef HUIYA_DEVICE_H_
#define HUIYA_DEVICE_H_
#include "gyro_cal.h"
#include "lsm6dsv16x.h"
#include "panel_attitude.h"
#include "panel_view.h"

// Every operation is bounded/nonblocking. submit copies its request and returns
// false only when not accepted. take reports only drained hardware (EOT/CS
// high). cancel returns true only after hardware and callbacks no longer own
// storage.
// One background IMU read handed to the owner.
typedef struct {
  bool has_data;          // data holds a frame not handed over before.
  uint64_t received_us;   // When its transfer ended, on the owner's clock.
  uint32_t failed_reads;  // Background reads that failed since last time.
  uint8_t data[kLsm6dsv16xStreamFrameSize];
} DeviceImuFrame;

typedef struct {
  void* context;
  bool (*imu_submit)(void*, const Lsm6dsv16xRequest*);
  bool (*imu_take)(void*, uint64_t*, bool*, uint8_t*, size_t*);
  bool (*imu_cancel)(void*);
  void (*oled_reset)(void*, bool released);
  bool (*oled_submit)(void*, uint64_t token, uint8_t address, bool probe,
                      const uint8_t*, size_t);
  bool (*oled_take)(void*, uint64_t*, bool*);
  bool (*oled_cancel)(void*);
  bool (*imu_available)(void*);  // optional; false defers bus reservation
  // Both required when config.imu.stream_frames is set: start or stop the
  // background reads (stop must abort a read in flight before returning),
  // and take what they produced since the last call.
  bool (*imu_stream)(void*, bool on);
  bool (*imu_frame)(void*, DeviceImuFrame*);
} DeviceIo;

typedef struct {
  Lsm6dsv16xConfig imu;
  GyroCalConfig calibration;
  uint64_t max_imu_age_us, oled_timeout_us;
  // A faulted IMU restarts after this long. Zero keeps the fault.
  uint64_t imu_restart_delay_us;
  // A faulted OLED restarts after this long. Zero keeps the fault.
  uint64_t oled_restart_delay_us;
} DeviceConfig;

typedef enum {
  kDeviceOledStarting,
  kDeviceOledReady,
  kDeviceOledFault
} DeviceOledStatus;
typedef struct {
  ImuSnapshot imu;
  float corrected_gyro_rad_s[3];
  bool corrected_valid;
  GyroCalState calibration;
  Lsm6dsv16xStatus imu_status;
  Lsm6dsv16xFault imu_fault;
  Lsm6dsv16xFault
      imu_last_fault;  // Survives the restart that clears imu_fault.
  // Faulted or restarting only because samples stopped.
  bool imu_no_sample_only;
  // Faulted or restarting after a stall-check outage.
  bool imu_stalled;
  uint32_t imu_restarts, imu_dropped_reads, oled_restarts;
  PanelAttitudeOutput attitude;
  DeviceOledStatus oled_status;
  uint32_t oled_generation;
  uint64_t oled_updated_us, published_us;
  PanelViewMode
      panel_mode;  // Last rendered frame, before transport completion.
  uint8_t panel_error;
} DeviceSnapshot;

// Background-owned attitude state and immutable rendered result. A board may
// use a longer gap than acquisition freshness because display computation is
// deliberately sampled at its own background cadence.
typedef struct {
  PanelAttitude attitude;
  uint32_t generation;
} DevicePanelState;
typedef struct {
  uint8_t pixels[192];
  PanelAttitudeOutput attitude;
  PanelViewMode mode;
  uint8_t error;
} DevicePanelFrame;

// One owner only. Publish a COPY under the application's bounded snapshot lock.
// No HAL, RTOS, allocation, motor commands, diagnostic or demo dependencies.
typedef struct {
  DeviceIo io;
  DeviceConfig config;
  Lsm6dsv16x imu;
  GyroCal calibration;
  PanelAttitude attitude;
  DeviceSnapshot snapshot;
  Lsm6dsv16xRequest imu_request;
  uint64_t now_us, oled_since_us, oled_token, oled_issued_us, frame_since_us;
  uint32_t attitude_generation;
  // The sensor step refreshes the IMU view on a new sample or after this much
  // time, not on every 50 us service.
  uint64_t imu_view_us;
  uint32_t imu_view_gyro, imu_view_accel;
  // frame is what the panel shows. Only pages that differ from it are sent;
  // nothing is sent when no page differs, and all of it now and then in case
  // the panel lost its contents.
  uint64_t frame_full_us;
  bool frame_valid;
  uint16_t frame_end;
  uint16_t frame_offset;
  uint8_t oled_phase, oled_address;
  uint8_t frame[192];
  bool initialized, imu_queued, oled_pending;
  bool imu_paused, imu_pause_requested;
  bool imu_streaming;  // The background reads are on.
  bool imu_fault_seen;
  uint64_t imu_fault_us;
  bool oled_fault_seen;
  uint64_t oled_fault_us;
  bool maintenance_paused, maintenance_pause_requested;
  char text_rows[2][kPanelRowBytes];
  bool text_override, text_dirty;
  bool external_panel, panel_pending;
  DevicePanelFrame panel_frame;
} DeviceRuntime;

bool DeviceRuntimeInit(DeviceRuntime*, const DeviceConfig*, const DeviceIo*,
                       uint64_t now_us);
// Single sensor-owner call. Enter only from healthy Ready; a false result may
// mean cancellation is still draining (imu_pause_requested=true). Repeat until
// true. OLED keeps advancing while drained/paused; no stale sample is valid.
// Resume reinitializes only IMU/gyro/attitude, preserving OLED and text state.
bool DeviceRuntimeSetImuPaused(DeviceRuntime*, bool paused, uint64_t now_us);
// Save-only stopped maintenance. Enter from healthy IMU/OLED; false can mean
// cancel drain is pending. Both transports stay inhibited while requested.
// Resume starts fresh IMU/gyro/OLED and preserves text/external-panel content.
bool DeviceRuntimeSetMaintenancePaused(DeviceRuntime*, bool paused,
                                       uint64_t now_us);
void DeviceRuntimeStep(DeviceRuntime*, uint64_t now_us, bool drive_disabled,
                       float left_speed_m_s, float right_speed_m_s);
// Split mode: acquisition/calibration and bounded OLED transport stay with
// the sensor owner. Enable external panel mode before using SensorStep.
void DeviceRuntimeUseExternalPanel(DeviceRuntime*);
// Microseconds until the sensor step has something to do, at most limit_us.
uint32_t DeviceRuntimeNextWakeUs(const DeviceRuntime* d, uint64_t now,
                                 uint32_t limit_us);
void DeviceRuntimeSensorStep(DeviceRuntime*, uint64_t now_us,
                             bool drive_disabled, float left_speed_m_s,
                             float right_speed_m_s);
// Compute exclusively in the background from a coherent snapshot COPY. No
// DeviceRuntime state or I/O is accessed. Zero-initialize state before use.
void DevicePanelCompute(DevicePanelState*, const DeviceSnapshot*,
                        uint64_t max_gap_us, uint64_t now_us,
                        const char rows_override[2][kPanelRowBytes],
                        DevicePanelFrame*);
// Copy result under the application's sensor-owner lock. A pending frame is
// adopted only after the previous OLED transfer finishes; latest result wins.
void DeviceRuntimeSetPanel(DeviceRuntime*, const DevicePanelFrame*);
bool DeviceRuntimeSnapshot(const DeviceRuntime*, DeviceSnapshot*);
// Same owner as Step. Copies text; never replaces a frame during transfer.
void DeviceRuntimeSetText(DeviceRuntime*, const char rows[2][kPanelRowBytes]);
bool DeviceRuntimeRestartGyro(DeviceRuntime*, uint64_t now_us);
#endif
