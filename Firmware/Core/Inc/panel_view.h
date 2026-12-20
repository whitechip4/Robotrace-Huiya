#ifndef HUIYA_CORE_INC_PANEL_VIEW_H_
#define HUIYA_CORE_INC_PANEL_VIEW_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Pure display logic for the OLED panel sample: button debounce, status/page
// text layout, and 6x8 rendering into a 96x16 SS page-format frame.
// No hardware, timing or RTOS access; the caller owns scheduling.

enum {
  kPanelPageAccel = 0,  // acceleration in g
  kPanelPageGyro = 1,   // angular rate in deg/s
  kPanelPageAttitude = 2,
  kPanelPageCount = 3
};

typedef enum {
  kPanelViewInit,         // peripherals starting
  kPanelViewCalibrating,  // stationary gyro zero calibration
  kPanelViewRunning,      // pages rotate
  kPanelViewError         // latched failure; see error index
} PanelViewMode;

// Keep in sync with kPanelErrorNames in panel_view.c.
enum {
  kPanelErrorNone,
  kPanelErrorImuId,
  kPanelErrorImuConfig,
  kPanelErrorImuTransfer,
  kPanelErrorImuTimeout,
  kPanelErrorImuData,
  kPanelErrorCalibration,
  kPanelErrorDisplay,
  kPanelErrorOutputs,
  kPanelErrorCount
};

typedef struct {
  PanelViewMode mode;
  uint8_t page;   // kPanelPage*; only shown while Running
  uint8_t error;  // kPanelError*; only shown in Error mode
  float accel_g[3];
  float gyro_dps[3];
  float roll_deg, pitch_deg, yaw_deg;
  bool attitude_valid;
} PanelViewData;

enum { kPanelRowChars = 16, kPanelRowBytes = kPanelRowChars + 1U };

// Debounced press state for an active-low button. raw_pressed is the inverted
// pin level; the state commits after the level stays unchanged for 20 ms.
typedef struct {
  bool stable, raw;
  uint32_t since_ms;
} PanelButton;

bool PanelButtonStep(PanelButton* button, bool raw_pressed, uint32_t now_ms);

// Writes two NUL-terminated rows of at most kPanelRowChars display characters;
// unknown values keep the previous-style layout with dashes.
void PanelViewText(const PanelViewData* data, char rows[2][kPanelRowBytes]);

// Renders both rows with the 6x8 font (5-wide glyphs, 1 blank column) into an
// SS horizontal-addressing frame: 2 pages of 8 rows, 96 columns, 192
// bytes, row-major by page. capacity must be at least 192. Returns false
// without writing when arguments are invalid.
bool PanelViewRender(const char* const rows[2], uint8_t* frame,
                     size_t capacity);

#endif  // HUIYA_CORE_INC_PANEL_VIEW_H_
