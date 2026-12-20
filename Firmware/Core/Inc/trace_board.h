#ifndef HUIYA_CORE_INC_TRACE_BOARD_H_
#define HUIYA_CORE_INC_TRACE_BOARD_H_

#include "trace.h"

enum {
  kTraceBoardQueueCapacity = 8,
  kTraceBoardSourceAcquisition = 0x100,
  kTraceBoardSourceQueue = 0x101,
  kTraceBoardSourceFastWatch = 0x102,
  kTraceBoardSourceControl = 0x200,
  kTraceBoardSourceSyntheticFoc = 0x8100,
  kTraceBoardSourceSyntheticControl = 0x8200,
  kTraceBoardSourceSyntheticSaturation = 0x8201,
  // Snapshot state bit0 is reserved for provenance; bits1..9 retain the common
  // analyzer meanings. Missing control is expressed by invalid numeric fields.
  kTraceBoardSynthetic = 1u << 0
};
typedef struct {
  uint32_t now_ms, generation, gyro_age_us, optical_age_us;
  uint32_t sensor_failed, sensor_skipped;
  float gyro_rad_s;
  bool have_gyro, gyro_valid, have_optical, optical_valid, optical_enabled;
  bool acquisition_ready;
} TraceBoardAcquisition;
typedef struct {
  uint32_t current_age_us, elapsed_us, budget_us;
  uint16_t fault, flags, source;
  bool fresh, deadline_missed, saturated;
} TraceBoardFastInput;
typedef struct {
  uint32_t magic, version, clock_resolution_us, clock_source;
  uint32_t acquisition_dropped, acquisition_invalid, commands_invalid;
  uint32_t acquisition_generation;
  bool initialized, frozen;
} TraceBoardStatus;
typedef struct {
  volatile uint32_t request;
  volatile uint32_t action,
      reason;  // SWD:1 trigger,2 freeze; write before request.
  volatile uint32_t acknowledged;
} TraceBoardCommand;

#if HUIYA_TRACE_ENABLED
// TRACE=1 build supplies a source fingerprint;0 is explicitly unbound.
#ifndef HUIYA_TRACE_FIRMWARE_ID
#define HUIYA_TRACE_FIRMWARE_ID 0
#endif
extern const uint32_t kTraceBoardFirmwareId;
extern TraceStorage gTraceBoardStorage;
extern Trace gTraceBoard;
extern volatile TraceReport gTraceBoardReport;
extern volatile TraceBoardStatus gTraceBoardStatus;
extern TraceBoardCommand gTraceBoardCommand;
enum { kTraceBoardMetadataWords = 48 };
extern volatile uint32_t gTraceBoardWireMetadata[kTraceBoardMetadataWords];
// All timestamps are HAL_GetTick() milliseconds, deliberately quantized1ms.
// Event source-age fields remain actual acquisition-domain deltas. Snapshot
// max_age includes queue delay plus one tick uncertainty, a conservative bound.
// No clock-origin
// mixing with RuntimeBoard's extended DWT or MotorProbe's synthetic fixture.
// Init requires scheduler/owners stopped and ADC IRQ disabled.
void TraceBoardInit(uint32_t now_ms, const TraceIdentity* identity);
// sensorTask is the sole SPSC producer. At most one packet per existing1ms
// runtime publication; overflow drops the packet and records a visible count.
bool TraceBoardPublishAcquisition(const TraceBoardAcquisition* input);
// Same sensor owner calls even when no packet was published. This third owner
// must acknowledge a freeze after its in-flight queue publication completes.
void TraceBoardAcquisitionPoll(void);
// controlTask is sole lane1/coordinator. Timing-only synthetic control may
// publish here in that same context; normal unimplemented fields stay invalid.
void TraceBoardPublishControl(uint32_t now_ms, const TraceSnapshotInput* input,
                              bool failed, bool saturated);
void TraceBoardControlTick(uint32_t now_ms);
// ADC/FOC IRQ is the sole lane0 producer. Poll even without a complete sample
// so freeze ACK never depends on a quality transition. No RTOS/locks/waits.
void TraceBoardFast(uint32_t now_ms, const TraceBoardFastInput* input);
void TraceBoardFastPoll(uint32_t now_ms);
// Call with ADC IRQ DISABLED and no in-flight producer. Start before enabling
// it; Stop after disabling it. Only Stop authorizes on-behalf lane0 ACK.
void TraceBoardFastStart(void);
void TraceBoardFastStop(void);

#define TRACE_BOARD_INIT(...) TraceBoardInit(__VA_ARGS__)
#define TRACE_BOARD_ACQUISITION(...) \
  ((void)TraceBoardPublishAcquisition(__VA_ARGS__))
#define TRACE_BOARD_ACQUISITION_POLL(...) TraceBoardAcquisitionPoll()
#define TRACE_BOARD_CONTROL(...) TraceBoardPublishControl(__VA_ARGS__)
#define TRACE_BOARD_TICK(...) TraceBoardControlTick(__VA_ARGS__)
#define TRACE_BOARD_FAST(...) TraceBoardFast(__VA_ARGS__)
#define TRACE_BOARD_FAST_POLL(...) TraceBoardFastPoll(__VA_ARGS__)
#define TRACE_BOARD_FAST_START(...) TraceBoardFastStart()
#define TRACE_BOARD_FAST_STOP(...) TraceBoardFastStop()
#else
#define TRACE_BOARD_INIT(...) ((void)0)
#define TRACE_BOARD_ACQUISITION(...) ((void)0)
#define TRACE_BOARD_ACQUISITION_POLL(...) ((void)0)
#define TRACE_BOARD_CONTROL(...) ((void)0)
#define TRACE_BOARD_TICK(...) ((void)0)
#define TRACE_BOARD_FAST(...) ((void)0)
#define TRACE_BOARD_FAST_POLL(...) ((void)0)
#define TRACE_BOARD_FAST_START(...) ((void)0)
#define TRACE_BOARD_FAST_STOP(...) ((void)0)
#endif

#endif  // HUIYA_CORE_INC_TRACE_BOARD_H_
