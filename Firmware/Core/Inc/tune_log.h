// Tuning log: one run of 1 kHz body-control samples kept in RAM for UART
// retrieval as raw object 3. Portable
// C; the owner supplies the buffer. TUNING=1とRUNLOG=1の別像だけにリンク。
//
// Version 3 may end with a trailer (the CPU load report) that
// the control step attaches after the last record and before Finish; the seal
// covers it and the object size includes it. Nothing here reads its content.
// Version 4 adds run kind 4, "T:Line": its records
// carry the line's lateral position and the follow curvature in the two force
// fields and the line track status in flags bits 8-11. Older decoders, which
// read versions 1 to 3 only, refuse it instead of misreading those fields.
// Version 5 puts the run's body.*, line.* and tune.* values after the
// header (TUNE_LOG_PARAM_BYTES, f32 little-endian in registry name order, as
// TuneParamsPack writes them); the header's param_crc is the CRC-32 of that
// block, and the records start behind it.
// 版7は通常の一次走行（kind 5）の末尾8秒の環。版6は先頭8秒だった。
// 調整値ブロックなし、RunStopReasonを格納。offset28は環の位置と周回情報。
//
// Ownership states: idle -> recording (control step appends) -> sealing
// (background writes the header and whole-image CRC in slices) -> available
// (object 3 advertised) -> read_held (a READ handle pins the generation).
// Start/Append/Finish belong to control, SealStep/Hold/Release/Discard to
// background. RUNLOG replaces available directly at T0; Hold and StartRun
// claim ownership by CAS so neither can overwrite the other's transition.
#ifndef HUIYA_CORE_INC_TUNE_LOG_H_
#define HUIYA_CORE_INC_TUNE_LOG_H_

#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define TUNE_LOG_MAGIC 0x31474C54u  // ASCII "TLG1" stored little-endian.
#define TUNE_LOG_VERSION 5u         // the run's parameter values.
// 通常走行。offset28は環のメタデータ、終了理由はRunStopReason。
// 版10：版7の記録の後ろに推定の位置の区画
// "POS1"（run_pose_log.h）を付ける。記録の形は版7と同じ。
#define RUN_LOG_VERSION 10u
#define TUNE_LOG_HEADER_BYTES 32u
#define TUNE_LOG_PARAM_COUNT 26u  // body.* 9, line.* 6, tune.* 11.
#define TUNE_LOG_PARAM_BYTES (4u * TUNE_LOG_PARAM_COUNT)
#define TUNE_LOG_RECORDS_OFFSET (TUNE_LOG_HEADER_BYTES + TUNE_LOG_PARAM_BYTES)
#define TUNE_LOG_RECORD_BYTES 30u
#define FUSION_LOG_LEGACY_VERSION 8u
#define FUSION_LOG_MARKER_VERSION 9u
#if HUIYA_FUSION_LOG_ENABLED
#define FUSION_LOG_VERSION FUSION_LOG_MARKER_VERSION
#else
#define FUSION_LOG_VERSION FUSION_LOG_LEGACY_VERSION
#endif
#define FUSION_LOG_RECORD_BYTES 24u
#define FUSION_LOG_MAX_RECORDS 10000u
#define FUSION_LOG_METADATA_BYTES 20u
// Version 9 wheel word: age (bits 0–11), marker (12–14), validity (15).
typedef enum {
  kFusionMarkerNone = 0,
  kFusionMarkerStart = 1,
  kFusionMarkerCorner = 2,
  kFusionMarkerCross = 3,
  kFusionMarkerPassedGate = 4,
  kFusionMarkerGoal = 5,
  kFusionMarkerEarlyGate = 6,
} FusionLogMarker;
#define TUNE_LOG_PERIOD_US 1000u
#define TUNE_LOG_MAX_RECORDS 8000u  // 8 s at 1 kHz.
// A tuning log's load trailer room: LOAD_TRAILER_BYTES of load_meter.h.
#define TUNE_LOG_LOAD_TRAILER_BYTES 456u
// The run log's trailer room: the "POS1" block at its largest,
// RUN_POSE_LOG_BYTES of run_pose_log.h (run_log.c asserts the two agree).
#define RUN_LOG_TRAILER_BYTES 21784u
// A tuning run's IMU health block "IMU1", after the load trailer:
// u32 magic, u16 version, u16 size, then u32 max_interval_us,
// max_gyro_age_us and the deltas of floating_reads, dropped_reads,
// imu_restarts and wake_wait_timeouts over the run. Older decoders take an
// extra of exactly the load trailer only, so they refuse these logs.
#define TUNE_LOG_IMU_MAGIC 0x31554D49u  // ASCII "IMU1" stored little-endian.
#define TUNE_LOG_IMU_VERSION 1u
#define TUNE_LOG_IMU_BYTES 32u
#define TUNE_LOG_IMU_UNKNOWN UINT32_MAX  // The window was never read.
// A tuning log's trailer room: the load trailer then the IMU block.
#define TUNE_LOG_TRAILER_BYTES \
  (TUNE_LOG_LOAD_TRAILER_BYTES + TUNE_LOG_IMU_BYTES)
#define TUNE_LOG_BUFFER_BYTES                                               \
  (TUNE_LOG_RECORDS_OFFSET + TUNE_LOG_RECORD_BYTES * TUNE_LOG_MAX_RECORDS + \
   TUNE_LOG_TRAILER_BYTES)
#define TUNE_LOG_SEAL_SLICE_BYTES 480u
#define RUN_LOG_BUFFER_BYTES                                              \
  (TUNE_LOG_HEADER_BYTES + TUNE_LOG_RECORD_BYTES * TUNE_LOG_MAX_RECORDS + \
   RUN_LOG_TRAILER_BYTES)
#define RUN_LOG_HEAD_MASK 0x1FFFu
#define RUN_LOG_EPOCH_SHIFT 13u
#define RUN_LOG_EPOCH_MASK (3u << RUN_LOG_EPOCH_SHIFT)
#define RUN_LOG_WRAPPED (1u << 31)
_Static_assert(TUNE_LOG_MAX_RECORDS <= RUN_LOG_HEAD_MASK + 1u,
               "走行ログの環位置がヘッダに収まること");
// ：推定の位置の区画の分（21784 B）だけ増やした。前は 240488 B。
_Static_assert(RUN_LOG_BUFFER_BYTES == 261816u,
               "走行ログの専用AXI予算を変更しないこと");
_Static_assert(TUNE_LOG_HEADER_BYTES +
                       FUSION_LOG_MAX_RECORDS * FUSION_LOG_RECORD_BYTES +
                       FUSION_LOG_METADATA_BYTES <=
                   RUN_LOG_BUFFER_BYTES,
               "融合診断ログは既存の走行ログの領域を使う");

typedef enum {
  kTuneRunNone = 0,
  kTuneRunForward = 1,
  kTuneRunYawStep = 2,
  kTuneRunForwardYaw = 3,
  kTuneRunLine = 4,     // Line following over tune.line_distance.
  kTuneRunPrimary = 5,  // 版6・7の一次走行。
  // ：版7の二次走行。方式の文字は N・C・X。
  kTuneRunSecondBasic = 6,     // N：通常（基本）。
  kTuneRunSecondPath = 7,      // C：座標。
  kTuneRunSecondAdvanced = 8,  // X：発展。
} TuneRunKind;

typedef enum {
  kTuneEndDistance = 0,
  kTuneEndTimeLimit = 1,
  kTuneEndButton = 2,
  kTuneEndPermitLost = 3,
  kTuneEndInputStale = 4,
  kTuneEndBodyFault = 5,
  kTuneEndCurrentTrip = 6,
  kTuneEndReverse = 7,
  kTuneEndLineNotFound = 8,  // No line captured before launch.
  kTuneEndLineLost = 9,      // Optical loss lasted 500 ms after capture.
  kTuneEndLineStale = 10,    // Old, incomplete or saturated pairs, or none.
} TuneEndReason;

enum {
  kTuneFlagSaturated = 1u << 0,
  kTuneFlagSlipLimited = 1u << 1,
  kTuneFlagHolding = 1u << 2,
  kTuneFlagFault = 1u << 3,
  kTuneFlagPhaseShift = 4,
  kTuneFlagPhaseMask = 0xFu << kTuneFlagPhaseShift,
  // Run kinds 4/5: LineTrackStatus of the latest accepted pair, and whether
  // this period accepted a new pair.
  kTuneFlagTrackShift = 8,
  kTuneFlagTrackMask = 0xFu << kTuneFlagTrackShift,
  kTuneFlagLineFrame = 1u << 12,
  // the run is braking to a stop on wheel-speed control
  // after its end reason; and the record where it was confirmed still. A
  // braking record without a later BrakedStop record means the brake was cut
  // (fault, deadline or a second press); neither flag means an immediate Off.
  kTuneFlagBraking = 1u << 13,
  kTuneFlagBrakedStop = 1u << 14,
  // Run log only, advertised by runlog_goal_line: line steering is enabled
  // for this period of Goal braking.
  kTuneFlagGoalBrakeLine = 1u << 15,
};

typedef enum {
  kTunePhaseIdle = 0,
  kTunePhaseAccel = 1,
  kTunePhaseCruise = 2,
  kTunePhaseDecel = 3,
  kTunePhaseSettle = 4,
} TunePhase;

// One sample in wire units; packed to 30 little-endian bytes by Append.
typedef struct {
  uint16_t t_ms;
  int16_t speed_ref_mm_s, speed_meas_mm_s;
  int16_t left_speed_mm_s, right_speed_mm_s;
  int16_t yaw_ref_mrad_s, yaw_meas_mrad_s;
  int16_t left_iq_ma, right_iq_ma;  // Commanded, vehicle frame.
  // 0.01 N. Run kind 4: the line's lateral position in 0.1 mm (INT16_MIN
  // when no measured line) and the follow curvature in 0.01 /m.
  int16_t ff_force_cn, fb_force_cn;
  int16_t left_iq_meas_ma, right_iq_meas_ma;  // Measured by FOC, vehicle frame.
  int16_t bus_mv;
  uint16_t flags;
} TuneLogRecord;

typedef enum {
  kTuneLogIdle = 0,
  kTuneLogRecording,
  kTuneLogSealing,
  kTuneLogAvailable,
  kTuneLogReadHeld,
} TuneLogState;

typedef struct {
  uint8_t* buffer;  // 像に応じたTUNE_LOG_BUFFER_BYTES/RUN_LOG_BUFFER_BYTES。
  uint32_t count, overflow;
  uint32_t generation;  // +1 per run; 0 until the first run of this boot.
  uint32_t param_crc;   // 調整値のCRC、版7の環の位置、版8の走行世代。
  uint32_t crc;         // Whole object (header + records) once sealed.
  uint32_t seal_offset, seal_state;
  uint32_t trailer_bytes;  // Attached after the records; 0 when none.
  uint16_t run_kind, end_reason, version;
  _Atomic(TuneLogState) state;
} TuneLog;

void TuneLogInit(TuneLog* log, uint8_t* buffer);

// Control step owner. Start succeeds only from idle. Append is fixed-time and
// drops samples once full, counting them in overflow. Start copies the
// TUNE_LOG_PARAM_BYTES parameter block behind the header (zeros when params
// is NULL); param_crc is its CRC-32, computed by the owner before the run.
bool TuneLogStart(TuneLog* log, TuneRunKind kind, uint32_t param_crc,
                  const uint8_t* params);
// RUNLOG専用。idle/availableをCASで取得、32 B直後の環に末尾8秒を保持。
// 満杯後は最古を上書きしoverflowを飽和加算。保持・封印中なら省略。
// run_kind はヘッダーの offset 24 にそのまま入る（TuneRunLogKind で作る）。
bool TuneLogStartRun(TuneLog* log, uint16_t run_kind);
// ：route_field が真で、run_kind が C・X の時だけ、offset 28
// の bit 15（RUN_LOG_ROUTE_FIELD）を立てる。偽なら TuneLogStartRun と同じ。
bool TuneLogStartRunRoute(TuneLog* log, uint16_t run_kind, bool route_field);
bool TuneLogStartFusion(TuneLog* log, uint16_t run_kind);
void TuneLogAppendFusion(TuneLog* log, const uint16_t words[12]);
// ：走行ログの run_kind。下位 8 bit が種類
// （kTuneRunPrimary・kTuneRunSecond*）、上位 8 bit が二次走行の枠 1〜5
// （一次走行は 0）。
static inline uint16_t TuneRunLogKind(TuneRunKind kind, uint8_t slot) {
  return (uint16_t)((unsigned)kind | ((unsigned)slot << 8));
}
// ：経路の欄を使う走行ログ（F5 から、C で second.line_fallback
// が 0 でない時だけ）は offset28 の bit 15 を立て、bus_mv の欄を
// t_ms で分けて使う。偶数は電圧（mV）、4 で割って 1 余りは経路の進み（cm）、
// 3 余りは二次の目標速度（mm/s）。この bit を知らない解析は予約 bit
// として拒否する。
#define RUN_LOG_ROUTE_FIELD (1u << 15)
// ：X の版7は bit 15 と 16 を両方立てる。下位16 bit の t_ms を
// 6 で割った余り 0 は電圧。1〜5 は 0 の周期で同時に採った経路の進み
// (cm)、目標速度 (mm/s)、速度表の参照位置 (cm)、点の速度 (mm/s)、
// 点の曲率 (0.01 /m)。INT16_MIN は未取得。従来の bit 15 単独と区別。
#define RUN_LOG_PLAN_FIELD (1u << 16)
static inline bool TuneRunLogRouteField(uint16_t run_kind) {
  const unsigned kind = run_kind & 0xFFu;
  return kind == kTuneRunSecondPath || kind == kTuneRunSecondAdvanced;
}
void TuneLogAppend(TuneLog* log, const TuneLogRecord* record);
// Copies 1..TUNE_LOG_TRAILER_BYTES (run log: RUN_LOG_TRAILER_BYTES) behind
// the records while recording; later Appends are dropped
// (調整ログはoverflowに加算)。False leaves the log unchanged.
bool TuneLogAttach(TuneLog* log, const uint8_t* bytes, uint32_t size);
// ：走行ログ（版10）だけ。記録の後ろの RUN_LOG_TRAILER_BYTES の場所を
// 返し、呼び手がそこへ直に書いてから Commit で大きさを決める。
// 写しは持たない。Commit の後の Append は落とす（Attach と同じ）。
// NULL・偽は何も変えない。
uint8_t* TuneLogTrailerSpace(TuneLog* log, uint32_t* capacity);
bool TuneLogTrailerCommit(TuneLog* log, uint32_t size);
void TuneLogFinish(TuneLog* log, TuneEndReason reason);

// The IMU block's values; TUNE_LOG_IMU_UNKNOWN for one not measured.
typedef struct {
  uint32_t max_interval_us, max_gyro_age_us;
  uint32_t floating_reads, dropped_reads, imu_restarts, wake_wait_timeouts;
} TuneLogImuStats;
// Writes the TUNE_LOG_IMU_BYTES block; false for a NULL or short buffer.
bool TuneLogImuEncode(const TuneLogImuStats* stats, uint8_t* out, size_t size);

// Background owner. Each SealStep hashes at most TUNE_LOG_SEAL_SLICE_BYTES and
// returns true once the log is available (or already held).
bool TuneLogSealStep(TuneLog* log);
// Object 3 view: size is 0 unless available or read_held.
uint32_t TuneLogObjectSize(const TuneLog* log);
const uint8_t* TuneLogObjectData(const TuneLog* log);
bool TuneLogHold(TuneLog* log, uint32_t generation);  // available -> read_held
void TuneLogRelease(TuneLog* log);                    // read_held -> available
bool TuneLogDiscard(TuneLog* log);  // available/idle -> idle; false otherwise

// Saturating conversion to a wire field: round(value * scale) clamped to
// int16; non-finite values become 0.
int16_t TuneLogScale(float value, float scale);

#endif  // HUIYA_CORE_INC_TUNE_LOG_H_
