#include "run_log.h"

#include <math.h>
#include <string.h>

#include "fast_code.h"

uint8_t gRunLogBuffer[RUN_LOG_BUFFER_BYTES]
    __attribute__((section(".axisram"), aligned(32)));
static TuneLog run_log;
static bool recording;  // 制御だけが更新。前の世代を今回のEndで閉じない。
#if !HUIYA_FUSION_LOG_ENABLED
// ：推定の位置の記録。End で版10の区画として記録の後ろへ書く。
static RunPoseLog pose_log __attribute__((section(".axisram"), aligned(4)));
_Static_assert(RUN_POSE_LOG_BYTES == RUN_LOG_TRAILER_BYTES,
               "走行ログの後ろの場所は推定の位置の区画の最大と同じ");
// レビュー L2：区画の中身（最大 21.8 KB）は制御の周期（Finish）で書かず、
// 背景が封印（CRC）の前に書く。End は大きさを決めて Commit と Finish だけ。
// 封印中は次の Begin が失敗する（TuneLogStartRunRoute）ので、書き終わる
// まで pose_log と区画の場所を誰も変えない。場所は大きさの後に置く。
static uint32_t pose_size;
static uint8_t* volatile pose_space;
#endif

#if HUIYA_FUSION_LOG_ENABLED
static float initial_gravity[3];
static uint32_t first_elapsed_us;
static float goal_distance_m;
static uint32_t previous_us;

_Static_assert(kAccelForwardHeldGyro < 7,
               "Acceleration diagnostics must leave code 7 for failure");

static uint16_t Age(uint32_t now, uint32_t stamp, uint16_t limit) {
  const uint32_t age = now - stamp;
  return age <= limit ? (uint16_t)age : limit;
}

static uint16_t Sample(float value, float scale) {
  const float scaled = value * scale;
  return (uint16_t)(isfinite(scaled) && fabsf(scaled) <= 32766.f
                        ? TuneLogScale(value, scale)
                        : INT16_MIN);
}

// The two limits include older (16383) and farther ahead (0) timestamps.
static uint16_t GyroAgeCode(uint32_t now, uint32_t stamp) {
  const uint32_t age = now - stamp;
  if (age <= 8191U) {
    return (uint16_t)(8192U + age);
  }
  if (age <= INT32_MAX) {
    return 16383U;
  }
  const uint32_t ahead = 0U - age;
  return ahead <= 8192U ? (uint16_t)(8192U - ahead) : 0U;
}

void RunLogFusionAppend(const RunStepInput* in, const float wheel_m_s[2],
                        const AccelForwardOutput* accel, bool gyro_from_wheel,
                        FusionLogMarker marker, uint32_t estimator_start_us,
                        uint32_t run_generation, const float gravity[3]) {
  if (!recording) {
    return;
  }
  const uint32_t now = (uint32_t)in->now_us;
  if (run_log.count == 0U) {
    previous_us = now;
    first_elapsed_us = now - estimator_start_us;
    run_log.param_crc = run_generation;
    memcpy(initial_gravity, gravity, sizeof(initial_gravity));
  }
  const uint32_t dt = now - previous_us;
  previous_us = now;
  if (marker == kFusionMarkerGoal && run_log.count < FUSION_LOG_MAX_RECORDS) {
    goal_distance_m = (float)in->wheel_distance_m;
  }
  const unsigned outcome =
      !accel->valid && accel->diagnostic == kAccelForwardGood
          ? 7U
          : (unsigned)accel->diagnostic;
  const uint16_t words[12] = {
      dt < UINT16_MAX ? (uint16_t)dt : UINT16_MAX,
      (uint16_t)(Age(now, in->accel_us, 4095U) | (outcome << 12U) |
                 (gyro_from_wheel ? 1U << 15U : 0U)),
      (uint16_t)(GyroAgeCode(now, (uint32_t)in->gyro_us) |
                 (in->accel_valid ? 1U << 14U : 0U) |
                 (in->gyro_valid ? 1U << 15U : 0U)),
      (uint16_t)(Age(now, (uint32_t)in->wheel_us, 4095U) |
                 ((unsigned)marker << 12U) |
                 (in->wheel_valid ? 1U << 15U : 0U)),
      Sample(in->accel_m_s2[0], 400.f),
      Sample(in->accel_m_s2[1], 400.f),
      Sample(in->accel_m_s2[2], 400.f),
      Sample(in->gyro_rad_s[0], 400.f),
      Sample(in->gyro_rad_s[1], 400.f),
      Sample(in->yaw_blended ? in->imu_yaw_rad_s : in->gyro_rad_s[2], 400.f),
      Sample(wheel_m_s[0], 1000.f),
      Sample(wheel_m_s[1], 1000.f),
  };
  TuneLogAppendFusion(&run_log, words);
}
#endif

void RunLogInit(void) {
  TuneLogInit(&run_log, gRunLogBuffer);
  recording = false;
#if !HUIYA_FUSION_LOG_ENABLED
  pose_space = NULL;
#endif
}
void RunLogBegin(uint16_t run_kind) { RunLogBeginRoute(run_kind, false); }
void RunLogBeginRoute(uint16_t run_kind, bool route_field) {
#if HUIYA_FUSION_LOG_ENABLED
  // The fusion log has its own record layout: no route field.
  (void)route_field;
  recording = TuneLogStartFusion(&run_log, run_kind);
  if (recording) {
    goal_distance_m = 0;
    first_elapsed_us = 0;
    memset(initial_gravity, 0, sizeof(initial_gravity));
  }
#else
  recording = TuneLogStartRunRoute(&run_log, run_kind, route_field);
  if (recording) {
    RunPoseLogReset(&pose_log);
  }
#endif
}
void RunLogAppend(const TuneLogRecord* record) {
  if (recording) {
    TuneLogAppend(&run_log, record);
  }
}
void RunLogEnd(uint16_t reason) {
  if (recording) {
#if HUIYA_FUSION_LOG_ENABLED
    // STM32 and the log use little-endian IEEE-754 binary32.
    uint8_t metadata[FUSION_LOG_METADATA_BYTES];
    memcpy(metadata, initial_gravity, sizeof(initial_gravity));
    memcpy(metadata + 12, &first_elapsed_us, sizeof(first_elapsed_us));
    memcpy(metadata + 16, &goal_distance_m, sizeof(goal_distance_m));
    (void)TuneLogAttach(&run_log, metadata, sizeof(metadata));
#else
    uint32_t capacity = 0;
    uint8_t* space = TuneLogTrailerSpace(&run_log, &capacity);
    const uint32_t size = RunPoseLogSize(&pose_log);
    const bool pose = space != NULL && size <= capacity &&
                      TuneLogTrailerCommit(&run_log, size);
#endif
    TuneLogFinish(&run_log, (TuneEndReason)reason);
    recording = false;
#if !HUIYA_FUSION_LOG_ENABLED
    if (pose) {
      pose_size = size;
      pose_space = space;
    }
#endif
  }
}
#if !HUIYA_FUSION_LOG_ENABLED
void RunLogPoseStep(const RunStep* step, const RunStepInput* input,
                    uint32_t elapsed_ms) {
  if (recording) {
    RunPoseLogStep(&pose_log, step, input, elapsed_ms);
  }
}
#endif
void RunLogBackground(void) {
#if !HUIYA_FUSION_LOG_ENABLED
  uint8_t* const space = pose_space;
  if (space != NULL) {
    (void)RunPoseLogEncode(&pose_log, space, pose_size);
    pose_space = NULL;
  }
#endif
  (void)TuneLogSealStep(&run_log);
}
bool RunLogInfo(uint32_t* generation, uint32_t* size, uint32_t* crc) {
  const TuneLogState state = atomic_load(&run_log.state);
  const uint32_t g = run_log.generation;
  const uint32_t n = TuneLogObjectSize(&run_log);
  const uint32_t c = run_log.crc;
  // 背景の読取りをT0が横取りしたら、異なる世代の情報を公開しない。
  // stateのatomic読取りで前後を囲み、取得後のHoldでも世代を照合する。
  if ((state != kTuneLogAvailable && state != kTuneLogReadHeld) || n == 0U ||
      atomic_load(&run_log.state) != state || run_log.generation != g) {
    return false;
  }
  *generation = g;
  *size = n;
  *crc = c;
  return true;
}
bool RunLogHold(uint32_t generation) {
  return TuneLogHold(&run_log, generation);
}
void RunLogRelease(void) { TuneLogRelease(&run_log); }
const uint8_t* RunLogData(void) { return TuneLogObjectData(&run_log); }
