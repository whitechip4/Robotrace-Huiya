#ifndef HUIYA_CORE_INC_RUN_LOG_H_
#define HUIYA_CORE_INC_RUN_LOG_H_

#include "tune_log.h"

#if HUIYA_FUSION_LOG_ENABLED
#include "run_step.h"

void RunLogFusionAppend(const RunStepInput* input, const float wheel_m_s[2],
                        const AccelForwardOutput* accel, bool gyro_from_wheel,
                        FusionLogMarker marker, uint32_t estimator_start_us,
                        uint32_t run_generation, const float gravity[3]);
#else
#include "run_pose_log.h"
#include "run_step.h"

// ：その周期の RunStepStep の後に、制御から。読むだけ。
// elapsed_ms は走行ログの T0 からの時刻（記録の t_ms と同じ）。
void RunLogPoseStep(const RunStep* step, const RunStepInput* input,
                    uint32_t elapsed_ms);
#endif

// RUNLOG像だけでリンク。制御の成否や物理出力へ作用しない付加的な記録。
// Initは起動時、Backgroundとobject3は背景、Begin/Append/Endは制御。
// BeginはT0のIq公開後に旧ログを置換。保持・封印中ならその走行は省略。
void RunLogInit(void);
// run_kind: TuneRunLogKind。
void RunLogBegin(uint16_t run_kind);
// （F5）：route_field が真の時だけ経路の欄を使うログ（TuneLogStartRunRoute）。
void RunLogBeginRoute(uint16_t run_kind, bool route_field);
void RunLogAppend(const TuneLogRecord* record);
void RunLogEnd(uint16_t reason);
void RunLogBackground(void);
bool RunLogInfo(uint32_t* generation, uint32_t* size, uint32_t* crc);
bool RunLogHold(uint32_t generation);
void RunLogRelease(void);
const uint8_t* RunLogData(void);

#endif  // HUIYA_CORE_INC_RUN_LOG_H_
