#ifndef HUIYA_CORE_INC_RUN_POSE_LOG_H_
#define HUIYA_CORE_INC_RUN_POSE_LOG_H_

// the second run's pose and its marker corrections,
// for the run log (version 10, the "POS1" block behind the records). Record
// only: it reads the step after the period and writes nothing the control
// reads. The run-log image (run_board.c) and the Simulator call the same
// functions, so the Simulator's dump is the robot's.
//
// Samples, one each 10 ms (the first period of each 10 ms of the run's time),
// the last kRunPoseLogSamples (8 s, as long as the run log's tail). 10 ms is
// 20 mm at 2 m/s, under the line sensor's own sample spacing of the pose
// (35 mm, RunPoseTrack), and a marker's correction shows within one sample.
// Events: every marker cross_pose looked at (RunCrossPoseTrace) and the
// match's rejections, one event per reason per period, the last
// kRunPoseLogEvents.
//
// Block layout, little-endian:
//   header 24 B: u32 magic "POS1", u16 version 1, u16 header bytes 24,
//     u8 sample bytes 24, u8 event bytes 40, u8 period ms 10, u8 reserved 0,
//     u16 sample count, u16 event count, u32 samples dropped (oldest
//     overwritten), u32 events dropped.
//   samples oldest first, 12 x 16 bit:
//     u16 slot (t = 10 ms x slot from the run log's T0)
//     i16 x_mm, y_mm: the follower's pose (route pose + offset), the
//         second run's estimate of where the robot is, in the plan's frame
//     i16 heading in 0.1 mrad, wrapped to +-pi
//     i16 optical_x_mm, optical_y_mm: offset from the line pull-in
//     i16 marker_x_mm, marker_y_mm: offset from marker corrections, applied
//     i16 pending_mm: marker correction still to move, along the path
//     i16 accel_fwd, accel_lat in 0.01 m/s2, body frame (forward, left)
//     u16 flags (kRunPoseLogFlag*)
//   events oldest first, 40 B:
//     u32 t_ms, u8 kind (RouteEventKind, 0xFF unknown), u8 result
//     (RunPoseLogResult, or 0x80 | RouteMatchReason for a rejection),
//     u16 event index (0xFFFF none), u8 have_path, u8 count (rejections of
//     that reason in the period, one event per reason), u16 reserved,
//     i32 detected_mm, i32 predicted_mm,
//     i16 target_offset_mm, est_x_mm, est_y_mm (the estimate at the
//     detection), line_x_mm, line_y_mm (the record's point), error_mm
//     (along the line), along_mm, dx_mm, dy_mm (what the pose was moved by),
//     u16 reserved.
// INT16_MIN (i32: INT32_MIN) is "not known".

#include <stdbool.h>
#include <stdint.h>

#include "run_step.h"

#define RUN_POSE_LOG_MAGIC 0x31534F50u  // ASCII "POS1" little-endian.
#define RUN_POSE_LOG_VERSION 1u
#define RUN_POSE_LOG_HEADER_BYTES 24u
#define RUN_POSE_LOG_SAMPLE_BYTES 24u
#define RUN_POSE_LOG_EVENT_BYTES 40u
#define RUN_POSE_LOG_PERIOD_MS 10u
enum { kRunPoseLogSamples = 800, kRunPoseLogEvents = 64 };
#define RUN_POSE_LOG_BYTES                                    \
  (RUN_POSE_LOG_HEADER_BYTES +                                \
   RUN_POSE_LOG_SAMPLE_BYTES * (uint32_t)kRunPoseLogSamples + \
   RUN_POSE_LOG_EVENT_BYTES * (uint32_t)kRunPoseLogEvents)

enum {
  kRunPoseLogFlagPose = 1u << 0,       // Route pose given to the follower.
  kRunPoseLogFlagPath = 1u << 1,       // The path output was valid.
  kRunPoseLogFlagAccel = 1u << 2,      // accel_fwd/lat hold the IMU's sample.
  kRunPoseLogFlagCorrected = 1u << 3,  // The follower's pose_corrected.
  kRunPoseLogFlagLine = 1u << 4,       // The follower's line_matched.
};
typedef enum {
  kRunPoseLogApplied = 0,     // Moved the pose.
  kRunPoseLogNoPose = 1,      // RunCrossPoseSkipNoPose.
  kRunPoseLogNoPath = 2,      // RunCrossPoseSkipNoPath.
  kRunPoseLogOther = 3,       // RunCrossPoseSkipOther.
  kRunPoseLogCornerKept = 4,  // A Corner cross_pose 1 does not move by.
  kRunPoseLogRejected = 0x80  // | RouteMatchReason: the match refused it.
} RunPoseLogResult;

typedef struct {
  uint16_t slot;
  int16_t x_mm, y_mm, heading_100urad;
  int16_t optical_x_mm, optical_y_mm, marker_x_mm, marker_y_mm, pending_mm;
  int16_t accel_fwd_cm_s2, accel_lat_cm_s2;
  uint16_t flags;
} RunPoseLogSample;
typedef struct {
  uint32_t t_ms;
  uint8_t kind, result;
  uint16_t event_index;
  uint8_t have_path, count;
  int32_t detected_mm, predicted_mm;
  int16_t target_offset_mm, est_x_mm, est_y_mm, line_x_mm, line_y_mm;
  int16_t error_mm, along_mm, dx_mm, dy_mm;
} RunPoseLogEvent;
typedef struct {
  RunPoseLogSample samples[kRunPoseLogSamples];
  RunPoseLogEvent events[kRunPoseLogEvents];
  uint32_t sample_next, sample_count, sample_dropped;
  uint32_t event_next, event_count, event_dropped;
  uint32_t trace_seen;
  uint32_t reason_seen[kRouteMatchReasonCount];  // rejected_by_reason seen.
  uint32_t last_slot;
  bool started;
} RunPoseLog;

void RunPoseLogReset(RunPoseLog* log);
// After RunStepStep of a period of the run, with elapsed_ms from the run
// log's T0. Reads only.
void RunPoseLogStep(RunPoseLog* log, const RunStep* step,
                    const RunStepInput* input, uint32_t elapsed_ms);
// The block's size as written now (RUN_POSE_LOG_BYTES at most).
uint32_t RunPoseLogSize(const RunPoseLog* log);
// Writes the block (RUN_POSE_LOG_BYTES at most) and returns its size, 0 when
// out is too small.
uint32_t RunPoseLogEncode(const RunPoseLog* log, uint8_t* out,
                          uint32_t capacity);

#endif  // HUIYA_CORE_INC_RUN_POSE_LOG_H_
