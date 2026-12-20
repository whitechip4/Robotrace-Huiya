// Primary line steering shared by the tuning run "T:Line" and the Course Lab
// primary run. It keeps the Course Lab's call order:
// LineSteerTrack where a frame is sampled, then the caller's marker and
// crossing work, then LineSteerCommand. Portable C: no I/O, clock or RTOS; the
// caller supplies time and decides permission, crossing hold and settling.
#ifndef HUIYA_CORE_INC_LINE_STEER_H_
#define HUIYA_CORE_INC_LINE_STEER_H_
#include <stdbool.h>
#include <stdint.h>

#include "line_follow.h"
#include "line_track.h"
#include "yaw_reference.h"

typedef struct {
  LineTrackConfig track;
  LineFollowConfig follow;
  LineResponseConfig response;
  YawReferenceConfig yaw;
  float recovery_speed_m_s;  // Speed cap while re-capturing the line.
} LineSteerConfig;

typedef struct {
  float speed_m_s;             // Profiled speed reference, >= 0.
  float path_curvature_per_m;  // Reference path; 0 on the primary run.
  float line_bias_rad_s;       // Host-only steering offset; 0 on the robot.
  float crossing_yaw_rad_s;    // Held yaw while crossing.
  bool drive_permitted;        // Motion enabled this period.
  bool crossing;               // Crossing hold; always false in stage 1.
  bool settling;               // Stopping: curvature 0, no line correction.
  // The course run is waiting for its first line: the
  // path curvature with no line correction, still a valid command, and the
  // crossing hold does not steer. False for T:Line and the bench,
  // which keep their primary request.
  bool no_line;
  bool line_fresh;  // The tracked observation is within its maximum age.
} LineSteerCommandInput;

typedef struct {
  LineFollowOutput steering;
  YawReferenceOutput yaw;
  float yaw_rad_s;  // Final yaw reference; 0 unless valid.
  bool valid;       // False: the caller must stop driving.
} LineSteerCommandOutput;

typedef struct {
  LineSteerConfig config;
  LineTrack track;
  LineFollower follower;
  YawReference reference;
  LineTrackOutput tracked;  // Result of the latest LineSteerTrack.
  bool initialized;
} LineSteer;

// Clears all tracking, follow and yaw history; call at every run start.
bool LineSteerInit(LineSteer* steer, const LineSteerConfig* config);
// One accepted frame: LineTrackStep with the nonnegative encoder distance since
// the previous call. The result stays in steer->tracked; stop_required there
// is the caller's to latch (expiry or a bad frame).
bool LineSteerTrack(LineSteer* steer, const LineFrame* frame, uint64_t now_us,
                    float travelled_m, LineTrackCrossing crossing);
// Per control period, with or without a new frame: the optical loss (not edge
// following) has lasted the recovery time. LineTrack decides this only when it
// is called, so the supervisor asks here before any new frame is processed.
bool LineSteerLossExpired(const LineSteer* steer, uint64_t now_us);
// The requested speed, capped while the latest track result is re-capturing.
float LineSteerSpeedLimit(const LineSteer* steer, float requested_m_s);
// LineFollowStep then YawReferenceStep on the latest track result. Always
// fills output; false or output->valid false means the caller stops driving.
bool LineSteerCommand(LineSteer* steer, const LineSteerCommandInput* input,
                      float dt_s, LineSteerCommandOutput* output);
#endif  // HUIYA_CORE_INC_LINE_STEER_H_
