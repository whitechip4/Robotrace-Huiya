#ifndef HUIYA_CORE_INC_LINE_TRACK_H_
#define HUIYA_CORE_INC_LINE_TRACK_H_

#include "line_process.h"

typedef struct {
  LineProcessConfig process;
  float search_half_width_m;
  float max_shift_m_s;
  float tie_margin_m;
  float edge_margin_m;
  uint32_t
      recovery_us;  // Continuous loss timeout; distance does not shorten it.
  uint8_t reacquire_frames;
  // a course run waits for its first line. Before
  // the first acquisition a frame with no line or two candidates does not
  // set stop_required (RunStep's deadline from T0 ends the wait). False
  // for the bench and T:Line, which keep the stop on the first such frame.
  bool wait_first_line;
} LineTrackConfig;

typedef enum {
  kTrackUnacquired,
  kTrackFollowing,
  kTrackEdgeLeft,
  kTrackEdgeRight,
  kTrackLostLeft,
  kTrackLostRight,
  kTrackReacquiring,
  kTrackAmbiguous,
  kTrackUnknownLoss,
  kTrackExpired,
  kTrackBadFrame
} LineTrackStatus;

typedef struct {
  LineObservation observation;  // Selected measured group; all raw reflections.
  LineStatus raw_status;
  LineTrackStatus status;
  bool held_uncertain;  // This pair had no measurable line in its search.
  float x_m, y_m;  // Steering point, possibly inferred at the last exit edge.
  uint16_t search_mask, selected_mask;
  uint64_t recovery_us;
  float recovery_distance_m;
  int8_t
      side;  // +1 left, -1 right, 0 unknown. Never infer from all-black alone.
  bool valid;  // Steering allowed; observation.valid separately means measured.
  bool recovering;
  bool stop_required;
} LineTrackOutput;

typedef struct {
  LineTrackConfig config;
  LineTrackOutput latest;
  float anchor_x_m, anchor_y_m, recovery_distance_m;
  uint64_t last_now_us, last_frame_us, last_seen_us, recovery_started_us;
  uint32_t generation;
  uint32_t dropped_frames;  // Unusable frames dropped (record only).
  uint8_t confirmations;
  int8_t side;
  bool initialized, acquired, have_frame, recovering, loss_active;
  bool order_free;  // LineTrackRestartOrder: the next new frame's order.
} LineTrack;

// The crossing hold's stage, computed by the owner from LineCross each pair
// (no state of its own). Plain bool callers pass false (none) or true (stripe).
typedef enum {
  kTrackCrossNone = 0,
  // Hold active: groups clipped at the sensor edge are not search anchors.
  kTrackCrossStripe = 1,
  // Hold active and clear_m past its start: the transverse stripe is
  // out of every channel (Current/11 geometry: about 38 mm). When the search
  // selects nothing, the whole array has exactly one passing group, and every
  // point the search window sees (white or saturated) is in that group, it
  // is taken as the through line. Not for kRunAdvanced.
  kTrackCrossPastStripe = 2,
} LineTrackCrossing;

bool LineTrackInit(LineTrack* track, const LineTrackConfig* config);
// travelled_m is nonnegative encoder distance since the previous CALL,
// including repeated sensor frames. New timestamps/generations alone count for
// recovery. An unusable frame (saturated, incomplete, stale, out of order, a
// bad distance) is dropped: the previous output is carried with status
// kTrackBadFrame for that call and the next good frame continues; frames
// dropped for the whole recovery time while acquired expire as a loss does.
// Loss expiry requests stop; the primary drive supervisor
// latches it. During a crossing hold, groups clipped at the sensor edge
// cannot become tracking anchors; past the stripe see kTrackCrossPastStripe.
// No ADC/RTOS/heap.
bool LineTrackStep(LineTrack* track, const LineFrame* frame, uint64_t now_us,
                   float travelled_m, LineTrackCrossing crossing,
                   LineTrackOutput* output);
// The owner restarts the pair sequence (a new run may restart the optical
// IDs): the next new frame is not checked against the previous ID and time;
// the last frame again (same ID and capture time) is still a repeat. The
// line state and the loss deadline stay.
void LineTrackRestartOrder(LineTrack* track);

// An independently localized recorded route may identify a clean line outside
// the old mask after an intentional blind interval. Move only the search
// anchor; keep loss deadlines and require the usual subsequent fresh-frame
// recovery. Call after Step on the same frame. Never supply an inferred/desired
// line as a measurement; this function processes the actual complete frame
// again. The advanced supervisor must still permit motion. An expired primary
// loss request remains asserted until real recovery.
bool LineTrackReanchor(LineTrack* track, const LineFrame* frame,
                       uint64_t now_us, float expected_y_m, float max_error_m);

#endif  // HUIYA_CORE_INC_LINE_TRACK_H_
