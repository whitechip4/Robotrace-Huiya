#ifndef HUIYA_CORE_INC_LINE_MARKER_H_
#define HUIYA_CORE_INC_LINE_MARKER_H_

#include <stddef.h>

#include "line_process.h"

enum { kLineMarkerMaxCandidates = 8 };
typedef enum { kLineMarkerUnknown } LineMarkerQuality;
typedef enum {
  kLineMarkerExtra,
  kLineMarkerWide,
  kLineMarkerUnresolved
} LineMarkerFeature;
typedef struct {
  uint16_t selected_main_mask;
  // The owner predicts main-line visibility from the LOCAL recorded map at
  // each calibrated sensor (x,y), using pose uncertainty. The PCB array is an
  // arc, not a row at one X. Never use catalog truth or the next marker's ID.
  uint16_t expected_main_mask;
  bool expected_valid;
} LineMarkerReference;
typedef struct {
  uint16_t mask;
  float x_m, y_m, width_m;
  LineMarkerFeature feature;
  LineMarkerQuality quality;
  uint8_t fresh_frames;
  bool persistent;
} LineMarkerCandidate;
typedef struct {
  float reflection[HUIYA_LINE_CHANNELS];  // All normalized OFF/ON channels.
  LineMarkerCandidate candidates[kLineMarkerMaxCandidates];
  size_t count;
  uint32_t generation;
  uint64_t captured_us;
  LineStatus raw_status;
  bool valid, fresh, continuous;
} LineMarkerOutput;
typedef struct {
  const LineProcessConfig* process;
  uint16_t previous_masks[kLineMarkerMaxCandidates];
  size_t previous_count;
  uint32_t generation;
  uint64_t captured_us;
  bool initialized, have_frame;
} LineMarker;

// Bounded diagnostic feature extraction. The config must stay immutable/alive.
// Primary RouteEvent has no observed paint shape/width/orientation, and
// effective optical spot offsets remain unmeasured. These inputs cannot prove
// a feature is a Corner. Every candidate therefore remains Unknown, even after
// two fresh frames; no marker ID, correction event, gate or goal is produced.
bool LineMarkerInit(LineMarker* marker, const LineProcessConfig* process);
// Normalize all 16 channels BEFORE selecting whole groups. A broad/merged
// group is never cropped using the tracking mask. Only a whole narrow selected
// group contained in the map's expected mask is omitted as the main line.
// Duplicate frames never confirm. A skipped pair within kLineMaxPairGapUs of
// capture time stays continuous; loss, an older ID, a longer gap and invalid
// acquisition reset temporal evidence. Caller may visualize candidates but
// must not promote Unknown quality to affirmative RouteMatch observation
// evidence.
bool LineMarkerStep(LineMarker* marker, const LineFrame* frame,
                    const LineMarkerReference* reference, uint64_t now_us,
                    LineMarkerOutput* output);
// The optical context is unknown: the temporal evidence
// restarts, so the next frame is not continuous and no candidate keeps its
// fresh-frame count. false: not initialized.
bool LineMarkerDiscardObservation(LineMarker* marker);

#endif  // HUIYA_CORE_INC_LINE_MARKER_H_
