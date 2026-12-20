#include "line_marker.h"

#include <math.h>

static bool RawUsable(LineStatus status) {
  return status == kLineOk || status == kLineLost || status == kLineAmbiguous ||
         status == kLineEdge || status == kLineSaturated;
}
bool LineMarkerInit(LineMarker* m, const LineProcessConfig* process) {
  if (m == NULL) {
    return false;
  }
  *m = (LineMarker){0};
  const LineFrame frame = {.off_mask = UINT16_MAX,
                           .on_mask = UINT16_MAX,
                           .off_before_on = true,
                           .all_channels_complete = true};
  LineObservation raw;
  (void)LineProcess(process, &frame, 0, &raw);
  if (!RawUsable(raw.status)) {
    return false;
  }
  *m = (LineMarker){.process = process, .initialized = true};
  return true;
}
bool LineMarkerDiscardObservation(LineMarker* m) {
  if (m == NULL || !m->initialized) {
    return false;
  }
  m->have_frame = false;
  m->previous_count = 0;
  return true;
}
static bool Invalid(LineMarker* m) {
  if (m != NULL) {
    m->have_frame = false;
    m->previous_count = 0;
  }
  return false;
}
bool LineMarkerStep(LineMarker* m, const LineFrame* frame,
                    const LineMarkerReference* reference, uint64_t now_us,
                    LineMarkerOutput* out) {
  if (out == NULL) {
    return Invalid(m);
  }
  *out = (LineMarkerOutput){.raw_status = kLineBadInput};
  if (m == NULL || !m->initialized || frame == NULL) {
    return Invalid(m);
  }
  LineObservation raw;
  (void)LineProcess(m->process, frame, now_us, &raw);
  out->raw_status = raw.status;
  if (!RawUsable(raw.status)) {
    return Invalid(m);
  }
  for (size_t i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    out->reflection[i] = raw.reflection[i];
  }
  out->generation = raw.generation;
  out->captured_us = raw.captured_us;
  if (m->have_frame && frame->on_id == m->generation) {
    if (frame->captured_us != m->captured_us) {
      return Invalid(m);
    }
    out->valid = true;
    return true;
  }
  if (m->have_frame && frame->captured_us <= m->captured_us) {
    return Invalid(m);
  }
  // A skipped pair (a forward ID gap, wrap-safe) keeps continuity when the
  // capture-time gap is bounded; an older ID or a longer gap restarts the
  // temporal evidence.
  out->continuous =
      m->have_frame &&
      (uint32_t)(frame->on_id - m->generation) - 1u < UINT32_MAX / 2u &&
      frame->captured_us > m->captured_us &&
      frame->captured_us - m->captured_us <= kLineMaxPairGapUs;
  if (!out->continuous) {
    m->previous_count = 0;
  }
  out->fresh = true;
  const LineProcessConfig* process = m->process;
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS;) {
    if (!LinePointConnected(&raw, i, process->threshold)) {
      ++i;
      continue;
    }
    const unsigned first = i;
    float weight = 0, x = 0, y = 0;
    uint16_t mask = 0;
    while (i < HUIYA_LINE_CHANNELS &&
           LinePointConnected(&raw, i, process->threshold)) {
      const float w = fmaxf(0, raw.reflection[i] - process->threshold);
      x += process->channel[i].x_m * w;
      y += process->channel[i].y_m * w;
      weight += w;
      mask |= (uint16_t)(1u << i);
      ++i;
    }
    const float width =
        process->channel[i - 1].y_m - process->channel[first].y_m;
    const bool wide = width > process->max_width_m;
    const bool selected =
        reference != NULL && mask == reference->selected_main_mask;
    const bool predicted = reference != NULL && reference->expected_valid &&
                           (mask & reference->expected_main_mask) == mask;
    if (!wide && selected && predicted) {
      continue;
    }
    if (out->count == kLineMarkerMaxCandidates) {
      // Sixteen channels have at most eight disjoint nonempty groups.
      return Invalid(m);
    }
    LineMarkerCandidate candidate = {
        .mask = mask,
        .x_m = x / weight,
        .y_m = y / weight,
        .width_m = width,
        .feature = wide ? kLineMarkerWide
                        : ((reference != NULL &&
                            (mask & reference->selected_main_mask) != 0)
                               ? kLineMarkerUnresolved
                               : kLineMarkerExtra),
        .quality = kLineMarkerUnknown,
        .fresh_frames = 1};
    for (size_t j = 0; j < m->previous_count; ++j) {
      if (m->previous_masks[j] == mask) {
        candidate.fresh_frames = 2;
        break;
      }
    }
    candidate.persistent = candidate.fresh_frames >= 2;
    out->candidates[out->count++] = candidate;
  }
  m->previous_count = out->count;
  for (size_t i = 0; i < out->count; ++i) {
    m->previous_masks[i] = out->candidates[i].mask;
  }
  m->generation = frame->on_id;
  m->captured_us = frame->captured_us;
  m->have_frame = true;
  out->valid = true;
  return true;
}
