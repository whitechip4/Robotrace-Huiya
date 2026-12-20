#include "line_track.h"

#include <float.h>
#include <math.h>
#include <stddef.h>

typedef struct {
  float x_m, y_m, weight, peak, width_m;
  int first, last;
  uint16_t mask;
} Group;

static bool Nonnegative(float value) { return isfinite(value) && value >= 0; }

bool LineTrackReanchor(LineTrack* track, const LineFrame* frame,
                       uint64_t now_us, float expected_y_m, float max_error_m) {
  if (!track || !track->initialized || !frame || !track->recovering ||
      (track->latest.stop_required && track->latest.status != kTrackExpired) ||
      track->latest.observation.valid || now_us != track->last_now_us ||
      frame->captured_us != track->last_frame_us ||
      frame->on_id != track->generation || !isfinite(expected_y_m) ||
      !isfinite(max_error_m) || max_error_m <= 0 || max_error_m > .02f) {
    return false;
  }
  LineObservation actual;
  if (!LineProcess(&track->config.process, frame, now_us, &actual) ||
      fabsf(actual.y_m - expected_y_m) > max_error_m ||
      fabsf(actual.y_m - track->anchor_y_m) <=
          track->config.search_half_width_m) {
    return false;
  }
  track->anchor_x_m = actual.x_m;
  track->anchor_y_m = actual.y_m;
  track->confirmations = 0;
  return true;
}

bool LineTrackInit(LineTrack* track, const LineTrackConfig* config) {
  if (track == NULL || config == NULL) {
    return false;
  }
  const LineFrame frame = {.off_mask = UINT16_MAX,
                           .on_mask = UINT16_MAX,
                           .off_before_on = true,
                           .all_channels_complete = true};
  LineObservation raw;
  (void)LineProcess(&config->process, &frame, 0, &raw);
  const float right = config->process.channel[0].y_m;
  const float left = config->process.channel[HUIYA_LINE_CHANNELS - 1].y_m;
  if (raw.status == kLineBadCalibration || right >= 0 || left <= 0 ||
      !Nonnegative(config->search_half_width_m) ||
      config->search_half_width_m == 0 ||
      config->search_half_width_m > (left - right) / 2 ||
      !Nonnegative(config->max_shift_m_s) || config->max_shift_m_s > 100 ||
      !Nonnegative(config->tie_margin_m) ||
      config->tie_margin_m >= config->search_half_width_m ||
      !Nonnegative(config->edge_margin_m) ||
      config->edge_margin_m >= (left - right) / 4 || config->recovery_us == 0 ||
      config->reacquire_frames == 0) {
    return false;
  }
  *track = (LineTrack){.config = *config, .initialized = true};
  return true;
}

void LineTrackRestartOrder(LineTrack* track) {
  if (track != NULL && track->initialized) {
    track->order_free = true;
  }
}

static bool Save(LineTrack* t, LineTrackOutput* out, uint64_t now) {
  out->side = t->side;
  out->recovering = t->recovering;
  out->recovery_us = t->loss_active ? now - t->recovery_started_us : 0;
  out->recovery_distance_m = t->loss_active ? t->recovery_distance_m : 0;
  if (t->loss_active && out->recovery_us >= t->config.recovery_us) {
    out->status = kTrackExpired;
    out->valid = false;
  }
  // a course run waiting for its
  // first line is not stopped by a frame; RunStep's deadline from T0 is.
  out->stop_required =
      !out->valid && !(t->config.wait_first_line && !t->acquired);
  t->latest = *out;
  return out->valid;
}

// A frame that cannot be used (incomplete, stale, out of order, a
// bad distance) is dropped: the last output is carried, marked kTrackBadFrame
// for this call only, and nothing of the track changes. Only frames dropped for the whole recovery time while the line
// was acquired end it, as a continuous loss does (kTrackExpired).
static bool DropFrame(LineTrack* t, LineTrackOutput* out, uint64_t now) {
  ++t->dropped_frames;
  *out = t->latest;
  out->held_uncertain = false;
  const bool late = t->have_frame && now >= t->last_now_us &&
                    now - t->last_now_us >= t->config.recovery_us;
  if (t->loss_active) {
    (void)Save(t, out, now);
  } else if (t->acquired && late) {
    out->status = kTrackExpired;
    out->valid = false;
    out->stop_required = true;
    t->latest = *out;
  }
  if (out->status != kTrackExpired) {
    out->status = kTrackBadFrame;
  }
  return out->valid;
}

static bool HoldUncertain(LineTrack* t, LineTrackOutput* out, uint64_t now) {
  const uint16_t saturated = out->observation.saturation_mask;
  const uint16_t unknown = out->observation.unknown_mask;
  const bool valid = DropFrame(t, out, now);
  // Export the current pair's diagnostics without moving the steering sample.
  out->held_uncertain = true;
  out->raw_status = kLineSaturated;
  out->observation.saturation_mask = saturated;
  out->observation.unknown_mask = unknown;
  return valid;
}

static int GroupEdgeSide(const Group* g, uint16_t unknown) {
  const int side = LineGroupEdge(unknown, g->first, g->last);
  if (side != 0) {
    return side;
  }
  return g->first == 0 ? -1 : g->last == HUIYA_LINE_CHANNELS - 1 ? 1 : 0;
}

// Extract whole contiguous groups BEFORE applying the search window. Cropping
// all-white/merged marker responses must not manufacture a thin valid line.
static bool SelectGroup(const LineTrack* t, const LineObservation* raw,
                        float radius, LineTrackCrossing crossing,
                        uint16_t search_seen, Group* selected,
                        bool* ambiguous) {
  const LineProcessConfig* cfg = &t->config.process;
  float best = FLT_MAX, second = FLT_MAX;
  int candidates = 0;
  int passing = 0;  // Passing groups anywhere on the array.
  Group only = {0};
  for (int i = 0; i < HUIYA_LINE_CHANNELS;) {
    if (!LinePointConnected(raw, (unsigned)i, cfg->threshold)) {
      ++i;
      continue;
    }
    Group g = {.first = i};
    while (i < HUIYA_LINE_CHANNELS &&
           LinePointConnected(raw, (unsigned)i, cfg->threshold)) {
      const float w = fmaxf(0, raw->reflection[i] - cfg->threshold);
      g.x_m += cfg->channel[i].x_m * w;
      g.y_m += cfg->channel[i].y_m * w;
      g.weight += w;
      g.peak = fmaxf(g.peak, raw->reflection[i]);
      g.mask |= (uint16_t)(1U << i);
      g.last = i++;
    }
    g.width_m = cfg->channel[g.last].y_m - cfg->channel[g.first].y_m;
    if (g.weight < cfg->min_weight || g.peak < cfg->min_peak ||
        g.width_m > cfg->max_width_m) {
      continue;
    }
    g.x_m /= g.weight;
    g.y_m /= g.weight;
    ++passing;
    only = g;
    // As the circular array clears a crossing, its outer channels can
    // still see the transverse stripe. Keep the pre-existing search
    // anchor while the crossing hold is waiting for the through line.
    if (crossing != kTrackCrossNone &&
        GroupEdgeSide(&g, raw->unknown_mask) != 0) {
      continue;
    }
    const float d = t->acquired ? fabsf(g.y_m - t->anchor_y_m) : 0;
    if (t->acquired && d > radius) {
      continue;
    }
    ++candidates;
    if (d < best) {
      second = best;
      best = d;
      *selected = g;
    } else if (d < second) {
      second = d;
    }
  }
  *ambiguous = candidates > 1 &&
               (!t->acquired || second - best <= t->config.tie_margin_m);
  // past the stripe the only white an array can see is the
  // through line, which may have left the search window during the hold.
  // Take it when it is the one passing group on the whole array and every
  // point the search window sees (above the threshold, or saturated) is a
  // point of that group: a saturated or weak line still inside the window
  // keeps main's result, so a neighbouring line or a Corner marker is not
  // taken for it. Anything else leaves the search's result
  // unchanged. The rest of the step treats it as a group found in the
  // search.
  if (crossing == kTrackCrossPastStripe && t->acquired && candidates == 0 &&
      passing == 1 && (search_seen & (uint16_t)~only.mask) == 0) {
    *selected = only;
    return true;
  }
  return candidates > 0 && !*ambiguous;
}

static void InferredPoint(const LineTrack* t, LineTrackOutput* out) {
  if (t->side) {
    const int i = t->side > 0 ? HUIYA_LINE_CHANNELS - 1 : 0;
    out->x_m = t->config.process.channel[i].x_m;
    out->y_m = t->config.process.channel[i].y_m;
  } else {
    // No exit direction is observable after a sudden central dropout. Hold the
    // last actual steering point, explicitly marked unmeasured, for the grace.
    out->x_m = t->anchor_x_m;
    out->y_m = t->anchor_y_m;
  }
}

bool LineTrackStep(LineTrack* track, const LineFrame* frame, uint64_t now_us,
                   float travelled_m, LineTrackCrossing crossing,
                   LineTrackOutput* output) {
  if (output == NULL) {
    return false;
  }
  *output = (LineTrackOutput){.status = kTrackBadFrame, .stop_required = true};
  if (track == NULL || !track->initialized) {
    return false;
  }
  LineTrack* t = track;
  if (frame == NULL || !Nonnegative(travelled_m) ||
      (t->have_frame && (now_us < t->last_now_us ||
                         (now_us == t->last_now_us && travelled_m != 0)))) {
    return DropFrame(t, output, now_us);
  }
  (void)LineProcess(&t->config.process, frame, now_us, &output->observation);
  output->raw_status = output->observation.status;
  if (output->raw_status != kLineOk && output->raw_status != kLineLost &&
      output->raw_status != kLineAmbiguous && output->raw_status != kLineEdge &&
      output->raw_status != kLineSaturated) {
    return DropFrame(t, output, now_us);
  }
  // After LineTrackRestartOrder only the same ID and time is a repeat, and
  // the next new frame may have any ID and a later or earlier time.
  const bool repeated =
      t->have_frame && frame->on_id == t->generation &&
      (!t->order_free || frame->captured_us == t->last_frame_us);
  if (t->have_frame && !t->order_free &&
      ((repeated && frame->captured_us != t->last_frame_us) ||
       (!repeated &&
        (frame->captured_us <= t->last_frame_us ||
         (uint32_t)(frame->on_id - t->generation) > UINT32_MAX / 2)))) {
    return DropFrame(t, output, now_us);
  }
  // Expand only up to 2x the base window. Loss must not open the whole array
  // and silently attach to an unrelated marker on the opposite side.
  // Single precision (M1): the age rounds by at most 6e-8 of itself.
  const float age_s = (float)(now_us - t->last_seen_us) / 1000000;
  const float radius =
      fminf(2 * t->config.search_half_width_m,
            t->config.search_half_width_m + t->config.max_shift_m_s * age_s);
  const float threshold = t->config.process.threshold;
  bool line_in_search = false;
  uint16_t search_white = 0;
  for (int i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    if (!t->acquired ||
        fabsf(t->config.process.channel[i].y_m - t->anchor_y_m) <= radius) {
      output->search_mask |= (uint16_t)(1U << i);
      if (output->observation.reflection[i] > threshold) {
        line_in_search = true;
        search_white |= (uint16_t)(1U << i);
      }
    }
  }
  const uint16_t unknown = output->observation.unknown_mask;
  Group g = {0};
  bool ambiguous = false;
  const bool found =
      !repeated &&
      SelectGroup(t, &output->observation, radius, crossing,
                  search_white | (unknown & output->search_mask), &g,
                  &ambiguous);
  if (!repeated && !found && !line_in_search &&
      (unknown & output->search_mask) != 0) {
    return HoldUncertain(t, output, now_us);
  }
  if (t->loss_active) {
    // A distance accumulator: summed in double (M1 keeps them).
    const double d = (double)t->recovery_distance_m + (double)travelled_m;
    t->recovery_distance_m = (float)fmin(FLT_MAX, d);
  }
  t->last_now_us = now_us;
  if (repeated) {
    *output = t->latest;
    return Save(t, output, now_us);
  }
  t->have_frame = true;
  t->order_free = false;
  t->generation = frame->on_id;
  t->last_frame_us = frame->captured_us;
  if (!found) {
    output->observation.valid = false;
    output->observation.x_m = output->observation.y_m = 0;
    output->observation.status =
        ambiguous || output->raw_status == kLineAmbiguous ? kLineAmbiguous
                                                          : kLineLost;
    output->status = output->observation.status == kLineAmbiguous
                         ? kTrackAmbiguous
                         : kTrackUnknownLoss;
    if (!t->acquired) {
      return Save(t, output, now_us);
    }
    if (!t->loss_active) {
      t->loss_active = true;
      t->recovery_started_us = frame->captured_us;
      t->recovery_distance_m = travelled_m;
    }
    t->recovering = true;
    t->confirmations = 0;
    if (t->side) {
      output->status = t->side > 0 ? kTrackLostLeft : kTrackLostRight;
    }
    InferredPoint(t, output);
    output->valid = true;
    return Save(t, output, now_us);
  }
  const int edge_side = GroupEdgeSide(&g, unknown);
  const bool edge = edge_side != 0;
  const bool was_recovering = t->recovering;
  t->acquired = true;
  t->last_seen_us = frame->captured_us;
  if (edge) {
    t->side = (int8_t)edge_side;
  } else if (!t->loss_active) {
    const float right =
        t->config.process.channel[0].y_m + t->config.edge_margin_m;
    const float left = t->config.process.channel[HUIYA_LINE_CHANNELS - 1].y_m -
                       t->config.edge_margin_m;
    t->side = g.y_m <= right ? -1 : g.y_m >= left ? 1 : 0;
  }
  output->selected_mask = g.mask;
  output->observation.x_m = edge ? 0 : g.x_m;
  output->observation.y_m = edge ? 0 : g.y_m;
  output->observation.width_m = g.width_m;
  output->observation.weight = g.weight;
  output->observation.peak = g.peak;
  output->observation.valid = !edge;
  output->observation.status = edge ? kLineEdge : kLineOk;
  t->anchor_x_m = g.x_m;
  t->anchor_y_m = g.y_m;
  output->x_m = g.x_m;
  output->y_m = g.y_m;
  if (edge) {
    InferredPoint(t, output);
  }
  if (was_recovering) {
    if (++t->confirmations >= t->config.reacquire_frames) {
      t->recovering = edge;
      t->loss_active = false;
      t->confirmations = 0;
      t->recovery_distance_m = 0;
      if (!edge) {
        const float right =
            t->config.process.channel[0].y_m + t->config.edge_margin_m;
        const float left =
            t->config.process.channel[HUIYA_LINE_CHANNELS - 1].y_m -
            t->config.edge_margin_m;
        t->side = g.y_m <= right ? -1 : g.y_m >= left ? 1 : 0;
      }
    }
  }
  if (edge) {
    t->recovering = true;
  }
  output->status = edge ? (t->side > 0 ? kTrackEdgeLeft : kTrackEdgeRight)
                   : t->recovering ? kTrackReacquiring
                                   : kTrackFollowing;
  output->valid = true;
  return Save(t, output, now_us);
}
