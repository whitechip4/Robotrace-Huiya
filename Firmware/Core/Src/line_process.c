#include "line_process.h"

#include <math.h>
#include <stddef.h>

static bool Positive(float value) { return isfinite(value) && value > 0; }
static bool Fail(LineObservation* output, LineStatus status) {
  output->x_m = output->y_m = 0;
  output->valid = false;
  output->status = status;
  return false;
}

// Join active points across unknown channels only when bounded on both sides.
static uint16_t BridgeUnknown(uint16_t active, uint16_t unknown) {
  uint16_t bridged = 0;
  uint16_t pending = 0;
  bool bounded_left = false;
  unsigned gap = 0;
  for (unsigned i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    const uint16_t bit = (uint16_t)(1U << i);
    if (unknown & bit) {
      ++gap;
      if (bounded_left) {
        pending |= bit;
      }
    } else {
      bounded_left = (active & bit) != 0;
      if (bounded_left && gap <= 2) {
        bridged |= pending;
      }
      pending = 0;
      gap = 0;
    }
  }
  return bridged;
}

bool LineProcess(const LineProcessConfig* config, const LineFrame* frame,
                 uint64_t now_us, LineObservation* output) {
  if (output == NULL) {
    return false;
  }
  *output = (LineObservation){.status = kLineBadInput};
  if (config == NULL || frame == NULL) {
    return false;
  }
  if (!isfinite(config->threshold) || config->threshold < 0 ||
      config->threshold >= 1 || !Positive(config->min_peak) ||
      config->min_peak <= config->threshold || config->min_peak > 1 ||
      !Positive(config->min_weight) ||
      config->min_weight > HUIYA_LINE_CHANNELS ||
      !Positive(config->max_width_m) || config->saturation_count == 0 ||
      config->max_age_us == 0) {
    return Fail(output, kLineBadCalibration);
  }
  for (int i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    const LineChannel* c = &config->channel[i];
    if (!Positive(c->x_m) || c->x_m > 1 || !isfinite(c->y_m) ||
        fabsf(c->y_m) > 1 || !isfinite(c->black_delta) ||
        !isfinite(c->white_delta) ||
        !Positive(c->white_delta - c->black_delta) ||
        (i > 0 && c->y_m <= config->channel[i - 1].y_m)) {
      return Fail(output, kLineBadCalibration);
    }
  }
  if (!frame->off_before_on || !frame->all_channels_complete ||
      frame->off_mask != UINT16_MAX || frame->on_mask != UINT16_MAX ||
      frame->off_id != frame->on_id) {
    return Fail(output, kLineIncomplete);
  }
  if (frame->captured_us > now_us ||
      now_us - frame->captured_us > config->max_age_us) {
    return Fail(output, kLineStale);
  }
  output->generation = frame->on_id;
  output->captured_us = frame->captured_us;
  int first = -1, last = -1;
  uint16_t active = 0;
  float x_sum = 0, y_sum = 0;
  for (int i = 0; i < HUIYA_LINE_CHANNELS; ++i) {
    const uint16_t bit = (uint16_t)(1U << i);
    const bool off_saturated = frame->off[i] >= config->saturation_count;
    const bool on_saturated = frame->on[i] >= config->saturation_count;
    if (off_saturated || on_saturated) {
      output->saturation_mask |= bit;
    }
    if (off_saturated) {
      output->unknown_mask |= bit;
      continue;
    }
    const LineChannel* c = &config->channel[i];
    const int32_t delta = (int32_t)frame->on[i] - (int32_t)frame->off[i];
    // Single precision in the 1 ms path (M1): |delta| < 2^24 is exact.
    const float normalized =
        ((float)delta - c->black_delta) / (c->white_delta - c->black_delta);
    if (on_saturated && normalized < 1) {
      // A clipped lower bound below calibrated white cannot establish either
      // polarity's line strength.
      output->unknown_mask |= bit;
      continue;
    }
    const float clipped = fminf(1, fmaxf(0, normalized));
    const float reflection = config->black_line ? 1 - clipped : clipped;
    output->reflection[i] = reflection;
    output->peak = fmaxf(output->peak, reflection);
    const float weight = fmaxf(0, reflection - config->threshold);
    if (weight > 0) {
      active |= bit;
      if (first < 0) {
        first = i;
      }
      last = i;
      x_sum += c->x_m * weight;
      y_sum += c->y_m * weight;
      output->weight += weight;
    }
  }
  if (output->unknown_mask != 0) {
    output->bridged_mask = BridgeUnknown(active, output->unknown_mask);
  }
  if (output->peak < config->min_peak || output->weight < config->min_weight ||
      first < 0) {
    return Fail(output, output->unknown_mask ? kLineSaturated : kLineLost);
  }
  output->width_m = config->channel[last].y_m - config->channel[first].y_m;
  const uint16_t span = (uint16_t)(((1U << (last - first + 1)) - 1U) << first);
  if ((active | output->bridged_mask) != span ||
      output->width_m > config->max_width_m) {
    return Fail(output, kLineAmbiguous);
  }
  if (LineGroupEdge(output->unknown_mask, first, last) != 0 || first == 0 ||
      last == HUIYA_LINE_CHANNELS - 1) {
    return Fail(output, kLineEdge);
  }
  output->x_m = x_sum / output->weight;
  output->y_m = y_sum / output->weight;
  output->status = kLineOk;
  output->valid = true;
  return true;
}
