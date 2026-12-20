#include "sound.h"

#include <stddef.h>

const SoundProfile* SoundSlowdownProfile(void) {
  static const SoundProfile profile = {
      .segment_count = 1, .segments = {{4380, 1320, 100, kSoundCurveLinear}}};
  return &profile;
}

const SoundProfile* SoundBatteryWarningProfile(void) {
  static const SoundProfile profile = {
      .segment_count = 5,
      .segments = {{1800, 1800, 80, kSoundCurveHold},
                   {0, 0, 80, kSoundCurveHold},
                   {1800, 1800, 80, kSoundCurveHold},
                   {0, 0, 80, kSoundCurveHold},
                   {1800, 1800, 80, kSoundCurveHold}}};
  return &profile;
}

static const uint32_t kTimerHz = 1000000U;

static bool FrequencyValid(uint32_t hz) {
  return hz >= kSoundMinHz && hz <= kSoundMaxHz;
}

bool SoundValidate(const SoundProfile* profile) {
  if (profile == NULL || profile->segment_count == 0U ||
      profile->segment_count > kSoundMaxSegments) {
    return false;
  }
  uint32_t duration_ms = 0;
  for (uint16_t i = 0; i < profile->segment_count; ++i) {
    const SoundSegment* segment = &profile->segments[i];
    const bool pause = segment->start_hz == 0U && segment->end_hz == 0U;
    if ((!pause && (!FrequencyValid(segment->start_hz) ||
                    !FrequencyValid(segment->end_hz))) ||
        segment->duration_ms < kSoundTickMs || segment->duration_ms > 1000U ||
        segment->duration_ms % kSoundTickMs != 0U ||
        segment->curve > kSoundCurveEase ||
        (segment->curve == kSoundCurveHold &&
         segment->start_hz != segment->end_hz)) {
      return false;
    }
    duration_ms += segment->duration_ms;
  }
  return duration_ms <= kSoundMaxDurationMs;
}

uint32_t SoundDurationMs(const SoundProfile* profile) {
  if (!SoundValidate(profile)) {
    return 0;
  }
  uint32_t duration_ms = 0;
  for (uint16_t i = 0; i < profile->segment_count; ++i) {
    duration_ms += profile->segments[i].duration_ms;
  }
  return duration_ms;
}

static uint32_t SegmentFrequency(const SoundSegment* segment, uint32_t ms) {
  if (segment->curve == kSoundCurveHold ||
      segment->duration_ms == kSoundTickMs) {
    return segment->start_hz;
  }
  const uint64_t span = segment->duration_ms - kSoundTickMs;
  uint64_t numerator = ms;
  uint64_t denominator = span;
  if (segment->curve == kSoundCurveEase) {
    // Smoothstep: 3t^2-2t^3; bounded integer operands retain exact endpoints.
    numerator = (uint64_t)ms * ms * (3U * span - 2U * ms);
    denominator = span * span * span;
  }
  const int64_t delta = (int64_t)segment->end_hz - (int64_t)segment->start_hz;
  const int64_t offset = delta * (int64_t)numerator / (int64_t)denominator;
  return (uint32_t)((int64_t)segment->start_hz + offset);
}

uint32_t SoundFrequencyAt(const SoundProfile* profile, uint32_t elapsed_ms) {
  if (!SoundValidate(profile)) {
    return 0;
  }
  uint32_t frame_ms = elapsed_ms - elapsed_ms % kSoundTickMs;
  for (uint16_t i = 0; i < profile->segment_count; ++i) {
    const SoundSegment* segment = &profile->segments[i];
    if (frame_ms < segment->duration_ms) {
      return SegmentFrequency(segment, frame_ms);
    }
    frame_ms -= segment->duration_ms;
  }
  return 0;
}

void SoundTimerTicks(uint32_t hz, uint32_t* period_ticks,
                     uint32_t* high_ticks) {
  const uint32_t period = FrequencyValid(hz) ? kTimerHz / hz : 0U;
  if (period_ticks != NULL) {
    *period_ticks = period;
  }
  if (high_ticks != NULL) {
    *high_ticks = period / 2U;
  }
}

void SoundInit(Sound* sound) {
  if (sound != NULL) {
    *sound = (Sound){0};
  }
}

bool SoundStart(Sound* sound, const SoundProfile* profile, uint32_t now_ms) {
  if (sound == NULL) {
    return false;
  }
  const uint32_t duration_ms = SoundDurationMs(profile);
  if (duration_ms == 0U) {
    SoundStop(sound);
    return false;
  }
  sound->profile = *profile;
  sound->start_ms = now_ms;
  sound->duration_ms = duration_ms;
  sound->active = true;
  return true;
}

uint32_t SoundStep(Sound* sound, uint32_t now_ms) {
  if (sound == NULL || !sound->active) {
    return 0;
  }
  const uint32_t elapsed_ms = now_ms - sound->start_ms;
  if (elapsed_ms >= sound->duration_ms) {
    SoundStop(sound);
    return 0;
  }
  return SoundFrequencyAt(&sound->profile, elapsed_ms);
}

void SoundStop(Sound* sound) {
  if (sound != NULL) {
    sound->active = false;
  }
}
