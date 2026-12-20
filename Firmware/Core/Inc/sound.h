#ifndef HUIYA_SOUND_H_
#define HUIYA_SOUND_H_

#include <stdbool.h>
#include <stdint.h>

enum {
  kSoundMaxSegments = 8,
  kSoundTickMs = 10,
  kSoundMinHz = 300,
  kSoundMaxHz = 10000,
  kSoundMaxDurationMs = 3000,
  kSoundCurveHold = 0,
  kSoundCurveLinear = 1,
  kSoundCurveEase = 2,
};

typedef struct {
  uint32_t start_hz;
  uint32_t end_hz;
  uint16_t duration_ms;
  uint16_t curve;
} SoundSegment;

typedef struct {
  uint16_t segment_count;
  SoundSegment segments[kSoundMaxSegments];
} SoundProfile;

// Distinct fixed warning: three constant-pitch short tones, no allocation.
const SoundProfile* SoundBatteryWarningProfile(void);
const SoundProfile* SoundSlowdownProfile(void);
// Pure bounded operations. A pause has both frequencies zero. Hold requires
// equal endpoints. Durations are 10..1000 ms in 10 ms steps, total <=3000 ms.
bool SoundValidate(const SoundProfile* profile);
uint32_t SoundDurationMs(const SoundProfile* profile);
// Samples are held for 10 ms. A sweep reaches end_hz on its final frame;
// a one-frame (10 ms) segment plays start_hz only. End/invalid profiles are
// off.
uint32_t SoundFrequencyAt(const SoundProfile* profile, uint32_t elapsed_ms);
// TIM15 at 280 MHz / (279+1): ARR=period_ticks-1, CCR1=high_ticks.
// Off/invalid frequency yields zero for both. Output pointers may be NULL.
void SoundTimerTicks(uint32_t hz, uint32_t* period_ticks, uint32_t* high_ticks);

typedef struct {
  SoundProfile profile;
  uint32_t start_ms;
  uint32_t duration_ms;
  bool active;
} Sound;

// Copies the profile; the caller can reuse/edit its original immediately.
// Single-owner state; call Step at least once per 10 ms for normal playback.
// Unsigned clock wrap is supported. Late calls skip overdue frames.
void SoundInit(Sound* sound);
bool SoundStart(Sound* sound, const SoundProfile* profile, uint32_t now_ms);
uint32_t SoundStep(Sound* sound, uint32_t now_ms);
void SoundStop(Sound* sound);

#endif  // HUIYA_SOUND_H_
