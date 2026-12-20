#ifndef HUIYA_SOUND_PLAYER_H_
#define HUIYA_SOUND_PLAYER_H_

#include "sound_bank.h"

typedef struct {
  Sound sound;
  SoundId current;
} SoundPlayer;

void SoundPlayerInit(SoundPlayer* player);
// Single-owner, bounded integer playback; poll every 10 ms. None continues,
// a valid request starts immediately and replaces the current sound. No queue.
// Disabled or invalid requests cancel; re-enabling never replays a request.
// Returns the frequency, or zero while paused/off. current stays set in pauses
// and becomes None on completion/cancellation. Unsigned clock wrap is
// supported.
uint32_t SoundPlayerStep(SoundPlayer* player, SoundId request, uint32_t now_ms,
                         bool enabled);

#endif  // HUIYA_SOUND_PLAYER_H_
