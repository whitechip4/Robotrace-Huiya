#include "sound_player.h"

#include <stddef.h>

void SoundPlayerInit(SoundPlayer* player) {
  if (player != NULL) {
    SoundInit(&player->sound);
    player->current = kSoundNone;
  }
}

uint32_t SoundPlayerStep(SoundPlayer* player, SoundId request, uint32_t now_ms,
                         bool enabled) {
  if (player == NULL) {
    return 0;
  }
  if (!enabled) {
    SoundStop(&player->sound);
    player->current = kSoundNone;
    return 0;
  }
  if (request != kSoundNone) {
    if (!SoundStart(&player->sound, SoundBankGet(request), now_ms)) {
      player->current = kSoundNone;
      return 0;
    }
    player->current = request;
  }
  const uint32_t hz = SoundStep(&player->sound, now_ms);
  if (!player->sound.active) {
    player->current = kSoundNone;
  }
  return hz;
}
