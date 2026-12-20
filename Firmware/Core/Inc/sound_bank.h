#ifndef HUIYA_SOUND_BANK_H_
#define HUIYA_SOUND_BANK_H_

#include "sound.h"

typedef enum {
  kSoundNone,
  kSoundSelect,
  kSoundConfirm,
  kSoundMarker,
  kSoundCross,
  kSoundBatteryWarning,
  kSoundSlowdown,
  kSoundIdCount
} SoundId;

// Immutable accepted profiles, generated from Simulator/sound_profiles.json.
// None or an invalid id returns NULL.
const SoundProfile* SoundBankGet(SoundId id);

#endif  // HUIYA_SOUND_BANK_H_
