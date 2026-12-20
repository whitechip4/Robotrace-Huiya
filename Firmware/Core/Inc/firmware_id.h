#ifndef HUIYA_FIRMWARE_ID_H_
#define HUIYA_FIRMWARE_ID_H_
// The image's source fingerprint: the first 8 hex
// digits of a SHA-256 over Core sources, toolchain/*.mk and the toolchain lock
// (toolchain/project.mk). Saved with the first-run record and shown over UART
// so a record can be matched to the image that made it. An identity check, not
// authentication; host builds without it read 0 ("unknown").
#include <stdint.h>

#ifndef HUIYA_FIRMWARE_ID
#define HUIYA_FIRMWARE_ID 0
#endif
#define kFirmwareId ((uint32_t)(HUIYA_FIRMWARE_ID))
#endif
