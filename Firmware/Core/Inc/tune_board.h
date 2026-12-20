// Board owner of the tuning log (TUNING=1 image only).
// Holds the dedicated .axisram buffer and the TuneLog state; the control step
// records through TuneBoardLog(), the background task seals and serves UART
// object 3. Never compiled into the normal image.
#ifndef HUIYA_CORE_INC_TUNE_BOARD_H_
#define HUIYA_CORE_INC_TUNE_BOARD_H_
#include <stdbool.h>
#include <stdint.h>

#include "tune_log.h"
extern uint8_t gTuneLogBuffer[TUNE_LOG_BUFFER_BYTES];
// Before the scheduler starts; the NOLOAD buffer holds no valid data at boot.
void TuneBoardInit(void);
// Control step owner (controlTask): record through this object only.
TuneLog* TuneBoardLog(void);
// backgroundTask: seals a finished log, at most 480 bytes per call.
void TuneBoardBackground(void);
// UART raw object 3 view (backgroundTask, no I/O).
bool TuneBoardLogInfo(uint32_t* generation, uint32_t* size, uint32_t* crc);
// Records in the published log (0 unless available or read_held); the object
// size also carries the trailer, so it is not a record count.
uint32_t TuneBoardLogRecords(void);
bool TuneBoardLogHold(uint32_t generation);
void TuneBoardLogRelease(void);
const uint8_t* TuneBoardLogData(void);
// UI (backgroundTask): drops the previous log before a run is armed or on
// request; false while a READ handle holds it ("Log: reading").
bool TuneBoardLogDiscard(void);
bool TuneBoardLogReading(void);
// The yaw-rate and line-pair mailboxes moved to run_input_board.h (F4), so
// the runs of the normal image read the same ones.
#endif  // HUIYA_CORE_INC_TUNE_BOARD_H_
