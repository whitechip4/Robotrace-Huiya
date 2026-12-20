#include "tune_board.h"

#include <stddef.h>
// Dedicated static buffer of the tuning image: header 32, parameters 104,
// 30 * 8000 records, the 456-byte load trailer and the 32-byte IMU block
// = 240,624 bytes.
// The route record/plan arrays stay where they are; no union with them.
uint8_t gTuneLogBuffer[TUNE_LOG_BUFFER_BYTES]
    __attribute__((section(".axisram"), aligned(32)));
static TuneLog tune_log;
void TuneBoardInit(void) { TuneLogInit(&tune_log, gTuneLogBuffer); }
TuneLog* TuneBoardLog(void) { return &tune_log; }
void TuneBoardBackground(void) {
  if (tune_log.state == kTuneLogSealing) {
    (void)TuneLogSealStep(&tune_log);
  }
}
bool TuneBoardLogInfo(uint32_t* generation, uint32_t* size, uint32_t* crc) {
  const uint32_t n = TuneLogObjectSize(&tune_log);
  if (n == 0 || generation == NULL || size == NULL || crc == NULL) {
    return false;
  }
  *generation = tune_log.generation;
  *size = n;
  *crc = tune_log.crc;
  return true;
}
uint32_t TuneBoardLogRecords(void) {
  return TuneLogObjectSize(&tune_log) ? tune_log.count : 0U;
}
bool TuneBoardLogHold(uint32_t generation) {
  return TuneLogHold(&tune_log, generation);
}
void TuneBoardLogRelease(void) { TuneLogRelease(&tune_log); }
const uint8_t* TuneBoardLogData(void) { return TuneLogObjectData(&tune_log); }
bool TuneBoardLogDiscard(void) { return TuneLogDiscard(&tune_log); }
bool TuneBoardLogReading(void) { return tune_log.state == kTuneLogReadHeld; }
