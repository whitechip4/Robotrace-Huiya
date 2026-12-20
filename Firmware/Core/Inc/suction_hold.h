#ifndef HUIYA_CORE_INC_SUCTION_HOLD_H_
#define HUIYA_CORE_INC_SUCTION_HOLD_H_

#include <stdbool.h>
#include <stdint.h>

typedef struct {
  uint32_t press_ms;
  bool armed;
  bool pressing;
  bool fault;
} SuctionHold;

// Always begins inhibited, including when SW1 is held through reset.
void SuctionHoldInit(SuctionHold* state);
// Raw release stops immediately. Press must stay low for 20 ms. Fault latches
// until reset. now_ms is a wrapping monotonic millisecond clock.
bool SuctionHoldStep(SuctionHold* state, bool pressed, bool fault,
                     uint32_t now_ms);

#endif  // HUIYA_CORE_INC_SUCTION_HOLD_H_
