#include "suction_hold.h"

static const uint32_t kPressDebounceMs = 20;

void SuctionHoldInit(SuctionHold* state) { *state = (SuctionHold){0}; }

bool SuctionHoldStep(SuctionHold* state, bool pressed, bool fault,
                     uint32_t now_ms) {
  state->fault = state->fault || fault;
  if (state->fault) {
    return false;
  }
  if (!pressed) {
    state->armed = true;
    state->pressing = false;
    return false;
  }
  if (!state->armed) {
    return false;
  }
  if (!state->pressing) {
    state->press_ms = now_ms;
    state->pressing = true;
  }
  return (uint32_t)(now_ms - state->press_ms) >= kPressDebounceMs;
}
