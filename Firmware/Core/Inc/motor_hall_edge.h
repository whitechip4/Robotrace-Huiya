#ifndef HUIYA_CORE_INC_MOTOR_HALL_EDGE_H_
#define HUIYA_CORE_INC_MOTOR_HALL_EDGE_H_
#include <stdbool.h>
#include <stdint.h>
enum { kMotorHallCaptureRevision = 2 };
typedef struct {
  uint64_t candidate_us, invalid_since_us;
  int32_t candidate_encoder, stable_encoder;
  uint8_t candidate, stable;
  bool invalid_active;
} MotorHallEdge;
typedef struct {
  uint64_t sampled_us;
  int32_t encoder, previous_encoder;
  uint8_t from_code, to_code;
  bool invalid_persistent;
} MotorHallEdgeEvent;
// Shared full-calibration/manual detector. Confirmation uses1ms of stability,
// but the event position/time belong to the FIRST candidate-code sample.
static inline bool MotorHallEdgeStep(MotorHallEdge* s, uint64_t now,
                                     int32_t encoder, uint8_t code,
                                     MotorHallEdgeEvent* e) {
  *e = (MotorHallEdgeEvent){0};
  if (code == 0 || code >= 7) {
    s->candidate = 0;
    if (!s->invalid_active) {
      s->invalid_active = true;
      s->invalid_since_us = now;
    }
    if (now - s->invalid_since_us >= 1000U) {
      e->invalid_persistent = true;
      s->stable = 0;
    }
    return false;
  }
  s->invalid_active = false;
  if (code != s->candidate) {
    s->candidate = code;
    s->candidate_us = now;
    s->candidate_encoder = encoder;
    return false;
  }
  if (code == s->stable || now - s->candidate_us < 1000U) {
    return false;
  }
  e->from_code = s->stable;
  e->to_code = code;
  e->encoder = s->candidate_encoder;
  e->previous_encoder = s->stable_encoder;
  e->sampled_us = s->candidate_us;
  s->stable = code;
  s->stable_encoder = s->candidate_encoder;
  return e->from_code != 0;
}
#endif
