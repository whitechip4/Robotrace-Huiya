#ifndef HUIYA_APP_H_
#define HUIYA_APP_H_

#include <stdbool.h>
#include <stdint.h>

// Foreground waiting state only. No event authorizes motor operation.
typedef struct {
  uint32_t candidate_since_ms;
  uint32_t heartbeat_since_ms;
  uint32_t beep_since_ms;
  bool candidate_pressed;
  bool stable_pressed;
  bool released;
  bool heartbeat;
  bool beep;
} App;

typedef struct {
  bool press_event;  // True for one Step only, after a stable release.
  bool heartbeat;
  bool beep;
} AppOutput;

// now_ms is a wrapping millisecond clock. Call Step at least every 10 ms.
void AppInit(App* app, bool pressed, uint32_t now_ms);
AppOutput AppStep(App* app, bool pressed, uint32_t now_ms);

#endif  // HUIYA_APP_H_
