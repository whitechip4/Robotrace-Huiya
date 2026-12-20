#include "app.h"

#include <stddef.h>

static const uint32_t kDebounceMs = 30;
static const uint32_t kHeartbeatMs = 500;
static const uint32_t kBeepMs = 100;

void AppInit(App* app, bool pressed, uint32_t now_ms) {
  if (app == NULL) {
    return;
  }
  *app = (App){.candidate_since_ms = now_ms,
               .heartbeat_since_ms = now_ms,
               .candidate_pressed = pressed,
               .stable_pressed = pressed};
}

AppOutput AppStep(App* app, bool pressed, uint32_t now_ms) {
  AppOutput output = {0};
  if (app == NULL) {
    return output;
  }
  if (pressed != app->candidate_pressed) {
    app->candidate_pressed = pressed;
    app->candidate_since_ms = now_ms;
  }
  if ((uint32_t)(now_ms - app->candidate_since_ms) >= kDebounceMs) {
    if (!pressed) {
      app->released = true;
    } else if (!app->stable_pressed && app->released) {
      output.press_event = true;
      app->released = false;
      app->beep = true;
      app->beep_since_ms = now_ms;
    }
    app->stable_pressed = pressed;
  }
  if (app->beep && (uint32_t)(now_ms - app->beep_since_ms) >= kBeepMs) {
    app->beep = false;
  }
  const uint32_t periods =
      (uint32_t)(now_ms - app->heartbeat_since_ms) / kHeartbeatMs;
  if (periods != 0U) {
    app->heartbeat_since_ms += periods * kHeartbeatMs;
    if ((periods & 1U) != 0U) {
      app->heartbeat = !app->heartbeat;
    }
  }
  output.heartbeat = app->heartbeat;
  output.beep = app->beep;
  return output;
}
