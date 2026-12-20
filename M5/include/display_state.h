#pragma once
#include <stdint.h>

// Operator display decision, kept free of Arduino/M5 types so
// test/core_test.cpp can cover it on the host. main.cpp maps the live bridge
// state onto these plain inputs; kDisplayTransferWindowMs defines how recent
// UART traffic must be to count as transferring.
enum DisplayState {
  kDisplayWifiWaiting,   // Station mode has not joined Wi-Fi yet.
  kDisplayWaitingForPc,  // Wi-Fi up (or AP running), no authenticated PC.
  kDisplayPcConnected,   // Authenticated PC, no UART traffic for a second.
  kDisplayTransferring   // Authenticated PC, UART traffic in the last second.
};
enum DisplayMark {
  kDisplayMarkNone,       // Recorder available but capture frozen.
  kDisplayMarkRec,        // Recorder is capturing.
  kDisplayMarkNoRecorder  // PSRAM capture buffer was never allocated.
};
constexpr uint32_t kDisplayTransferWindowMs = 1000;
constexpr uint32_t kDisplayDetailTimeoutMs = 30000;
constexpr uint32_t kDisplayRedrawMinMs = 1000;

// --- Power-button hold (power off) ----------------------------------------
// The M5 power button (BtnPWR, GPIO35) doubles as the operator power-off
// switch. main.cpp samples the debounced hold duration and maps it through
// this pure phase decision, so the thresholds stay host-testable. Drawing
// the prompt is one explicit operator action, exactly like the BtnB mode
// switch; nothing here touches the robot UART.
constexpr uint32_t kPowerHoldPromptMs = 1000;  // Show the cancel prompt.
constexpr uint32_t kPowerHoldOffMs = 2000;     // Cut power.
enum PowerHoldPhase {
  kPowerHoldNone,    // Below the prompt threshold; nothing is shown.
  kPowerHoldPrompt,  // Prompt visible; releasing the button cancels.
  kPowerHoldOff      // Hold complete; power off without waiting further.
};
inline PowerHoldPhase powerHoldPhase(uint32_t heldMs) {
  if (heldMs >= kPowerHoldOffMs) return kPowerHoldOff;
  if (heldMs >= kPowerHoldPromptMs) return kPowerHoldPrompt;
  return kPowerHoldNone;
}

// --- Icon animation and colours -----------------------------
// Pure frame selection for the animated icons on the operator screen.
// main.cpp only moves pixels while the UART link is quiet (no UART bytes
// for kDisplayQuietMs, nothing queued to the PC and no pending PC request,
// the same rule as the detail screen) and at most one frame per
// kDisplayAnimationFrameMs; during traffic the icons freeze except the alive
// mark and a 1 Hz REC-dot heartbeat (see animateNormal in
// main.cpp).
constexpr uint32_t kDisplayQuietMs = 100;
constexpr uint32_t kDisplayAnimationFrameMs = 125;  // 8 fps while quiet.
constexpr uint32_t kDisplayBlinkMs = 500;           // REC dot / low battery.
constexpr uint32_t kDisplayBreathMs = 2400;         // PC-link breathing.
constexpr uint32_t kDisplayWifiArcMs = 260;         // One more Wi-Fi arc.
// PC-link icon phases: negative values are static, 0..kDisplayLinkBreathMax
// are breathing brightness steps of the authenticated link.
enum DisplayLinkPhase {
  kDisplayLinkNone = -3,  // No PC socket at all.
  kDisplayLinkAuth = -2,  // PC connected, authentication pending.
  kDisplayLinkCold = -1   // Authenticated and transferring (steady colour).
};
constexpr uint8_t kDisplayLinkBreathMax = 4;
// The battery is read at most this often; its level only moves the screen
// when it crosses a 5 % step, so slow drift never forces a redraw.
constexpr uint32_t kDisplayBatteryPollMs = 2000;
constexpr int kDisplayBatteryUnknown = -1;
inline int displayBatteryBucket(int levelPercent) {
  if (levelPercent < 0) return kDisplayBatteryUnknown;
  if (levelPercent > 100) levelPercent = 100;
  return levelPercent - levelPercent % 5;
}
// Writes "75%" or "---" (unknown) into out; n is the buffer size.
inline void displayBatteryPct(int bucket, char* out, unsigned n) {
  if (n == 0) return;
  const char* digits = "0123456789";
  char text[6] = "---";
  if (bucket >= 0) {
    const int level = bucket > 100 ? 100 : bucket;
    char* p = text;
    if (level >= 100) *p++ = '1';
    if (level >= 10) *p++ = digits[(level / 10) % 10];
    *p++ = digits[level % 10];
    *p++ = '%';
    *p = 0;
  }
  unsigned i = 0;
  for (; text[i] && i + 1 < n; ++i) out[i] = text[i];
  out[i] = 0;
}
inline DisplayState displayState(bool wifiUp, bool authenticated,
                                 uint32_t msSinceUart) {
  if (!wifiUp) return kDisplayWifiWaiting;
  if (!authenticated) return kDisplayWaitingForPc;
  if (msSinceUart < kDisplayTransferWindowMs) return kDisplayTransferring;
  return kDisplayPcConnected;
}
// The fault line counts bridge faults since boot or since the last accepted
// PC connection, so a problem stays visible until a new PC connects.
inline bool displayFaulted(uint32_t faults, uint32_t faultsBase) {
  return faults > faultsBase;
}
inline DisplayMark displayMark(bool recorderAvailable, bool recording) {
  if (!recorderAvailable) return kDisplayMarkNoRecorder;
  return recording ? kDisplayMarkRec : kDisplayMarkNone;
}
inline const char* displayStateLabel(DisplayState state) {
  switch (state) {
    case kDisplayWifiWaiting: return "WiFi waiting";
    case kDisplayWaitingForPc: return "Waiting for PC";
    case kDisplayPcConnected: return "PC connected";
    case kDisplayTransferring: return "Transferring";
  }
  return "Transferring";
}
inline const char* displayMarkLabel(DisplayMark mark) {
  switch (mark) {
    case kDisplayMarkRec: return "REC";
    case kDisplayMarkNoRecorder: return "No recorder";
    case kDisplayMarkNone: return "STOP";
  }
  return "STOP";
}
// --- Animation frame selection (pure; drawing stays in main.cpp) ---------
// millis()-based frame index; uint32 arithmetic wraps safely.
inline bool displayAnimationDue(uint32_t now, uint32_t lastAt,
                                uint32_t periodMs) {
  return now - lastAt >= periodMs;
}
inline uint8_t displayFrame(uint32_t now, uint32_t frameMs, uint8_t count) {
  if (count == 0) return 0;
  return static_cast<uint8_t>((now / frameMs) % count);
}
inline bool displayBlinkOn(uint32_t now, uint32_t periodMs) {
  return (now / periodMs) % 2 == 0;
}
// Triangle wave 0..steps over periodMs: rises for the first half, falls for
// the second, used for the breathing PC-link brightness.
inline uint8_t displayBreathStep(uint32_t now, uint32_t periodMs,
                                 uint8_t steps) {
  const uint32_t half = periodMs / 2;
  if (half == 0) return 0;
  const uint32_t t = now % periodMs;
  const uint32_t pos = t < half ? t : periodMs - t;
  return static_cast<uint8_t>((pos * steps) / half);
}
// Wi-Fi arcs: 1..3 arcs sweep upward while joining, full and steady after.
inline uint8_t displayWifiArcs(uint32_t now, DisplayState state) {
  if (state != kDisplayWifiWaiting) return 3;
  const uint8_t frame = displayFrame(now, kDisplayWifiArcMs, 4);
  return frame < 3 ? static_cast<uint8_t>(frame + 1) : 3;
}
// PC-link icon: static phases while idle/authenticating/transferring,
// otherwise breathing brightness steps.
inline int8_t displayLinkPhase(uint32_t now, DisplayState state, bool occupied,
                               bool authenticated) {
  if (!occupied) return kDisplayLinkNone;
  if (!authenticated) return kDisplayLinkAuth;
  if (state == kDisplayTransferring) return kDisplayLinkCold;
  return static_cast<int8_t>(
      displayBreathStep(now, kDisplayBreathMs, kDisplayLinkBreathMax));
}
// Transfer arrows: 8-frame cycle, -1 means "not transferring, box cleared".
inline int8_t displayArrowFrame(uint32_t now, DisplayState state) {
  if (state != kDisplayTransferring) return -1;
  return static_cast<int8_t>(displayFrame(now, kDisplayAnimationFrameMs, 8));
}
// Position 0..3 of the travelling dash within one arrow-sweep half-cycle.
inline uint8_t displayArrowSweep(uint8_t frame) { return frame & 3; }
inline bool displayRecBlinkOn(uint32_t now, DisplayMark mark) {
  return mark == kDisplayMarkRec && displayBlinkOn(now, kDisplayBlinkMs);
}
// A battery at or below 15 % blinks its fill while the link is quiet.
inline bool displayBatteryBlinkOn(uint32_t now, int bucket) {
  return bucket >= 0 && bucket <= 15 && displayBlinkOn(now, kDisplayBlinkMs);
}
// --- Alive mark -----------------------------------------------
// A small blinking mark, the one element that keeps moving while UART
// traffic flows, so a long read still looks alive and a frozen loop() looks
// frozen: it is stepped from loop() (animateNormal in main.cpp), never from
// a timer or another task, and shows only while the screen says
// Transferring, with or without the recorder. The frame is a counter
// (displayAliveNextFrame) advanced only when displayAliveStepDue says so,
// never closer than kDisplayAliveStepMs: 4 steps per second while relay
// bytes flow, once per second in a pause inside the transfer window.
constexpr uint32_t kDisplayAliveStepMs = 250;      // 4 steps/s while flowing.
constexpr uint32_t kDisplayAliveIdleStepMs = 1000;  // 1 step/s in a pause.
constexpr uint8_t kDisplayAliveFrames = 2;          // Lit disc, dim ghost.
// Step period for the link condition. The flowing period is the floor, so
// the mark never exceeds 4 steps per second however the link toggles.
inline uint32_t displayAlivePeriodMs(bool flowing) {
  return flowing ? kDisplayAliveStepMs : kDisplayAliveIdleStepMs;
}
// Whether the alive mark should advance now. state is what the screen shows
// (main.cpp passes drawnState, so the mark never moves before the redraw
// that brings it on screen), lastAt is when it last appeared or changed, and
// flowing means relay bytes moved within the quiet rule.
inline bool displayAliveStepDue(uint32_t now, uint32_t lastAt,
                                DisplayState state, bool flowing) {
  if (state != kDisplayTransferring) return false;
  return displayAnimationDue(now, lastAt, displayAlivePeriodMs(flowing));
}
// Frame after frame, wrapping at kDisplayAliveFrames.
inline uint8_t displayAliveNextFrame(uint8_t frame) {
  return static_cast<uint8_t>((frame + 1u) % kDisplayAliveFrames);
}
// Frame to put on screen for a state: -1 clears the box unless transferring.
inline int8_t displayAliveFrame(DisplayState state, uint8_t frame) {
  return state == kDisplayTransferring ? static_cast<int8_t>(frame) : -1;
}
// --- Colours (RGB565, plain integers so tests can compare them) ----------
constexpr uint16_t displayRgb565(unsigned r, unsigned g, unsigned b) {
  return static_cast<uint16_t>(((r & 0xF8u) << 8) | ((g & 0xFCu) << 3) |
                               (b >> 3));
}
constexpr uint16_t kDisplayColorAmber = displayRgb565(255, 170, 0);
constexpr uint16_t kDisplayColorGreen = displayRgb565(40, 214, 100);
constexpr uint16_t kDisplayColorCyan = displayRgb565(0, 196, 235);
constexpr uint16_t kDisplayColorRed = displayRgb565(255, 61, 47);
constexpr uint16_t kDisplayColorFaultBg = displayRgb565(66, 12, 8);
constexpr uint16_t kDisplayColorGray = displayRgb565(130, 136, 150);
constexpr uint16_t kDisplayColorDim = displayRgb565(60, 64, 76);
constexpr uint16_t kDisplayColorRule = displayRgb565(36, 40, 52);
// State accent: amber while waiting, green when connected, cyan while
// transferring; the fault card is red independently of the state.
inline uint16_t displayBandColor(DisplayState state) {
  switch (state) {
    case kDisplayPcConnected: return kDisplayColorGreen;
    case kDisplayTransferring: return kDisplayColorCyan;
    case kDisplayWifiWaiting:
    case kDisplayWaitingForPc: return kDisplayColorAmber;
  }
  return kDisplayColorAmber;
}
// Battery fill colour by 5 % bucket; gray while unknown.
inline uint16_t displayBatteryColor(int bucket) {
  if (bucket < 0) return kDisplayColorGray;
  if (bucket <= 15) return kDisplayColorRed;
  if (bucket <= 40) return kDisplayColorAmber;
  return kDisplayColorGreen;
}
// Filled width of the battery icon for a bucket, rounded, clamped to the
// icon's inner width.
inline int displayBatteryFillWidth(int bucket, int maxWidth) {
  if (bucket <= 0) return 0;
  if (bucket > 100) bucket = 100;
  return (bucket * maxWidth + 50) / 100;
}
// Component-wise RGB565 mix: 0 returns a, den returns b.
inline uint16_t displayMix565(uint16_t a, uint16_t b, uint8_t num,
                              uint8_t den) {
  if (den == 0) return a;
  const uint32_t ar = (a >> 11) & 0x1f, ag = (a >> 5) & 0x3f, ab = a & 0x1f;
  const uint32_t br = (b >> 11) & 0x1f, bg = (b >> 5) & 0x3f, bb = b & 0x1f;
  const uint32_t r = ar + (br - ar) * num / den;
  const uint32_t g = ag + (bg - ag) * num / den;
  const uint32_t bl = ab + (bb - ab) * num / den;
  return static_cast<uint16_t>((r << 11) | (g << 5) | bl);
}
