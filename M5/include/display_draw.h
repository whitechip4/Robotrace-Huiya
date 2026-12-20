#pragma once
#include <M5Unified.h>

#include "display_state.h"

// Operator-screen icon and card drawing. Everything is drawn
// directly on M5.Display with primitives; no sprites, no image or font
// files. Each animated element owns a small fixed bounding box and every
// refresh clears and redraws only that box, so one animation step moves a
// few hundred pixels (well under 1 ms at the panel's 40 MHz SPI).
namespace ui {

// Header icon positions (240x135 landscape).
constexpr int kWifiCx = 156;  // Wi-Fi arcs centre (arcs open downward).
constexpr int kWifiCy = 23;
constexpr int kLinkX = 176;   // PC-link monitor top-left.
constexpr int kLinkY = 3;
constexpr int kBatX = 201;    // Battery icon top-left (incl. % text).
constexpr int kBatY = 3;

// Wi-Fi arcs drawn as short chains of small filled circles around the
// fixed icon centre; offsets are precomputed so drawing stays integer-only.
inline void drawWifiBeads(const int8_t* dx, const int8_t* dy, int count,
                          uint16_t color) {
  for (int i = 0; i < count; ++i)
    M5.Display.fillCircle(kWifiCx + dx[i], kWifiCy + dy[i], 1, color);
}
inline void drawWifiIcon(uint8_t arcs, uint16_t color) {
  M5.Display.fillRect(145, 8, 23, 19, TFT_BLACK);
  M5.Display.fillCircle(kWifiCx, kWifiCy, 2, color);
  if (arcs >= 1) {  // radius 5
    constexpr int8_t dx[] = {-4, 0, 4}, dy[] = {-4, -5, -4};
    drawWifiBeads(dx, dy, 3, color);
  }
  if (arcs >= 2) {  // radius 9
    constexpr int8_t dx[] = {-6, -3, 0, 3, 6}, dy[] = {-6, -8, -9, -8, -6};
    drawWifiBeads(dx, dy, 5, color);
  }
  if (arcs >= 3) {  // radius 13
    constexpr int8_t dx[] = {-9, -7, -5, -3, 0, 3, 5, 7, 9};
    constexpr int8_t dy[] = {-9, -11, -12, -13, -13, -13, -12, -11, -9};
    drawWifiBeads(dx, dy, 9, color);
  }
}
// PC-link monitor. phase comes from displayLinkPhase(): gray with no PC,
// amber outline while authenticating, breathing linkColor once connected,
// steady linkColor while transferring.
inline void drawLinkIcon(int8_t phase, uint16_t linkColor) {
  M5.Display.fillRect(kLinkX, kLinkY, 22, 20, TFT_BLACK);
  uint16_t outline = kDisplayColorGray;
  uint16_t inner = displayMix565(TFT_BLACK, kDisplayColorGray, 1, 4);
  if (phase >= 0) {
    outline = linkColor;
    inner = displayMix565(TFT_BLACK, linkColor,
                          static_cast<uint8_t>(phase), kDisplayLinkBreathMax);
  } else if (phase == kDisplayLinkAuth) {
    outline = kDisplayColorAmber;
    inner = displayMix565(TFT_BLACK, kDisplayColorAmber, 1, 4);
  }
  M5.Display.drawRect(kLinkX + 2, kLinkY + 1, 17, 12, outline);
  M5.Display.fillRect(kLinkX + 4, kLinkY + 3, 13, 8, inner);
  M5.Display.fillRect(kLinkX + 8, kLinkY + 13, 4, 3, kDisplayColorGray);
  M5.Display.fillRect(kLinkX + 4, kLinkY + 16, 13, 2, kDisplayColorGray);
}
// Battery outline with level fill and a tiny percentage underneath; a
// battery at or below 15 % hides its fill on the dark blink phase.
inline void drawBatteryIcon(int bucket, bool blinkOn) {
  M5.Display.fillRect(kBatX, kBatY, 36, 27, TFT_BLACK);
  const uint16_t level = displayBatteryColor(bucket);
  M5.Display.drawRect(kBatX + 2, kBatY + 1, 26, 14, level);
  M5.Display.fillRect(kBatX + 28, kBatY + 5, 2, 6, level);
  const int width = displayBatteryFillWidth(bucket, 22);
  if (width > 0 && !(bucket <= 15 && !blinkOn))
    M5.Display.fillRect(kBatX + 4, kBatY + 3, width, 10, level);
  char pct[6];
  displayBatteryPct(bucket, pct, sizeof(pct));
  M5.Display.setTextSize(1);
  M5.Display.setTextColor(level, TFT_BLACK);
  M5.Display.setCursor(kBatX + 3, kBatY + 17);
  M5.Display.print(pct);
}
// REC dot only (12x14 px box): allowed a 1 Hz heartbeat while traffic flows
// (the alive mark below is the other exception), so a long transfer still
// shows a live recorder.
inline void drawRecDot(DisplayMark mark, bool blinkOn) {
  M5.Display.fillRect(8, 110, 12, 14, TFT_BLACK);
  if (mark == kDisplayMarkRec)
    M5.Display.fillCircle(14, 117, 5,
                          blinkOn ? kDisplayColorRed
                                  : displayMix565(TFT_BLACK,
                                                  kDisplayColorRed, 1, 4));
  else if (mark == kDisplayMarkNone)
    M5.Display.drawCircle(14, 117, 4, kDisplayColorGray);
  else
    M5.Display.fillCircle(14, 117, 4, kDisplayColorDim);
}
inline void drawRecMark(DisplayMark mark, bool blinkOn) {
  drawRecDot(mark, blinkOn);
  M5.Display.fillRect(24, 110, 104, 14, TFT_BLACK);
  M5.Display.setTextSize(1.5);
  M5.Display.setTextColor(mark == kDisplayMarkRec ? kDisplayColorRed
                                                  : kDisplayColorGray,
                          TFT_BLACK);
  M5.Display.setCursor(24, 111);
  M5.Display.print(displayMarkLabel(mark));
}
// Transfer arrows: robot->PC on top, PC->robot below, each with a white
// dash travelling along its shaft. frame < 0 clears the box.
inline void drawArrows(int8_t frame, uint16_t color) {
  M5.Display.fillRect(168, 101, 58, 29, TFT_BLACK);
  if (frame < 0) return;
  const uint8_t sweep = displayArrowSweep(static_cast<uint8_t>(frame));
  M5.Display.fillRect(180, 107, 34, 4, color);
  M5.Display.fillTriangle(213, 102, 213, 114, 224, 108, color);
  M5.Display.fillRect(180, 121, 34, 4, color);
  M5.Display.fillTriangle(181, 116, 181, 128, 170, 122, color);
  M5.Display.fillRect(181 + sweep * 8, 108, 8, 2, TFT_WHITE);
  M5.Display.fillRect(181 + (3 - sweep) * 8, 122, 8, 2, TFT_WHITE);
}
// Alive mark: a 24x24 px box in the free gap between the
// recorder label box (ends at x=127) and the arrows box (starts at x=168).
// It moves while traffic flows, with or without the recorder: odd frames
// light a white disc, even frames leave a dim 4 px ghost of it, so the mark
// blinks with every step and a frozen loop() still shows where it stopped;
// frame < 0 clears the box. Stepped by animateNormal() from loop() at most
// 4 times per second (kDisplayAliveStepMs).
// Draw cost: one step clears the box (576 px) and fills one disc (377 px
// lit, 49 px ghost): 953 px at most, about 0.4 ms of pixel time at the
// panel's 40 MHz SPI.
constexpr int kAliveX = 136;  // Alive mark top-left (24x24 px box).
constexpr int kAliveY = 104;
inline void drawAliveMark(int8_t frame) {
  M5.Display.fillRect(kAliveX, kAliveY, 24, 24, TFT_BLACK);
  if (frame < 0) return;
  if (frame & 1)
    M5.Display.fillCircle(kAliveX + 12, kAliveY + 12, 11, TFT_WHITE);
  else
    M5.Display.fillCircle(kAliveX + 12, kAliveY + 12, 4,
                          displayMix565(TFT_BLACK, TFT_WHITE, 1, 4));
}
// Red fault card with warning triangle, fixed position under the state
// band; showNormal() erases the whole area when the fault clears.
inline void drawFaultCard() {
  M5.Display.fillRoundRect(6, 78, 228, 21, 6, kDisplayColorFaultBg);
  M5.Display.drawRoundRect(6, 78, 228, 21, 6, kDisplayColorRed);
  M5.Display.fillTriangle(14, 94, 26, 94, 20, 81, kDisplayColorRed);
  M5.Display.fillRect(19, 86, 2, 4, kDisplayColorFaultBg);
  M5.Display.fillRect(19, 92, 2, 2, kDisplayColorFaultBg);
  M5.Display.setTextSize(1.5);
  M5.Display.setTextColor(TFT_WHITE, kDisplayColorFaultBg);
  M5.Display.setCursor(32, 83);
  M5.Display.print("UART error");
}
// Small static crow silhouette next to the title: tail, body, head and an
// amber beak.
inline void drawCrow(int x, int y) {
  M5.Display.fillTriangle(x, y + 9, x + 5, y + 3, x + 6, y + 8,
                          kDisplayColorGray);
  M5.Display.fillCircle(x + 8, y + 6, 4, kDisplayColorGray);
  M5.Display.fillCircle(x + 13, y + 3, 2, kDisplayColorGray);
  M5.Display.fillTriangle(x + 15, y + 1, x + 19, y + 3, x + 15, y + 5,
                          kDisplayColorAmber);
  M5.Display.drawPixel(x + 14, y + 3, TFT_BLACK);
}
// Full-screen power-off prompt (power-button hold), drawn once when the
// hold crosses kPowerHoldPromptMs: a red-bordered card in the fault-card
// colours with the action and the cancel rule. main.cpp redraws the
// previous screen when the button is released before the off threshold.
inline void drawPowerPrompt() {
  M5.Display.fillScreen(TFT_BLACK);
  M5.Display.fillRoundRect(6, 34, 228, 58, 8, kDisplayColorFaultBg);
  M5.Display.drawRoundRect(6, 34, 228, 58, 8, kDisplayColorRed);
  M5.Display.setTextSize(2.5);
  M5.Display.setTextColor(TFT_WHITE, kDisplayColorFaultBg);
  M5.Display.setCursor((240 - 12 * 15) / 2, 42);
  M5.Display.print("Power off...");
  M5.Display.setTextSize(1.5);
  M5.Display.setTextColor(kDisplayColorGray, kDisplayColorFaultBg);
  M5.Display.setCursor((240 - 23 * 9) / 2, 70);
  M5.Display.print("release button to cancel");
}

}  // namespace ui
