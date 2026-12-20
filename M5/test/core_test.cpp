#include <assert.h>

#include "bridge_config.h"
#include "bridge_core.h"
#include "control.h"
#include "display_state.h"
int main() {
  assert(productionBaud("BAUD 115200") == 115200);
  assert(productionBaud("BAUD 1000000") == 1000000);
  assert(productionBaud("BAUD") == 0);
  assert(productionBaud("BAUD 2000000") == 0);
  assert(productionBaud("BAUD 1000000 ") == 0);
  {
    Recorder telemetry;
    uint8_t memory[1];
    telemetry.init(memory, sizeof(memory));
    telemetry.fifoOverruns = 2;
    telemetry.bufferFull = 3;
    telemetry.frameErrors = 4;
    telemetry.parityErrors = 5;
    telemetry.bridgeOverflows = 6;
    telemetry.socketErrors = 7;
    telemetry.eventQueueFull = 8;
    Control status;
    const uint32_t baud = 1000000;
    status.uartBaud = &baud;
    status.info(telemetry, "boot");
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"fifo_overruns\":2"));
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"rx_buffer_full\":3"));
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"frame_errors\":4"));
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"parity_errors\":5"));
    assert(strstr(reinterpret_cast<char*>(status.output),
                  "\"bridge_overflows\":6"));
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"socket_errors\":7"));
    assert(strstr(reinterpret_cast<char*>(status.output), "\"event_queue_full\":8"));
    assert(
        strstr(reinterpret_cast<char*>(status.output), "\"uart_baud\":1000000"));
    assert(telemetry.start());
    assert(!telemetry.bridgeOverflows && !telemetry.socketErrors);
    assert(!telemetry.eventQueueFull);
    assert(!telemetry.fifoOverruns && !telemetry.bufferFull &&
           !telemetry.frameErrors && !telemetry.parityErrors);
  }
  ByteQueue<7> q;
  for (int i = 0; i < 7; ++i) assert(q.push(i));
  assert(!q.push(8));
  q.consume(5);
  for (int i = 7; i < 12; ++i) assert(q.push(i));
  for (int i = 5; i < 12; ++i) {
    assert(*q.data() == i);
    q.consume(1);
  }
  assert(q.size() == 0);
  q.push(99);
  q.clear();
  assert(q.size() == 0);
  const char* token =
      "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
  AuthLine a;
  const char* prefix = "HUIYA1 ";
  for (const char* p = prefix; *p; ++p) assert(a.feed(*p, token) == 0);
  for (const char* p = token; *p; ++p) assert(a.feed(*p, token) == 0);
  assert(a.feed('\n', token) == 1);
  a.clear();
  assert(a.feed('\n', token) == -1);
  a.clear();
  for (int i = 0; i < 71; ++i) assert(a.feed('x', token) == 0);
  assert(a.feed('x', token) == -1);
  a.clear();
  for (const char* p = prefix; *p; ++p) a.feed(*p, token);
  for (int i = 0; i < 64; ++i) a.feed('0', token);
  assert(a.feed('\n', token) == -1);
  Recorder r;
  uint8_t storage[7], result[7];
  r.init(storage, 7);
  uint8_t input[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9};
  r.append(input, 10, 123);
  assert(r.total == 10 && r.retained() == 7 && r.overwritten == 3);
  assert(!r.read(1, 0, 7, result));
  r.recording = false;
  assert(r.read(1, 0, 7, result));
  for (int i = 0; i < 7; ++i) assert(result[i] == i + 3);
  assert(!r.read(1, 6, 2, result));
  assert(!r.read(2, 0, 1, result));
  r.append(input, 2, 234);
  assert(r.skipped == 2 && r.total == 10);
  assert(captureCrc32(reinterpret_cast<const uint8_t*>("123456789"), 9) ==
         0xcbf43926);
  Control c;
  const char* read = "READ 1 0 7\n";
  for (const char* p = read; *p; ++p) c.feed(*p, r, "boot");
  assert(c.pending());
  assert(memcmp(c.output + c.length - 7, result, 7) == 0);
  c.clear();
  const char* bad = "READ 1 0 18446744073709551616\n";
  for (const char* p = bad; *p; ++p) c.feed(*p, r, "boot");
  assert(strstr(reinterpret_cast<char*>(c.output), "invalid_read"));
  assert(r.start() && r.generation == 2 && r.retained() == 0 && r.total == 0);
  r.append(input, 3, 345);
  r.recording = false;
  const uint64_t generation = r.generation;
  c.clear();
  const uint8_t nulCommand[] = {'S', 'T', 'A', 'R', 'T', 0,
                                'j', 'u', 'n', 'k', '\n'};
  for (uint8_t byte : nulCommand) c.feed(byte, r, "boot");
  assert(strstr(reinterpret_cast<char*>(c.output), "invalid_character"));
  assert(r.generation == generation && r.retained() == 3 && !r.recording);
  c.clear();
  for (unsigned i = 0; i < 100; ++i) c.feed('x', r, "boot");
  const char* tail = "START\n";
  for (const char* p = tail; *p; ++p) c.feed(*p, r, "boot");
  assert(strstr(reinterpret_cast<char*>(c.output), "line_too_long"));
  assert(r.generation == generation && r.retained() == 3 && !r.recording);
  c.clear();
  c.feed(0xff, r, "boot");
  for (const char* p = tail; *p; ++p) c.feed(*p, r, "boot");
  assert(r.generation == generation && r.retained() == 3 && !r.recording);
  c.clear();
  const char* info = "INFO\n";
  for (const char* p = info; *p; ++p) c.feed(*p, r, "boot");
  assert(strstr(reinterpret_cast<char*>(c.output), "generation"));
  Recorder unavailable;
  unavailable.init(nullptr, 7);
  assert(!unavailable.available() && !unavailable.recording &&
         !unavailable.start());
  {
    assert(displayState(false, false, 0) == kDisplayWifiWaiting);
    assert(displayState(false, true, 0) == kDisplayWifiWaiting);
    assert(displayState(true, false, 0) == kDisplayWaitingForPc);
    assert(displayState(true, false, kDisplayTransferWindowMs) ==
           kDisplayWaitingForPc);
    assert(displayState(true, true, 0) == kDisplayTransferring);
    assert(displayState(true, true, kDisplayTransferWindowMs - 1) ==
           kDisplayTransferring);
    assert(displayState(true, true, kDisplayTransferWindowMs) ==
           kDisplayPcConnected);
    assert(displayState(true, true, 0xffffffffu) == kDisplayPcConnected);
    assert(displayBatteryBucket(-1) == kDisplayBatteryUnknown);
    assert(displayBatteryBucket(-50) == kDisplayBatteryUnknown);
    assert(displayBatteryBucket(0) == 0 && displayBatteryBucket(4) == 0);
    assert(displayBatteryBucket(5) == 5 && displayBatteryBucket(79) == 75);
    assert(displayBatteryBucket(100) == 100 &&
           displayBatteryBucket(250) == 100);
    char label[10];
    displayBatteryPct(kDisplayBatteryUnknown, label, sizeof(label));
    assert(strcmp(label, "---") == 0);
    displayBatteryPct(0, label, sizeof(label));
    assert(strcmp(label, "0%") == 0);
    displayBatteryPct(5, label, sizeof(label));
    assert(strcmp(label, "5%") == 0);
    displayBatteryPct(75, label, sizeof(label));
    assert(strcmp(label, "75%") == 0);
    displayBatteryPct(100, label, sizeof(label));
    assert(strcmp(label, "100%") == 0);
    char tiny[4];
    displayBatteryPct(75, tiny, sizeof(tiny));
    assert(strcmp(tiny, "75%") == 0);
    displayBatteryPct(75, tiny, 0);
    assert(strcmp(tiny, "75%") == 0);
    assert(!displayFaulted(0, 0) && !displayFaulted(2, 2) &&
           !displayFaulted(2, 5));
    assert(displayFaulted(1, 0) && displayFaulted(0xffffffffu, 0xfffffffeu));
    assert(displayMark(true, true) == kDisplayMarkRec);
    assert(displayMark(true, false) == kDisplayMarkNone);
    assert(displayMark(false, true) == kDisplayMarkNoRecorder);
    assert(displayMark(false, false) == kDisplayMarkNoRecorder);
    assert(strcmp(displayStateLabel(kDisplayWifiWaiting), "WiFi waiting") ==
           0);
    assert(strcmp(displayStateLabel(kDisplayWaitingForPc), "Waiting for PC") ==
           0);
    assert(strcmp(displayStateLabel(kDisplayPcConnected), "PC connected") ==
           0);
    assert(strcmp(displayStateLabel(kDisplayTransferring), "Transferring") ==
           0);
    assert(strlen(displayStateLabel(kDisplayWifiWaiting)) <= 15);
    assert(strlen(displayStateLabel(kDisplayWaitingForPc)) <= 15);
    assert(strlen(displayStateLabel(kDisplayPcConnected)) <= 15);
    assert(strlen(displayStateLabel(kDisplayTransferring)) <= 15);
    assert(strcmp(displayMarkLabel(kDisplayMarkRec), "REC") == 0);
    assert(strcmp(displayMarkLabel(kDisplayMarkNone), "STOP") == 0);
    assert(strcmp(displayMarkLabel(kDisplayMarkNoRecorder), "No recorder") ==
           0);
    assert(strlen(displayMarkLabel(kDisplayMarkNoRecorder)) <= 12);
  }
  {
    // pure animation frame selection and gating.
    assert(displayAnimationDue(0, 0, 125) == false);
    assert(displayAnimationDue(124, 0, 125) == false);
    assert(displayAnimationDue(125, 0, 125) == true);
    assert(displayAnimationDue(0, 0xffffff80u, 125) == true);  // Wrap.
    assert(displayAnimationDue(10, 0xfffffff0u, 125) == false);
    assert(displayFrame(0, 125, 8) == 0);
    assert(displayFrame(124, 125, 8) == 0);
    assert(displayFrame(125, 125, 8) == 1);
    assert(displayFrame(999, 125, 8) == 7);
    assert(displayFrame(1000, 125, 8) == 0);
    assert(displayFrame(0xffffffffu, 125, 8) ==
           static_cast<uint8_t>((0xffffffffu / 125) % 8));
    assert(displayFrame(1000, 125, 0) == 0);
    assert(displayBlinkOn(0, 500) && displayBlinkOn(499, 500) &&
           !displayBlinkOn(500, 500) && !displayBlinkOn(999, 500) &&
           displayBlinkOn(1000, 500));
    assert(displayBreathStep(0, kDisplayBreathMs, 4) == 0);
    assert(displayBreathStep(600, kDisplayBreathMs, 4) == 2);
    assert(displayBreathStep(1199, kDisplayBreathMs, 4) == 3);
    assert(displayBreathStep(1200, kDisplayBreathMs, 4) == 4);
    assert(displayBreathStep(1201, kDisplayBreathMs, 4) == 3);
    assert(displayBreathStep(2399, kDisplayBreathMs, 4) == 0);
    assert(displayBreathStep(2400, kDisplayBreathMs, 4) == 0);
    for (uint32_t t = 0; t < kDisplayBreathMs / 2; t += 600) {
      assert(displayBreathStep(t, kDisplayBreathMs, 4) <=
             displayBreathStep(t + 600, kDisplayBreathMs, 4));
    }
    for (uint32_t t = kDisplayBreathMs / 2; t < kDisplayBreathMs; t += 600) {
      assert(displayBreathStep(t, kDisplayBreathMs, 4) >=
             displayBreathStep(t + 600, kDisplayBreathMs, 4));
    }
    assert(displayBreathStep(0, 1, 4) == 0);  // Degenerate period.
    assert(displayWifiArcs(0, kDisplayWifiWaiting) == 1);
    assert(displayWifiArcs(kDisplayWifiArcMs, kDisplayWifiWaiting) == 2);
    assert(displayWifiArcs(2 * kDisplayWifiArcMs, kDisplayWifiWaiting) == 3);
    assert(displayWifiArcs(3 * kDisplayWifiArcMs, kDisplayWifiWaiting) == 3);
    assert(displayWifiArcs(0, kDisplayWaitingForPc) == 3);
    assert(displayWifiArcs(0, kDisplayPcConnected) == 3);
    assert(displayWifiArcs(0, kDisplayTransferring) == 3);
    for (uint32_t t = 0; t < 4 * kDisplayWifiArcMs; t += 60)
      assert(displayWifiArcs(t, kDisplayWifiWaiting) >= 1 &&
             displayWifiArcs(t, kDisplayWifiWaiting) <= 3);
    assert(displayLinkPhase(0, kDisplayWifiWaiting, false, false) ==
           kDisplayLinkNone);
    assert(displayLinkPhase(0, kDisplayPcConnected, false, true) ==
           kDisplayLinkNone);
    assert(displayLinkPhase(0, kDisplayTransferring, true, false) ==
           kDisplayLinkAuth);
    assert(displayLinkPhase(0, kDisplayTransferring, true, true) ==
           kDisplayLinkCold);
    assert(displayLinkPhase(1200, kDisplayPcConnected, true, true) == 4);
    assert(displayLinkPhase(0, kDisplayPcConnected, true, true) == 0);
    assert(displayLinkPhase(600, kDisplayPcConnected, true, true) ==
           displayBreathStep(600, kDisplayBreathMs, kDisplayLinkBreathMax));
    assert(displayArrowFrame(0, kDisplayTransferring) == 0);
    assert(displayArrowFrame(125, kDisplayTransferring) == 1);
    assert(displayArrowFrame(875, kDisplayTransferring) == 7);
    assert(displayArrowFrame(1000, kDisplayTransferring) == 0);
    assert(displayArrowFrame(0, kDisplayWifiWaiting) == -1);
    assert(displayArrowFrame(0, kDisplayWaitingForPc) == -1);
    assert(displayArrowFrame(0, kDisplayPcConnected) == -1);
    assert(displayArrowSweep(0) == 0 && displayArrowSweep(5) == 1);
    assert(displayRecBlinkOn(0, kDisplayMarkRec));
    assert(!displayRecBlinkOn(500, kDisplayMarkRec));
    assert(displayRecBlinkOn(1000, kDisplayMarkRec));
    assert(!displayRecBlinkOn(0, kDisplayMarkNone));
    assert(!displayRecBlinkOn(0, kDisplayMarkNoRecorder));
    assert(displayBatteryBlinkOn(0, 15));
    assert(!displayBatteryBlinkOn(500, 15));
    assert(!displayBatteryBlinkOn(0, 20));
    assert(!displayBatteryBlinkOn(0, kDisplayBatteryUnknown));
  }
  {
    // the alive mark moves only while transferring, never
    // faster than 4 steps per second, and survives the millis() wrap.
    assert(kDisplayAliveStepMs >= 250u);
    assert(kDisplayAliveIdleStepMs >= kDisplayAliveStepMs);
    assert(displayAlivePeriodMs(true) == kDisplayAliveStepMs);
    assert(displayAlivePeriodMs(false) == kDisplayAliveIdleStepMs);
    assert(displayAliveNextFrame(0) == 1 && displayAliveNextFrame(1) == 0);
    for (unsigned frame = 0; frame < 256; ++frame)
      assert(displayAliveNextFrame(static_cast<uint8_t>(frame)) <
             kDisplayAliveFrames);
    assert(displayAliveFrame(kDisplayTransferring, 1) == 1);
    assert(displayAliveFrame(kDisplayTransferring, 0) == 0);
    assert(displayAliveFrame(kDisplayWifiWaiting, 1) == -1);
    assert(displayAliveFrame(kDisplayWaitingForPc, 1) == -1);
    assert(displayAliveFrame(kDisplayPcConnected, 1) == -1);
    // Wrap: a lastAt just before now = 0 is one period ago, not "long ago".
    assert(displayAliveStepDue(0u, 0u - kDisplayAliveStepMs,
                               kDisplayTransferring, true));
    assert(!displayAliveStepDue(0u, 0u - kDisplayAliveStepMs + 1u,
                                kDisplayTransferring, true));
    assert(displayAliveStepDue(0u, 0u - kDisplayAliveIdleStepMs,
                               kDisplayTransferring, false));
    assert(!displayAliveStepDue(0u, 0u - kDisplayAliveIdleStepMs + 1u,
                                kDisplayTransferring, false));
    assert(!displayAliveStepDue(0u, 0u - 100000u, kDisplayPcConnected, true));
    assert(!displayAliveStepDue(0u, 0u - 100000u, kDisplayWaitingForPc, false));
    // Drive the gate like animateNormal(): one call per simulated
    // millisecond, lastAt = the time of the previous step. Returns the step
    // count and leaves the busiest clock second in *busiest. pattern < 0
    // never flows, 0 always flows, otherwise flowing toggles every
    // pattern ms.
    const auto simulate = [](uint32_t startMs, uint32_t durationMs,
                             DisplayState state, int pattern,
                             uint32_t* busiest) {
      uint32_t lastAt = startMs, steps = 0, inSecond = 0;
      for (uint32_t t = 0; t < durationMs; ++t) {
        const uint32_t now = startMs + t;  // Wraps like millis().
        bool flowing = true;
        if (pattern < 0)
          flowing = false;
        else if (pattern > 0)
          flowing = ((now / static_cast<uint32_t>(pattern)) & 1u) != 0;
        if (displayAliveStepDue(now, lastAt, state, flowing)) {
          assert(now - lastAt >= kDisplayAliveStepMs);  // The rate floor.
          lastAt = now;
          ++steps;
          ++inSecond;
        }
        if (t % 1000u == 999u) {
          if (inSecond > *busiest) *busiest = inSecond;
          inSecond = 0;
        }
      }
      return steps;
    };
    uint32_t busiest = 0;
    // Continuous flow: one step per kDisplayAliveStepMs, 4 in any second.
    assert(simulate(0, 60000, kDisplayTransferring, 0, &busiest) ==
           60000u / kDisplayAliveStepMs - 1);
    assert(busiest == 4u);
    // Paused inside the transfer window: one step per idle period.
    busiest = 0;
    assert(simulate(0, 60000, kDisplayTransferring, -1, &busiest) ==
           60000u / kDisplayAliveIdleStepMs - 1);
    assert(busiest == 1u);
    // The same across the millis() wrap.
    busiest = 0;
    assert(simulate(0xfffff000u, 8192, kDisplayTransferring, 0, &busiest) ==
           8192u / kDisplayAliveStepMs);
    assert(busiest <= 4u);
    // Bursty links, toggling down to every millisecond, stay under the cap.
    for (int pattern = 1; pattern <= 3000; pattern += 7) {
      busiest = 0;
      const uint32_t steps =
          simulate(0, 6000, kDisplayTransferring, pattern, &busiest);
      assert(busiest <= 4u);
      assert(steps <= 6000u / kDisplayAliveStepMs);
    }
    // Any other state: never a step, whatever the link does.
    busiest = 0;
    assert(simulate(0, 60000, kDisplayWifiWaiting, 0, &busiest) == 0);
    assert(simulate(0, 60000, kDisplayWaitingForPc, 0, &busiest) == 0);
    assert(simulate(0, 60000, kDisplayPcConnected, 0, &busiest) == 0);
    assert(busiest == 0u);
  }
  {
    // Power-button hold phases (power off).
    assert(kPowerHoldPromptMs < kPowerHoldOffMs);
    assert(powerHoldPhase(0) == kPowerHoldNone);
    assert(powerHoldPhase(kPowerHoldPromptMs - 1) == kPowerHoldNone);
    assert(powerHoldPhase(kPowerHoldPromptMs) == kPowerHoldPrompt);
    assert(powerHoldPhase(kPowerHoldOffMs - 1) == kPowerHoldPrompt);
    assert(powerHoldPhase(kPowerHoldOffMs) == kPowerHoldOff);
    assert(powerHoldPhase(60000) == kPowerHoldOff);
    assert(powerHoldPhase(0xffffffffu) == kPowerHoldOff);
  }
  {
    // Colours and battery icon geometry.
    assert(displayRgb565(255, 255, 255) == 0xffff);
    assert(displayRgb565(0, 0, 0) == 0x0000);
    assert(displayRgb565(255, 0, 0) == 0xf800);
    assert(displayRgb565(0, 255, 0) == 0x07e0);
    assert(displayRgb565(0, 0, 255) == 0x001f);
    assert(displayBandColor(kDisplayWifiWaiting) == kDisplayColorAmber);
    assert(displayBandColor(kDisplayWaitingForPc) == kDisplayColorAmber);
    assert(displayBandColor(kDisplayPcConnected) == kDisplayColorGreen);
    assert(displayBandColor(kDisplayTransferring) == kDisplayColorCyan);
    assert(kDisplayColorAmber != kDisplayColorGreen);
    assert(kDisplayColorGreen != kDisplayColorCyan);
    assert(kDisplayColorCyan != kDisplayColorAmber);
    assert(kDisplayColorRed != kDisplayColorAmber);
    assert(displayBatteryColor(kDisplayBatteryUnknown) == kDisplayColorGray);
    assert(displayBatteryColor(0) == kDisplayColorRed);
    assert(displayBatteryColor(15) == kDisplayColorRed);
    assert(displayBatteryColor(20) == kDisplayColorAmber);
    assert(displayBatteryColor(40) == kDisplayColorAmber);
    assert(displayBatteryColor(45) == kDisplayColorGreen);
    assert(displayBatteryColor(100) == kDisplayColorGreen);
    assert(displayBatteryFillWidth(0, 22) == 0);
    assert(displayBatteryFillWidth(-1, 22) == 0);
    assert(displayBatteryFillWidth(5, 22) == 1);
    assert(displayBatteryFillWidth(50, 22) == 11);
    assert(displayBatteryFillWidth(75, 22) == 17);
    assert(displayBatteryFillWidth(100, 22) == 22);
    assert(displayBatteryFillWidth(250, 22) == 22);
    const uint16_t a = 0x1234, b = 0xedba;
    assert(displayMix565(a, b, 0, 4) == a);
    assert(displayMix565(a, b, 4, 4) == b);
    assert(displayMix565(a, b, 3, 0) == a);  // degenerate denominator
    assert(displayMix565(0x0000, 0xffff, 2, 4) == 0x7bef);
    assert(displayMix565(0x0000, kDisplayColorRed, 1, 4) != 0x0000);
  }
}
