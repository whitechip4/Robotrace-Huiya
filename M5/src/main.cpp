#include <Arduino.h>
#include <M5Unified.h>
#include <WiFi.h>
#include <driver/uart.h>
#include <errno.h>
#include <esp_heap_caps.h>
#include <esp_wifi.h>
#include <hal/uart_ll.h>
#include <lwip/sockets.h>

#include "bridge_config.h"
#include "bridge_core.h"
#include "control.h"
#include "display_draw.h"
#include "display_state.h"
#include "secrets.h"
#if defined(M5_DEBUG_BAUD_TEST) && M5_DEBUG_BAUD_TEST
#include "baud_test.h"
#endif

WiFiServer server(kTcpPort);
WiFiClient peer;
ByteQueue<kQueueCapacity> toPc;
AuthLine auth;
bool authenticated = false, listening = false, occupied = false;
uint32_t acceptedAt = 0, displayAt = 0, reconnectAt = 0;
uint64_t rxBytes = 0, txBytes = 0, discarded = 0;
uint32_t faults = 0, rejected = 0;
uint32_t pcStallAt = 0, uartStallAt = 0;
uint32_t lastUartActivity = 0;
uint32_t detailAt = 0;
// Power-button hold state (see powerHoldPhase in display_state.h): when the
// current press started and whether the cancel prompt owns the screen.
uint32_t powerPressedAt = 0;
bool powerPromptShown = false;
// faults already counted at boot or when the current PC was accepted; the
// normal screen shows a fault line only for growth above this baseline.
uint32_t faultsBase = 0;
bool detailView = false, screenStale = true, drawnFaulted = false;
// Battery level in 5 % steps (kDisplayBatteryUnknown before the first read),
// refreshed at most every kDisplayBatteryPollMs outside any UART work.
int batteryBucket = kDisplayBatteryUnknown, drawnBattery = -2;
int batteryMilliVolts = 0;
uint32_t batteryAt = 0;
DisplayState drawnState = kDisplayWifiWaiting;
DisplayMark drawnMark = kDisplayMarkNone;
// Operator-screen animation: the frame each icon box was last drawn at, set
// by showNormal() and compared by animateNormal() so one tick only redraws
// the boxes whose frame actually changed.
uint32_t lastAnimAt = 0, lastRecAnimAt = 0, lastAliveAt = 0;
int8_t drawnWifiArcs = -1, drawnLinkPhase = -9, drawnArrowFrame = -2;
bool drawnRecBlink = false, drawnBatteryBlink = false;
// Alive mark: the frame on screen while drawnState is
// transferring, kept across transfers; lastAliveAt is when it last appeared
// or changed on screen.
uint8_t aliveFrame = 0;
QueueHandle_t uartEvents = nullptr;
size_t staleRxToDiscard = 0;
Recorder recorder;
Control usbControl, tcpControl;
WiFiServer controlServer(3334);
WiFiClient controlPeer;
AuthLine controlAuth;
bool controlOccupied = false, controlAuthenticated = false;
uint32_t controlAccepted = 0, controlProgress = 0;
char bootId[17]{};
uint32_t currentBaud = kRobotBaud;

void resetRobot();
bool BaudCommand(Control& control, const char* command) {
  if (strcmp(command, "BAUD") != 0 && strncmp(command, "BAUD ", 5) != 0)
    return false;
#if defined(M5_DEBUG_BAUD_TEST) && M5_DEBUG_BAUD_TEST
  if (&control != &usbControl) return false;
  const uint32_t requested = DiagnosticBaud(command);
#else
  const uint32_t requested = productionBaud(command);
#endif
  if (!requested) {
    control.error("invalid_baud");
    return true;
  }
  if (occupied || uart_wait_tx_done(UART_NUM_2, 0) != ESP_OK) {
    control.error("uart_busy");
    return true;
  }
  if (requested != currentBaud) {
    // Preserve already received bytes. resetRobot marks the rate change as a gap.
    uint8_t bytes[256];
    for (size_t i = 0; i < kRobotRxBuffer; i += sizeof(bytes)) {
      const int n = uart_read_bytes(UART_NUM_2, bytes, sizeof(bytes), 0);
      if (n <= 0) break;
      recorder.append(bytes, n, millis());
      rxBytes += n;
      discarded += n;
    }
    currentBaud = requested;
    resetRobot();
  }
  uint32_t actual = 0;
  const esp_err_t result = uart_get_baudrate(UART_NUM_2, &actual);
  if (result != ESP_OK) {
    control.error("baud_readback_failed");
  } else {
    control.length = snprintf(reinterpret_cast<char*>(control.output),
                              sizeof(control.output),
                              "{\"requested_baud\":%lu,\"actual_baud\":%lu}\n",
                              static_cast<unsigned long>(requested),
                              static_cast<unsigned long>(actual));
    control.sent = 0;
  }
  return true;
}

void closeControl() {
  controlPeer.stop();
  controlOccupied = controlAuthenticated = false;
  controlAuth.clear();
  tcpControl.clear();
}
void pollControl(uint32_t now) {
  if (listening) {
    if (controlOccupied && (!controlPeer.connected() ||
                            (kUseAp && WiFi.softAPgetStationNum() == 0)))
      closeControl();
    WiFiClient next = controlServer.available();
    if (next) {
      if (controlOccupied)
        next.stop();
      else {
        controlPeer = next;
        controlPeer.setNoDelay(true);
        controlOccupied = true;
        controlAuthenticated = false;
        controlAuth.clear();
        tcpControl.clear();
        controlAccepted = controlProgress = now;
      }
    }
  } else if (controlOccupied)
    closeControl();
  if (controlOccupied && !controlAuthenticated) {
    for (unsigned i = 0; i < 72 && controlPeer.available(); ++i) {
      int verdict = controlAuth.feed(static_cast<uint8_t>(controlPeer.read()),
                                     BRIDGE_TOKEN);
      if (verdict < 0) {
        closeControl();
        break;
      }
      if (verdict > 0) {
        if (controlPeer.write(reinterpret_cast<const uint8_t*>("OK\n"), 3) != 3)
          closeControl();
        else {
          controlAuthenticated = true;
          controlProgress = now;
        }
        break;
      }
    }
    if (controlOccupied && !controlAuthenticated &&
        now - controlAccepted > kAuthTimeoutMs)
      closeControl();
  }
  if (controlAuthenticated) {
    for (unsigned i = 0;
         i < 96 && !tcpControl.pending() && controlPeer.available(); ++i) {
      tcpControl.feed(static_cast<uint8_t>(controlPeer.read()), recorder,
                      bootId);
      controlProgress = now;
    }
    if (tcpControl.pending()) {
      size_t count = tcpControl.length - tcpControl.sent;
      if (count > 256) count = 256;
      int n = send(controlPeer.fd(), tcpControl.output + tcpControl.sent, count,
                   MSG_DONTWAIT);
      if (n > 0) {
        tcpControl.sent += n;
        controlProgress = now;
      } else if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK)
        closeControl();
    }
    if (controlAuthenticated && (tcpControl.pending() || tcpControl.used) &&
        now - controlProgress > kStallTimeoutMs)
      closeControl();
  }
  for (unsigned i = 0; i < 96 && !usbControl.pending() && Serial.available();
       ++i)
    usbControl.feed(static_cast<uint8_t>(Serial.read()), recorder, bootId);
  if (usbControl.pending()) {
    size_t count = usbControl.length - usbControl.sent;
    if (count > 256) count = 256;
    const size_t room = Serial.availableForWrite();
    if (count > room) count = room;
    if (count)
      usbControl.sent +=
          Serial.write(usbControl.output + usbControl.sent, count);
  }
}

void resetRobot() {
  // Initialize at boot, or recover from a physical UART error.
  // Bytes already shifted onto the physical wire cannot be withdrawn.
  if (uart_is_driver_installed(UART_NUM_2)) {
    ++recorder.gaps;
    uart_driver_delete(UART_NUM_2);
  }
  uart_config_t config{};
  config.baud_rate = currentBaud;
  config.data_bits = UART_DATA_8_BITS;
  config.parity = UART_PARITY_DISABLE;
  config.stop_bits = UART_STOP_BITS_1;
  config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  config.source_clk = UART_SCLK_APB;
  ESP_ERROR_CHECK(uart_param_config(UART_NUM_2, &config));
  uart_ll_txfifo_rst(UART_LL_GET_HW(UART_NUM_2));
  uart_ll_rxfifo_rst(UART_LL_GET_HW(UART_NUM_2));
#if defined(M5_DEBUG_INTERNAL_LOOPBACK) && M5_DEBUG_INTERNAL_LOOPBACK
  uart_ll_set_loop_back(UART_LL_GET_HW(UART_NUM_2), true);
#else
  uart_ll_set_loop_back(UART_LL_GET_HW(UART_NUM_2), false);
#endif
  ESP_ERROR_CHECK(uart_set_pin(UART_NUM_2, kRobotTxPin, kRobotRxPin,
                               UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
  ESP_ERROR_CHECK(
      uart_driver_install(UART_NUM_2, kRobotRxBuffer, 0, kUartEventQueueCapacity,
                          &uartEvents, 0));
  // ESP32 has a 128-byte FIFO. At >=921600, threshold32 leaves 96 bytes of
  // interrupt-latency headroom instead of the driver's default threshold120.
  // Full-threshold IRQ frequency is approximately 3.75 times the default.
  ESP_ERROR_CHECK(
      uart_set_rx_full_threshold(UART_NUM_2, currentBaud >= 921600 ? 32 : 120));
}
void closePeer() {
  // Network session changes must not interrupt offline UART RX capture.
  peer.stop();
  occupied = false;
  authenticated = false;
  auth.clear();
  toPc.clear();
  staleRxToDiscard = 0;
  uart_ll_txfifo_rst(UART_LL_GET_HW(UART_NUM_2));
}
void forwardToPc(uint32_t now) {
  if (!authenticated) return;
  if (!toPc.size()) {
    pcStallAt = now;
    return;
  }
  const int sent =
      send(peer.fd(), toPc.data(), toPc.contiguous(), MSG_DONTWAIT);
  if (sent > 0) {
    toPc.consume(sent);
    pcStallAt = now;
  } else if (sent < 0 && errno != EAGAIN && errno != EWOULDBLOCK) {
    ++faults;
    ++recorder.socketErrors;
    closePeer();
  }
}
// Full operator screen: header with title, crow mark and the
// Wi-Fi / PC-link / battery icons; the large state line on an accent-coloured
// band (amber waiting, green connected, cyan transferring); a red UART-error
// card with a warning triangle after bridge faults; the recorder mark,
// transfer arrows and the alive mark between them at the bottom. Redrawn in full only when something it
// shows changed (during traffic at most once per kDisplayRedrawMinMs);
// afterwards animateNormal() refreshes only the small icon boxes that move.
// Every element clears its own background, so no fillScreen is needed.
// Draw cost: ~24k pixels of primitives worst case, roughly 10 ms over the
// 40 MHz panel SPI plus glyph overhead; see the budget note in loop().
void showNormal(uint32_t now, DisplayState state, bool faulted,
                DisplayMark mark, int battery) {
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
#if defined(M5_DEBUG_BAUD_TEST) && M5_DEBUG_BAUD_TEST
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 9);
  M5.Display.print("DIAG WIRED BAUD TEST");
#elif defined(M5_DEBUG_INTERNAL_LOOPBACK) && M5_DEBUG_INTERNAL_LOOPBACK
  M5.Display.setTextSize(1);
  M5.Display.setCursor(4, 9);
  M5.Display.print("DIAG INTERNAL LOOPBACK");
#else
  M5.Display.setTextSize(1.5);
  M5.Display.setCursor(4, 3);
  M5.Display.print("Huiya");
  ui::drawCrow(56, 4);
#endif
  ui::drawWifiIcon(displayWifiArcs(now, state),
                   state == kDisplayWifiWaiting ? kDisplayColorAmber
                                                : TFT_WHITE);
  ui::drawLinkIcon(displayLinkPhase(now, state, occupied, authenticated),
                   displayBandColor(state));
  ui::drawBatteryIcon(battery, displayBatteryBlinkOn(now, battery));
  M5.Display.drawLine(0, 31, 239, 31, kDisplayColorRule);
  const uint16_t band = displayBandColor(state);
  M5.Display.fillRoundRect(6, 34, 228, 37, 8, band);
  const char* label = displayStateLabel(state);
  M5.Display.setTextSize(2.5);
  M5.Display.setTextColor(TFT_BLACK, band);
  M5.Display.setCursor((240 - static_cast<int>(strlen(label)) * 15) / 2, 43);
  M5.Display.print(label);
  if (faulted)
    ui::drawFaultCard();
  else
    M5.Display.fillRect(4, 76, 232, 25, TFT_BLACK);  // Erase a cleared card.
  ui::drawRecMark(mark, displayRecBlinkOn(now, mark));
  ui::drawArrows(displayArrowFrame(now, state), displayBandColor(state));
  // Same frame as is already on screen, so a redraw for another change
  // (battery, recorder mark) does not count as a step of the mark.
  ui::drawAliveMark(displayAliveFrame(state, aliveFrame));
  drawnWifiArcs = static_cast<int8_t>(displayWifiArcs(now, state));
  drawnLinkPhase = displayLinkPhase(now, state, occupied, authenticated);
  drawnArrowFrame = displayArrowFrame(now, state);
  drawnRecBlink = displayRecBlinkOn(now, mark);
  drawnBatteryBlink = displayBatteryBlinkOn(now, battery);
}
// Icon animation on top of the operator screen. Frames come from the pure
// selectors in display_state.h; this only moves pixels, and only while the
// link is quiet: no UART bytes for kDisplayQuietMs, nothing queued to the
// PC and no pending PC request (the same rule the detail screen uses). While
// traffic flows the icons freeze; two small boxes keep moving so a long
// transfer still shows a live bridge without competing with UART
// forwarding: the alive mark and a 1 Hz heartbeat of the 12x14 px REC dot box.
// Draw budget: one quiet tick redraws at most the arrows box (58x29 px,
// ~0.5 ms at 40 MHz panel SPI) plus a few icon boxes of a few hundred
// pixels each, 8 frames per second. Under traffic one alive-mark step
// redraws at most 953 px (~0.4 ms) and the REC heartbeat 168 px (~0.07 ms)
// once per second, about 3980 px per second in total. Both are below the
// ~82 ms the 8 KiB UART RX driver buffer takes to fill at 1 Mbit/s, and the
// worst full showNormal() redraw stays near 10 ms, well inside the 20 ms
// target.
void animateNormal(uint32_t now, DisplayState state, DisplayMark mark,
                   int battery) {
  const bool quiet = now - lastUartActivity >= kDisplayQuietMs &&
                     !toPc.size() && (!occupied || !peer.available());
  // Alive mark: stepped from loop() only, so a frozen loop() leaves it
  // frozen on screen. It follows drawnState (what is really on screen) and
  // is faster while bytes flow; the rate floor is displayAliveStepDue.
  if (displayAliveStepDue(now, lastAliveAt, drawnState, !quiet)) {
    lastAliveAt = now;
    aliveFrame = displayAliveNextFrame(aliveFrame);
    ui::drawAliveMark(static_cast<int8_t>(aliveFrame));
  }
  if (quiet) {
    if (!displayAnimationDue(now, lastAnimAt, kDisplayAnimationFrameMs))
      return;
    lastAnimAt = now;
    const int8_t arcs = static_cast<int8_t>(displayWifiArcs(now, state));
    if (arcs != drawnWifiArcs) {
      ui::drawWifiIcon(arcs, state == kDisplayWifiWaiting ? kDisplayColorAmber
                                                          : TFT_WHITE);
      drawnWifiArcs = arcs;
    }
    const int8_t phase =
        displayLinkPhase(now, state, occupied, authenticated);
    if (phase != drawnLinkPhase) {
      ui::drawLinkIcon(phase, displayBandColor(state));
      drawnLinkPhase = phase;
    }
    const bool recOn = displayRecBlinkOn(now, mark);
    if (recOn != drawnRecBlink) {
      ui::drawRecDot(mark, recOn);
      drawnRecBlink = recOn;
    }
    const bool batteryOn = displayBatteryBlinkOn(now, battery);
    if (batteryOn != drawnBatteryBlink) {
      ui::drawBatteryIcon(battery, batteryOn);
      drawnBatteryBlink = batteryOn;
    }
    const int8_t arrows = displayArrowFrame(now, state);
    if (arrows != drawnArrowFrame) {
      ui::drawArrows(arrows, displayBandColor(state));
      drawnArrowFrame = arrows;
    }
  } else if (displayAnimationDue(now, lastRecAnimAt, kDisplayRedrawMinMs)) {
    lastRecAnimAt = now;
    const bool recOn = displayRecBlinkOn(now, mark);
    if (recOn != drawnRecBlink) {
      ui::drawRecDot(mark, recOn);
      drawnRecBlink = recOn;
    }
  }
}
// Side-button counter screen: every value the old list showed, arranged as
// a gray-label / white-value sheet (two pairs share the RX/Drop rows).
// Still drawn only while the link is quiet (see the rule in loop()).
void showStatus() {
  const char* tcpState = authenticated ? "active" : peer ? "auth" : "idle";
  const char* ramState = !recorder.available() ? "unavailable"
                        : recorder.recording   ? "REC"
                                               : "STOP";
  char pct[6];
  displayBatteryPct(batteryBucket, pct, sizeof(pct));
  M5.Display.setTextSize(1.5);
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(4, 2);
#if defined(M5_DEBUG_BAUD_TEST) && M5_DEBUG_BAUD_TEST
  M5.Display.print("DIAG WIRED BAUD TEST");
#elif defined(M5_DEBUG_INTERNAL_LOOPBACK) && M5_DEBUG_INTERNAL_LOOPBACK
  M5.Display.print("DIAG INTERNAL LOOPBACK");
#else
  M5.Display.printf("Huiya %s UART", kUseAp ? "AP" : "STA");
#endif
  M5.Display.drawLine(0, 16, 239, 16, kDisplayColorRule);
  M5.Display.setTextColor(kDisplayColorGray, TFT_BLACK);
  M5.Display.setCursor(8, 18);
  M5.Display.print("WiFi");
  M5.Display.setCursor(8, 31);
  M5.Display.print("IP");
  M5.Display.setCursor(8, 44);
  M5.Display.print("TCP");
  M5.Display.setCursor(8, 57);
  M5.Display.print("UART");
  M5.Display.setCursor(8, 70);
  M5.Display.print("RX");
  M5.Display.setCursor(8, 83);
  M5.Display.print("TX");
  M5.Display.setCursor(8, 96);
  M5.Display.print("Drop");
  M5.Display.setCursor(120, 96);
  M5.Display.print("Fault");
  M5.Display.setCursor(8, 109);
  M5.Display.print("RAM");
  M5.Display.setCursor(8, 122);
  M5.Display.print("Bat");
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.setCursor(60, 18);
  M5.Display.printf("%-16s", kUseAp ? AP_SSID : "WiFi station");
  M5.Display.setCursor(60, 31);
  M5.Display.printf(
      "%-16s",
      (kUseAp ? WiFi.softAPIP() : WiFi.localIP()).toString().c_str());
  M5.Display.setCursor(60, 44);
  M5.Display.printf("%u %-9s", kTcpPort, tcpState);
  M5.Display.setCursor(60, 57);
  M5.Display.printf("%lu 32/33   ",
                    static_cast<unsigned long>(currentBaud));
  M5.Display.setCursor(60, 70);
  M5.Display.printf("%-13llu", rxBytes);
  M5.Display.setCursor(60, 83);
  M5.Display.printf("%-13llu", txBytes);
  M5.Display.setCursor(60, 96);
  M5.Display.printf("%-6llu", discarded);
  M5.Display.setCursor(168, 96);
  M5.Display.printf("%-8llu", static_cast<uint64_t>(faults));
  M5.Display.setCursor(60, 109);
  M5.Display.printf("%-8u %-12s", static_cast<unsigned>(recorder.retained()),
                    ramState);
  M5.Display.setCursor(60, 122);
  M5.Display.printf("%s %d mV   ", pct, batteryMilliVolts);
}
// Operator power off after the full power-button hold. Nothing new may
// reach the robot UART: only bytes already shifted out are waited for
// (bounded), and just the PC/control sockets are closed so the PC sees the
// shutdown. Wi-Fi is stopped and the backlight darkened first; M5Unified's
// M5.Power.powerOff() then turns the display off, releases HOLD GPIO4
// (which cuts battery power) and enters deep sleep with ext0 wake armed on
// the GPIO35 power button, covering the USB-powered case (the charger keeps
// charging). ext0 is level-triggered, so on USB the still-held button must
// be released before sleeping -- the same guard M5Unified's deepSleep()
// uses for its touch wake.
void powerOffNow() {
  (void)uart_wait_tx_done(UART_NUM_2, pdMS_TO_TICKS(100));
  peer.stop();
  closeControl();
  server.end();
  controlServer.end();
  listening = false;
  WiFi.mode(WIFI_OFF);
  M5.Display.setBrightness(0);
  while (digitalRead(kPowerButtonPin) == LOW) delay(10);
  M5.Power.powerOff();  // Never returns on hardware.
  while (true) delay(1000);
}
void setup() {
  pinMode(4, OUTPUT);
  digitalWrite(4, HIGH);
  auto cfg = M5.config();
  cfg.external_spk = false;
  cfg.internal_spk = false;
  cfg.internal_imu = false;
  cfg.internal_rtc = false;
  cfg.internal_mic = false;
  cfg.external_display_value = 0;
  M5.begin(cfg);
  M5.Display.setRotation(1);
  M5.Display.setTextSize(1.5);
  // Opaque background keeps trailing-space padding able to erase shorter
  // text on both screens; never rely on the library default here.
  M5.Display.setTextColor(TFT_WHITE, TFT_BLACK);
  M5.Display.fillScreen(TFT_BLACK);
  Serial.begin(115200);
  usbControl.extension = tcpControl.extension = BaudCommand;
  usbControl.uartBaud = tcpControl.uartBaud = &currentBaud;
  snprintf(bootId, sizeof(bootId), "%08lx%08lx",
           static_cast<unsigned long>(esp_random()),
           static_cast<unsigned long>(esp_random()));
  recorder.init(static_cast<uint8_t*>(heap_caps_malloc(
                    1024 * 1024, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)),
                1024 * 1024);
  bool valid = strlen(BRIDGE_TOKEN) == 64;
  for (const char* p = BRIDGE_TOKEN; *p; ++p)
    valid &= (*p >= '0' && *p <= '9') || (*p >= 'a' && *p <= 'f');
  if (!valid) {
    M5.Display.println("Set 64 hex token");
    while (true) delay(1000);
  }
  resetRobot();
  WiFi.persistent(false);
  WiFi.mode(kUseAp ? WIFI_AP : WIFI_STA);
  WiFi.setAutoReconnect(true);
  wifi_country_t country = {"JP", 1, 13, 20, WIFI_COUNTRY_POLICY_MANUAL};
  ESP_ERROR_CHECK(esp_wifi_set_country(&country));
  if (kUseAp) {
    if (strlen(AP_PASSWORD) < 16 || strlen(AP_PASSWORD) > 63 ||
        (kApChannel != 1 && kApChannel != 6 && kApChannel != 11)) {
      M5.Display.println("Invalid AP settings");
      while (true) delay(1000);
    }
    IPAddress ip(192, 168, 4, 1), mask(255, 255, 255, 0);
    if (!WiFi.softAPConfig(ip, ip, mask) ||
        !WiFi.softAP(AP_SSID, AP_PASSWORD, kApChannel, false, 1)) {
      M5.Display.println("AP start failed");
      while (true) delay(1000);
    }
  } else
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
}
void loop() {
  const uint32_t now = millis();
  M5.update();
  bool rxGap = false;
  if (uxQueueSpacesAvailable(uartEvents) == 0) {
    ++recorder.eventQueueFull;
  }
  uart_event_t event;
  for (unsigned i = 0; i < kUartEventQueueCapacity; ++i) {
    if (xQueueReceive(uartEvents, &event, 0) != pdTRUE) break;
    if (event.type == UART_FIFO_OVF || event.type == UART_BUFFER_FULL ||
        event.type == UART_FRAME_ERR || event.type == UART_PARITY_ERR) {
      rxGap = true;
      if (event.type == UART_FIFO_OVF) ++recorder.fifoOverruns;
      if (event.type == UART_BUFFER_FULL) ++recorder.bufferFull;
      if (event.type == UART_FRAME_ERR) ++recorder.frameErrors;
      if (event.type == UART_PARITY_ERR) ++recorder.parityErrors;
      break;
    }
  }
  if (rxGap) {
    ++faults;
    ++recorder.errors;
    closePeer();
    resetRobot();
  }
  if (!kUseAp && WiFi.status() != WL_CONNECTED) {
    if (occupied) closePeer();
    if (listening) {
      server.end();
      controlServer.end();
      listening = false;
    }
    if (now - reconnectAt > 10000) {
      reconnectAt = now;
      WiFi.reconnect();
    }
  } else {
    if (kUseAp && occupied && WiFi.softAPgetStationNum() == 0) closePeer();
    if (!listening) {
      server.begin();
      server.setNoDelay(true);
      controlServer.begin();
      controlServer.setNoDelay(true);
      listening = true;
    }
    if (occupied && !peer.connected()) closePeer();
    WiFiClient incoming = server.available();
    if (incoming) {
      if (occupied) {
        incoming.stop();
        ++rejected;
      } else {
        toPc.clear();
        staleRxToDiscard = 0;
        uart_ll_txfifo_rst(UART_LL_GET_HW(UART_NUM_2));
        peer = incoming;
        occupied = true;
        peer.setNoDelay(true);
        auth.clear();
        authenticated = false;
        acceptedAt = now;
        faultsBase = faults;  // The fault line restarts at each PC connection.
      }
    }
  }
  if (occupied && !authenticated) {
    for (unsigned budget = 0; budget < 72 && peer.available(); ++budget) {
      const int verdict =
          auth.feed(static_cast<uint8_t>(peer.read()), BRIDGE_TOKEN);
      if (verdict < 0) {
        ++rejected;
        closePeer();
        break;
      }
      if (verdict > 0) {
        toPc.clear();
        uart_ll_txfifo_rst(UART_LL_GET_HW(UART_NUM_2));
        ESP_ERROR_CHECK(
            uart_get_buffered_data_len(UART_NUM_2, &staleRxToDiscard));
        if (peer.write(reinterpret_cast<const uint8_t*>("OK\n"), 3) != 3) {
          ++recorder.socketErrors;
          closePeer();
          break;
        }
        authenticated = true;
        pcStallAt = uartStallAt = now;
        break;
      }
    }
    if (occupied && !authenticated && now - acceptedAt > kAuthTimeoutMs) {
      ++rejected;
      closePeer();
    }
  }
  // Drain at most 2048 bytes in bounded 512-byte chunks. Forward each chunk so
  // bursts do not fill the host queue before a nonblocking socket send.
  uint8_t bytes[512];
  for (unsigned chunk = 0; chunk < 4; ++chunk) {
    const int count = uart_read_bytes(UART_NUM_2, bytes, sizeof(bytes), 0);
    if (count <= 0) break;
    lastUartActivity = now;
    recorder.append(bytes, count, now);
    rxBytes += count;
    if (!authenticated)
      discarded += count;
    else {
      const size_t skip = staleRxToDiscard < static_cast<size_t>(count)
                              ? staleRxToDiscard
                              : static_cast<size_t>(count);
      staleRxToDiscard -= skip;
      discarded += skip;
      for (int i = static_cast<int>(skip); i < count; ++i)
        if (!toPc.push(bytes[i])) {
          ++faults;
          ++recorder.bridgeOverflows;
          closePeer();
          break;
        }
    }
    forwardToPc(now);
  }
  if (authenticated) {
    forwardToPc(now);
    // uart_tx_chars writes FIFO only; no software TX queue can replay on
    // reconnect.
    if (authenticated) {
      const int available = peer.available();
      size_t length = uart_ll_get_txfifo_len(UART_LL_GET_HW(UART_NUM_2));
      if (length > 128) length = 128;
      if (available <= 0)
        length = 0;
      else if (length > static_cast<size_t>(available))
        length = static_cast<size_t>(available);
      if (length) {
        uint8_t block[128];
        const int received = peer.read(block, length);
        if (received > 0) {
          // This loop is the only TX writer. Hardware drain can only increase
          // the FIFO room measured above, so this bounded write must fit.
          const int sent = uart_tx_chars(
              UART_NUM_2, reinterpret_cast<const char*>(block), received);
          if (sent > 0) {
            txBytes += sent;
            lastUartActivity = now;
          }
          if (sent != received) {
            ++faults;
            closePeer();
          } else {
            uartStallAt = now;
          }
        }
      }
    }
    if (!peer.available()) uartStallAt = now;
    if (authenticated &&
        ((toPc.size() && now - pcStallAt > kStallTimeoutMs) ||
         (peer.available() && now - uartStallAt > kStallTimeoutMs))) {
      ++faults;
      if (toPc.size() && now - pcStallAt > kStallTimeoutMs)
        ++recorder.socketErrors;
      closePeer();
    }
  }
  pollControl(now);
  bool forceDraw = false;
  // Power-button hold (thresholds in display_state.h): the prompt at ~1 s
  // is one explicit operator action, like the BtnB mode switch below, and
  // powerOffNow() runs only after the full ~2 s hold, so nothing here
  // blocks the bridge or writes the robot UART before that point.
  if (M5.BtnPWR.wasPressed()) {
    powerPressedAt = now;
  } else if (M5.BtnPWR.isPressed()) {
    const PowerHoldPhase hold = powerHoldPhase(now - powerPressedAt);
    if (hold == kPowerHoldOff) {
      powerOffNow();
    } else if (hold == kPowerHoldPrompt && !powerPromptShown) {
      powerPromptShown = true;
      ui::drawPowerPrompt();
    }
  } else if (M5.BtnPWR.wasReleased() && powerPromptShown) {
    // Released before the off threshold: cancel and redraw whichever screen
    // was visible before the prompt.
    powerPromptShown = false;
    forceDraw = true;
  }
  if (powerPromptShown) {
    // The prompt owns the LCD until the button is released; the bridge code
    // above keeps running, only the mode switch and screen drawing wait.
    delay(1);
    return;
  }
  // Operator state screen by default; the side button toggles the full
  // counter detail screen, which closes itself after 30 s without a press.
  // M5.update() above already latched the button, so this adds no blocking
  // work. A mode switch is one explicit operator action, so it clears and
  // redraws immediately even during traffic; otherwise a busy link could
  // defer the switch until the 30 s timeout undoes it.
  // One battery read per poll period. It is a single ADC sample, so it is
  // cheap, but it still waits for the same quiet moment the screens use.
  if ((batteryAt == 0 || now - batteryAt >= kDisplayBatteryPollMs) &&
      now - lastUartActivity >= 100 && !toPc.size()) {
    batteryAt = now;
    batteryMilliVolts = M5.Power.getBatteryVoltage();
    batteryBucket = displayBatteryBucket(M5.Power.getBatteryLevel());
  }
  if (M5.BtnB.wasPressed()) {
    detailView = !detailView;
    detailAt = now;
    forceDraw = true;
  } else if (detailView && now - detailAt > kDisplayDetailTimeoutMs) {
    detailView = false;
    forceDraw = true;
  }
  if (forceDraw) M5.Display.fillScreen(TFT_BLACK);  // Text widths differ.
  if (detailView) {
    // The full counter screen is the largest draw, so detail mode keeps the
    // original rule: never draw while UART bytes, PC-bound queue data or a
    // pending PC request could be waiting on this loop.
    if (forceDraw || (now - displayAt >= 500 &&
                      now - lastUartActivity >= 100 && !toPc.size() &&
                      (!occupied || !peer.available()))) {
      displayAt = now;
      showStatus();
    }
  } else {
    // Drawing blocks loop() and UART RX has only the 8 KiB driver buffer,
    // but a "Transferring" line can never appear if drawing waits for UART
    // silence. The normal screen may draw during traffic under a strict
    // budget: only when what it shows actually changed, and while traffic
    // is flowing at most once per second (worst case ~10 ms per iteration,
    // see showNormal). Everything else that moves on this screen is in
    // animateNormal(): the quiet-only icon animation and the alive mark,
    // which keeps stepping under traffic but at most 4 times per second.
    const DisplayState state =
        displayState(kUseAp || WiFi.status() == WL_CONNECTED, authenticated,
                     now - lastUartActivity);
    const bool faulted = displayFaulted(faults, faultsBase);
    const DisplayMark mark =
        displayMark(recorder.available(), recorder.recording);
    if ((forceDraw || screenStale || state != drawnState ||
         faulted != drawnFaulted || mark != drawnMark ||
         batteryBucket != drawnBattery) &&
        (forceDraw || screenStale ||
         now - lastUartActivity >= kDisplayTransferWindowMs ||
         now - displayAt >= kDisplayRedrawMinMs)) {
      displayAt = now;
      // A redraw that brings the alive mark on screen (state change, or a
      // forced redraw after the detail screen / power prompt) is its first
      // step: restart its clock so it does not flip right after the redraw.
      if (forceDraw || state != drawnState) lastAliveAt = now;
      showNormal(now, state, faulted, mark, batteryBucket);
      drawnState = state;
      drawnBattery = batteryBucket;
      drawnFaulted = faulted;
      drawnMark = mark;
      screenStale = false;
    }
    animateNormal(now, state, mark, batteryBucket);
  }
  delay(1);
}
