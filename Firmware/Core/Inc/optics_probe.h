#ifndef HUIYA_CORE_INC_OPTICS_PROBE_H_
#define HUIYA_CORE_INC_OPTICS_PROBE_H_

#include <stdbool.h>
#include <stdint.h>

// Diagnostic firmware only. One long SPI4 transfer
// with the line LEDs switched by TIM17, measured by the MCU itself. Not the
// production sensing path.
enum {
  kOpticsFrames = 99,       // OFF 18, discarded 65, ON 16
  kOpticsOffResponse = 2,   // responses 2..17 hold OFF CH0..15
  kOpticsOnResponse = 83,   // responses 83..98 hold ON CH0..15
  kOpticsMissing = 0xffff,  // a progress copy the DMA never wrote
  kOpticsMaxOnUs = 90,      // LED-on time after the timer start
  kOpticsMaxOffUs = 600,    // LED-off time
  // Nominal LED pulse; about 161 us are wanted. The CPU forces the LEDs off
  // 20 us after a late LED-off word, which keeps 100 us below 520 us.
  kOpticsMaxPulseUs = 400,
  kOpticsMaxLoadDelayUs = 49,  // one PWM period
  kOpticsAfterUs = 2,          // the second copy of an LED edge
  kOpticsMinInjected = 3,      // triplets of 50 us within one transfer
  kOpticsLoadPeriod = 14000    // timer ticks of one PWM period
};

enum {
  kOpticsSpiError = 1U << 0,      // MODF, OVR, UDR or TIFRE
  kOpticsDmaError = 1U << 1,      // SPI, LED or marker stream
  kOpticsTagError = 1U << 2,      // a response with another channel address
  kOpticsTimeout = 1U << 3,       // EOT, the last RX word or a stop was late
  kOpticsCopyMissing = 1U << 4,   // a progress copy was not written
  kOpticsCopyDmaError = 1U << 5,  // a progress stream failed
  kOpticsLedStuck = 1U << 6,      // LED-off words late: no more arming
  kOpticsMarkerLate = 1U << 7,    // marker words remained at off_us
  kOpticsLoadMissing = 1U << 8,   // a load did not span CSTART to EOT
  kOpticsNotRestored = 1U << 9,   // a peripheral is not free again
  // A marker ADC had OVR when it was stopped (read before the stop cleared
  // it). Recorded only: the marker words of this transfer are not trusted.
  kOpticsMarkerAdcError = 1U << 10,
  // The transfer itself is not usable.
  kOpticsFailed = kOpticsSpiError | kOpticsDmaError | kOpticsTagError |
                  kOpticsTimeout | kOpticsLedStuck | kOpticsNotRestored
};

typedef struct {
  // Microseconds after the timer start. off_us >= 2 * on_us + 2.
  uint16_t on_us;
  uint16_t off_us;
  uint16_t marker_us;
  // true: the third and fourth copies show the line RX stream just after the
  // two LED edges, not the marker ADC streams at off_us.
  bool edges;
  // Injected U/V/W conversions as in a run, with DRVOFF high and no bridge
  // pin driven, and a DMA1 memory copy in the SRAM of the probe buffers.
  // load_delay_us moves the PWM phase against the transfer.
  bool load;
  uint16_t load_delay_us;
} OpticsProbeRequest;

typedef struct {
  uint32_t cycles;         // CSTART to EOT seen by the polling loop
  uint32_t start_cycles;   // TIM5 start to CSTART written
  uint32_t marker_cycles;  // timer start to both marker ADCs started
  uint32_t flags;
  // The progress copies are read by DMA near the given time, up to its
  // service delay later. They do not prove an order against an LED edge.
  uint16_t line_on;   // DMA2 Stream3 NDTR near on_us
  uint16_t line_off;  // DMA2 Stream3 NDTR near off_us
  // kOpticsMissing for the pair that request.edges did not select.
  uint16_t marker_off[2];  // DMA1 Stream0/1 NDTR near off_us
  uint16_t line_after[2];  // DMA2 Stream3 NDTR kOpticsAfterUs after on, off
  uint16_t marker_eot[2];  // the same, read by the CPU when it saw EOT
  // With a load: PWM position of TIM1 and TIM8 at CSTART (0..13999 ticks),
  // and the triplets of ADC1/2 and DMA1 Stream7 words from CSTART to EOT.
  uint16_t load_position[2];
  uint16_t injected[2];
  uint32_t load_words;
  // Responses 0 and 1 answer the previous transfer. True when that one is
  // unknown (first call, or after a failure), so they were not checked.
  bool unchecked;
  uint16_t words[kOpticsFrames];  // address in bits 15:12, code in 11:0
} OpticsProbeResult;

// False for arguments outside the ranges above. TIM17 starts on_us before its
// first overflow, with its counter past the CH1 compare at 1: hence 2 * on_us.
static inline bool OpticsProbeValid(const OpticsProbeRequest* request) {
  return request->on_us >= 2U && request->on_us <= kOpticsMaxOnUs &&
         request->off_us <= kOpticsMaxOffUs &&
         request->off_us >= 2U * request->on_us + 2U &&
         request->off_us - request->on_us <= kOpticsMaxPulseUs &&
         request->marker_us >= 1U && request->marker_us < request->off_us &&
         request->load_delay_us <= kOpticsMaxLoadDelayUs;
}
// One transfer. Afterwards SPI4 (CFG1/2), PE4 and the ADC data mode are as
// before and checked, and the LEDs, streams and timers are off. DMA2, TIM5/17,
// the marker ranks and the clocks stay as the probe set them: no other
// diagnostic test uses them without setting them up.
// Interrupts are masked from the load phase to EOT or the marker start, the
// later one: at most load_delay_us + max(300, marker_us + 10) us while the
// cycle counter runs, and a bounded number of polls if it does not.
// After arming, the LED streams and TIM17 are only stopped once both LED-off
// words are out; a late word makes the CPU drive the pins low. Not out after
// one more TIM17 period: kOpticsLedStuck, and they are left running.
// With kOpticsNotRestored in the flags, every later call is refused.
// False when nothing was started (arguments, a busy peripheral, or a motor
// output that is not inhibited).
bool OpticsProbeRun(const OpticsProbeRequest* request,
                    OpticsProbeResult* result);
// LEDs off, TIM17 and TIM5 stopped (only the pins after kOpticsLedStuck). The
// next call has no known previous transfer: other tests use the line ADC.
void OpticsProbeSafe(void);

#endif  // HUIYA_CORE_INC_OPTICS_PROBE_H_
