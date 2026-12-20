#ifndef HUIYA_SENSOR_BOARD_H
#define HUIYA_SENSOR_BOARD_H
#include "sensor.h"
/* ADS7953 frames by SPI4 itself: one
   transaction of kSensorBoardFrames words (TSIZE) with the hardware NSS on
   PE4 (AF5, DS13195 Table 12), SSOE=1, SSOM=1, MIDI=15, MSSI=2. RM0455
   55.4.7 (p.2089, Figure 592 p.2091): NSS goes active at CSTART, is pulsed
   inactive between data frames for MIDI-1 SCK periods and goes inactive at
   EOT; MIDI is a minimum gap (55.11.4, p.2145). So CS rises only after a
   frame's 16th clock, by the SPI's own sequencing and not by any DMA or
   timer, and stays high at least MIDI-1 = 14 SCK. The ADS7953 acquires from
   the 14th clock to the next CS fall: at least 2 + 14 = 16 SCK, 1.024 us at
   15.625 MHz. A late DMA can only stretch a gap. The frame is 16 + MIDI SCK,
   1.984 us. Build with -DHUIYA_SENSOR_SPI_DIV=8 (3.9 MHz, 4.1 us of
   acquisition) to compare against a slow frame. */
#ifndef HUIYA_SENSOR_SPI_DIV
#define HUIYA_SENSOR_SPI_DIV 2
#endif
enum {
  // 16 channels plus two to empty the ADS7953's two-frame pipeline.
  kSensorBoardFrames = 18,
  kSensorBoardSpiDiv = HUIYA_SENSOR_SPI_DIV,
  // SPI4 kernel 31.25 MHz (PLL2Q) over the prescaler.
  kSensorBoardSckNs = 32 * kSensorBoardSpiDiv,
  kSensorBoardMidi = 15,
  kSensorBoardMssi = 2,
  kSensorBoardFrameSck = 16 + kSensorBoardMidi,
  // The 14th clock to the next CS fall, at least.
  kSensorBoardAcquireNs = (2 + kSensorBoardMidi - 1) * kSensorBoardSckNs,
  // CSTART to the last clock when no gap is stretched.
  kSensorBoardScanSck = kSensorBoardMssi + kSensorBoardFrames * 16 +
                        (kSensorBoardFrames - 1) * kSensorBoardMidi,
  // Arm to both LED groups on: 2 TIM17 ticks plus the DMA latency. The arm
  // waits up to this long to see them on; the LED cap estimate uses it.
  kSensorBoardLedOnUs = 3,
  // Scan start to the expected end: the SPI time rounded up plus 2 us for the
  // start and the last DMA.
  kSensorBoardScanUs =
      (kSensorBoardScanSck * kSensorBoardSckNs + 999) / 1000 + 2
};
/* The LED cap of a pair, for TIM17 and sensor.c: twice the
   nominal LED-on time, which is on within kSensorBoardLedOnUs of the arm,
   the ON settle, the ON scan, and two service wakes each allowed one late
   service period under load. 520 us with the 120 us settle and 37 us scan.
   The one value the runtime arms and the tests use. */
enum {
  kSensorBoardWakeAllowanceUs = 50,
  kSensorBoardLedNominalUs = kSensorBoardLedOnUs + kSensorOnSettleUs +
                             kSensorBoardScanUs +
                             2 * kSensorBoardWakeAllowanceUs,
  kSensorBoardPulseCapUs = 2 * kSensorBoardLedNominalUs
};
_Static_assert(kSensorBoardSpiDiv == 2 || kSensorBoardSpiDiv == 4 ||
                   kSensorBoardSpiDiv == 8,
               "SPI4 prescaler other than 2, 4 or 8");
_Static_assert(kSensorBoardMidi > 1 && kSensorBoardMidi <= 15 &&
                   kSensorBoardAcquireNs >= 1000,
               "ADS7953 acquisition below 1 us");
/* Why scans failed at the board, for SWD (`swd_peek.py gSensorBoardFaults`):
   start_busy: the old scan's start found a unit busy; start_spi: sensorTask's refused
   start found SPI4 or PE4 off its configured idle, and start_repaired: it
   restored it there; spi_errors: an SPI4
   error flag (overrun, mode fault, ...); dma_errors, adc_overruns (marker
   ADC), tag_mismatches (a channel tag that did not match);
   spi_restore_failures: episodes of SPI4 not reading back idle after a
   restore (starts refused, the stop an error, until one reads back);
   suspend_timeouts: a running transfer that did not suspend in time;
   pin_repairs: PE4 found off AF5 after init and put back; suspect_scans:
   the scan after such a timeout, failed on purpose, as SPE=0 may have cut
   the ADS7953 mid-frame. */
enum {
  kSensorBoardStopCut = 1U << 0,
  kSensorBoardStopAbort = 1U << 1,
  kSensorBoardStopSuspendTimeout = 1U << 2
};
typedef struct {
  uint32_t valid, spi_sr, dma_lisr, time_us, previous_stop_flags;
} SensorBoardFirstSpiError;
typedef struct {
  uint32_t start_busy, start_spi, start_repaired, spi_errors, dma_errors;
  uint32_t adc_overruns, tag_mismatches, spi_restore_failures;
  uint32_t suspend_timeouts, pin_repairs, suspect_scans;
  uint32_t recoveries, recovery_failures;
  SensorBoardFirstSpiError first_spi_error;
  uint32_t dmamux1_repairs;
} SensorBoardFaults;
extern volatile SensorBoardFaults gSensorBoardFaults;
enum { kSensorFaultRetryUs = 50000U };
/* After generated GPIO/ADC/SPI/DMA init. timer_hz is the actual TIM17 kernel
   Hz. Takes PE4 over as SPI4_NSS (the generated init leaves it a GPIO held
   high, as the diagnostic image uses it). Calls
   are single-owner sensorTask only; interrupts merely wake that task. */
bool SensorBoardInit(uint32_t timer_hz);
SensorStatus SensorBoardPollInit(uint32_t now_us);
SensorIo SensorBoardIo(void);
uint32_t SensorBoardNowUs(void);
/* the held set's age (us) at `*cycles`, one DWT read
   made after the checks; false: no set held, a take, or its start still
   being written. sensorTask's io gives the set's start from it. */
bool SensorBoardHeldAge(uint32_t* cycles, uint32_t* age_us);

/* one "set" is one OFF+ON pair in ONE SPI4 transfer.
   The start writes TIM17 CEN, TIM5 CEN and SPI4 CSTART with interrupts
   masked; from there TIM17 switches the LED through DMA2 S6/S7 by itself,
   TIM5 (one-shot) raises one interrupt that starts the ON marker ADC, and the
   SPI4 EOT interrupt comes once per set. Times below count from CSTART (µs,
   or SCK where noted; SCK 64 ns at /2, frame 16 + MIDI = 31 SCK = 1.984 µs,
   frame f starts at MSSI + 31 f SCK).

   | what                                   | when          |
   |----------------------------------------|---------------|
   | OFF commands, tx frames 0..15          | 0.13..30.9    |
   | last OFF sample done (end of frame 17) | 34.88         |
   | group B on (TIM17 UP, DMA2 S7)         | 43            |
   | group A on (TIM17 CH1, DMA2 S6)        | 44            |
   | discard frames 16..82 (ch f % 16)      | 31.9..163.8   |
   | first ON tracking (start of frame 84)  | 166.78        |
   | ON marker ADC (TIM5 update interrupt)  | 166           |
   | marker refused from (15 µs before off) | 193           |
   | ON commands, tx frames 83..98          | 164.8..195.6  |
   | ON holds (frame starts 85..100), centre| 183.65        |
   | EOT, SPI4 interrupt (101 frames)       | 199.55        |
   | group B off (UP)                       | 208           |
   | group A off (CH1)                      | 209           |

   ADS7953 manual mode: the command of frame n is held at the CS fall that
   starts frame n+2 and read back in rx[n+2]: OFF raw = rx[2..17], ON raw =
   rx[85..100], and the tag of rx[f] (f >= 2) is the channel of tx[f-2].
   Margins (asserted below, each >= 8 µs): last OFF sample → B on 8.12,
   EOT → B off 8.45; settle A on → frame 84 = 122.78 >= kSensorOnSettleUs +
   2 µs of LED DMA latency. Why 101 frames and 43/44/208/209 rather than the
   design's 99 and 45/206: CCR1 = 1 puts group A one tick
   after B, so the settle counts from A and the OFF margin from B; 101 frames
   keep the settle >= 122 µs and both margins >= 8 µs.
   TIM17 runs at 1 MHz with ARR 164 (period 165 µs) and starts at CNT =
   ARR - 42: the first UP is 43 ticks after CEN, CH1 (CCR1 = 1) one tick
   later, and each OFF word follows its ON by one period. The set path needs
   SPI4 at /2: the /4 and /8 builds (diagnostics only) compile it but
   SensorBoardStart refuses there (counted as not ready). */
enum {
  kSensorBoardSetFrames = 101,
  kSensorBoardSetChannels = 16,
  kSensorBoardSetPipeline = 2,
  kSensorBoardSetOnCommand = 83,  // tx frames 83..98: the ON commands
  kSensorBoardSetOffRx = kSensorBoardSetPipeline,  // 2
  kSensorBoardSetOnRx = kSensorBoardSetOnCommand + kSensorBoardSetPipeline,
  kSensorBoardSetDiscard = kSensorBoardSetOnCommand - kSensorBoardSetChannels,
  kSensorBoardSetLedPeriodUs = 165,
  kSensorBoardSetBOnUs = 43,
  kSensorBoardSetAOnUs = kSensorBoardSetBOnUs + 1,  // CCR1 = 1
  kSensorBoardSetBOffUs = kSensorBoardSetBOnUs + kSensorBoardSetLedPeriodUs,
  kSensorBoardSetAOffUs = kSensorBoardSetAOnUs + kSensorBoardSetLedPeriodUs,
  kSensorBoardSetLedArr = kSensorBoardSetLedPeriodUs - 1,
  kSensorBoardSetLedCnt = kSensorBoardSetLedArr - (kSensorBoardSetBOnUs - 1),
  // TIM5 one-shot at 1 MHz: update (interrupt) at ARR + 1 ticks.
  kSensorBoardSetMarkerUs = 166,
  // No ON marker ADC start with this little left before the first off.
  kSensorBoardSetMarkerGuardUs = 15,
  /* the ON markers' longest conversion from
     their start. Two regular ranks of (64.5 + 6.5) cycles at 25 MHz
     (5.68 us), one rank restarted by an injected sequence (2.84 us) and
     that sequence, 3 ranks of (16.5 + 6.5) cycles (2.76 us, once per 50 us
     PWM period): 11.3 us, rounded up. */
  kSensorBoardSetMarkerConvUs = 12,
  // Converted at least this long before B's off (the first off).
  kSensorBoardSetMarkerMarginUs = 1,
  // Delay of an LED DMA word after its timer event.
  kSensorBoardSetLedDmaUs = 2,
  kSensorBoardSetMarginUs = 8,
  /* Measured start→EOT (the EOT interrupt's DWT) longer than nominal +
     this: counted in `length`, recorded only. */
  kSensorBoardSetLengthToleranceUs = 2,
  // Bins of the measured length over nominal: <1, <2, <4, <8, <16, >=16 us.
  kSensorBoardSetLengthBins = 6,
  // Frame f starts at (MSSI + 31 f) SCK after CSTART (ns below, /2 only).
  kSensorBoardSetOffEndNs =
      (kSensorBoardMssi +
       kSensorBoardFrameSck *
           (kSensorBoardSetOffRx + kSensorBoardSetChannels - 1) +
       16) *
      kSensorBoardSckNs,
  kSensorBoardSetOnTrackNs =
      (kSensorBoardMssi +
       kSensorBoardFrameSck * (kSensorBoardSetOnCommand + 1)) *
      kSensorBoardSckNs,
  kSensorBoardSetLengthNs = (kSensorBoardMssi + kSensorBoardSetFrames * 16 +
                             (kSensorBoardSetFrames - 1) * kSensorBoardMidi) *
                            kSensorBoardSckNs,
  /* Decision: the measured start→EOT. 99
     frames measured 196.05-196.44 us; 101 frames add 2 x 1.984 us. The
     table above (and its margins) is unchanged; this is the nominal of the
     length record only. */
  kSensorBoardSetEotNs = 196050 + 2 * 1984,
  // Centre of the ON holds: the mean of the starts of frames 85 and 100.
  kSensorBoardSetCenterNs =
      (2 * kSensorBoardMssi +
       kSensorBoardFrameSck *
           (kSensorBoardSetOnRx + kSensorBoardSetFrames - 1)) *
      kSensorBoardSckNs / 2,
  // A set not complete by A off plus one wake allowance is reported overdue.
  kSensorBoardSetOverdueUs =
      kSensorBoardSetAOffUs + kSensorBoardWakeAllowanceUs,
  /* the set can be complete (both OFF words written, A off at 209
     us) from here; sensorTask's wake after the EOT interrupt (about 200 us)
     looks again then, not at the overdue time, so a set is published at
     about start + 211 us. */
  kSensorBoardSetDoneUs = kSensorBoardSetAOffUs + 2
};
_Static_assert(kSensorBoardSetOnCommand + kSensorBoardSetChannels +
                       kSensorBoardSetPipeline ==
                   kSensorBoardSetFrames,
               "set frames: OFF, discard, ON and the two trailing frames");
_Static_assert(kSensorBoardSetLedArr <= 0xffff && kSensorBoardSetLedCnt > 1,
               "TIM17 ARR/CNT");
_Static_assert(kSensorBoardSetMarkerUs >= kSensorBoardSetAOnUs +
                                              kSensorOnSettleUs +
                                              kSensorBoardSetLedDmaUs,
               "ON marker before the settle of group A");
_Static_assert(kSensorBoardSetMarkerUs + kSensorBoardSetMarkerGuardUs <
                   kSensorBoardSetBOffUs,
               "ON marker window");
_Static_assert(kSensorBoardSetMarkerGuardUs >=
                   kSensorBoardSetMarkerConvUs + kSensorBoardSetMarkerMarginUs,
               "an ON marker started past the guard converts before B off");
_Static_assert((int)kSensorBoardSetOverdueUs < (int)kSensorBoardPulseCapUs,
               "overdue before the forced release");
#if HUIYA_SENSOR_SPI_DIV == 2
_Static_assert(kSensorBoardSetBOnUs * 1000 - kSensorBoardSetOffEndNs >=
                   kSensorBoardSetMarginUs * 1000,
               "last OFF sample to the first LED on below 8 us");
_Static_assert(kSensorBoardSetBOffUs * 1000 - kSensorBoardSetLengthNs >=
                   kSensorBoardSetMarginUs * 1000,
               "EOT to the first LED off below 8 us");
_Static_assert(kSensorBoardSetOnTrackNs - kSensorBoardSetAOnUs * 1000 >=
                   (kSensorOnSettleUs + kSensorBoardSetLedDmaUs) * 1000,
               "ON settle (from group A plus the LED DMA) too short");
_Static_assert(kSensorBoardSetOffEndNs == 34880 &&
                   kSensorBoardSetOnTrackNs == 166784 &&
                   kSensorBoardSetLengthNs == 199552 &&
                   kSensorBoardSetCenterNs == 183648,
               "set timing table");
#endif
/* Why a set is invalid (SensorBoardSet.cause). Invalid sets are discarded
   and counted; none of them stops anything. */
enum {
  kSensorBoardSetSpiError = 1U << 0,  // OVR, MODF, UDR, TIFRE
  kSensorBoardSetDmaError = 1U << 1,  // DMA2 S1/S3/S6/S7, DMA1 S0/S1, ADC OVR
  kSensorBoardSetTagError = 1U << 2,  // a channel tag that did not match
  // Never set (the length is recorded only); the bit keeps
  // its place so the later cause bits and Sensor.causes do not move.
  kSensorBoardSetLength = 1U << 3,
  kSensorBoardSetMarkerLate = 1U << 4,     // ON marker too close to the off
  kSensorBoardSetMarkerMissing = 1U << 5,  // a marker ADC did not complete
  kSensorBoardSetSuspect = 1U << 6,        // the first set after a cut
  kSensorBoardSetTimeout = 1U << 7,        // not complete when overdue
  // Causes that count toward SpiRecover (pass `failed` to the release).
  kSensorBoardSetRecoverCauses =
      kSensorBoardSetSpiError | kSensorBoardSetDmaError |
      kSensorBoardSetTagError | kSensorBoardSetTimeout
};
// The set as sensor.c sees it (sensor.h): the same fields.
typedef SensorSet SensorBoardSet;
/* Set counters, SWD-readable (`swd_peek.py gSensorBoardSetCounters`).
   Offsets (bytes): started 0, refused_busy 4, refused_permit 8,
   refused_settle 12, refused_not_ready 16, start_aborted 20, valid 24,
   invalid 28, marker_late 32, marker_missing 36, length 40, timeout 44,
   forced_releases 48, max_length_cycles 52, length_unmeasured 56,
   length_bins 60..80, marker_eot_late 84, marker_stop_timeouts 88. Append
   only. marker_eot_late: sets whose ON marker conversion was not done at
   the EOT interrupt (also in marker_late).
   marker_stop_timeouts: releases past the LED cap with the marker ADC or
   its streams still not stopped, ended in Error (a fault, retried) rather
   than the flag held. `length` (sets over nominal + 2 us),
   max_length_cycles, length_unmeasured (EOT seen in SR only, the interrupt
   did not run) and length_bins are a record of every polled set that
   completed its transfer: none of them invalidates a set. */
typedef struct {
  uint32_t started, refused_busy, refused_permit, refused_settle;
  uint32_t refused_not_ready, start_aborted, valid, invalid;
  uint32_t marker_late, marker_missing, length, timeout, forced_releases;
  uint32_t max_length_cycles, length_unmeasured;
  uint32_t length_bins[kSensorBoardSetLengthBins];
  uint32_t marker_eot_late, marker_stop_timeouts;
} SensorBoardSetCounters;
extern volatile SensorBoardSetCounters gSensorBoardSetCounters;
/* The one-word "acquiring" flag: taken by the start (or
   SensorBoardTake) with interrupts masked for a few instructions, returned
   only by SensorBoardRelease in sensorTask. */
// controlTask or sensorTask. False: refused (counted), nothing touched.
bool SensorBoardStart(uint32_t permit);
// sensorTask: the flag for battery, pause or recovery (busy check only).
bool SensorBoardTake(void);
// sensorTask: the request number the starts must carry (0: none allowed).
void SensorBoardSetPermit(uint32_t permit);
uint32_t SensorBoardPermit(void);
// The last started set number (never 0, increasing).
uint32_t SensorBoardSetCount(void);
// The flag: 0 free, UINT32_MAX (kSensorHeldTaken) taken, else a set number.
uint32_t SensorBoardHeld(void);
// sensorTask: Busy until the set is complete or overdue; then Done (valid)
// or Error (invalid, cause set), the same result again until the release.
SensorStatus SensorBoardSetPoll(SensorBoardSet* out);
// sensorTask: Busy (flag kept), Done (flag returned, SPI4 idle) or Error
// (flag returned, SPI4 not idle: starts refused until a later release, after
// SensorBoardTake, reads it back idle). `failed`: the set had a cause in
// kSensorBoardSetRecoverCauses (3 in a row reset SPI4 and DMA2).
SensorStatus SensorBoardRelease(bool failed);
// sensorTask, flag held and no set running: ADC1 channel 16.
bool SensorBoardBatteryStart(void);
SensorStatus SensorBoardBatteryPoll(uint16_t* out);
/* Interrupt bodies (freertos.c calls them). SPI4 (NVIC 6): masks its own NVIC
   line, records the EOT time; true: wake sensorTask. TIM5 (NVIC 5): starts
   the ON marker ADC or marks the set MarkerLate/MarkerMissing. */
bool SensorBoardSpiIrq(void);
void SensorBoardMarkerIrq(void);
#endif
