#ifndef HUIYA_LINE_CAL_H
#define HUIYA_LINE_CAL_H

#include "sensor.h"

typedef struct {
  int32_t min_span;
  uint32_t min_pairs, max_age_us;
} LineCalConfig;

/* the same extrema, taken also from the pairs with a
   saturated marker point (its own value alone is left out). Used only when the
   pairs complete on all 20 channels do not make a calibration. Needed only from
   LineCalBegin to the operator's choice, so a calibration does not hold it. */
typedef struct {
  int16_t black_delta[kSensorChannels], white_delta[kSensorChannels];
  uint32_t pair_count, valid_count, last_generation;
  uint32_t last_us;  // completed_us of the last pair taken here.
  bool have_generation;
  uint32_t marker_count[4];  // Unsaturated values of CI, CO, GI, GO.
  // Pairs each has been saturated without a break up to now, in this capture.
  uint32_t marker_saturated[4];
} LineCalPartial;

/* RAM-only extrema for all 20 channels: line[0..15], CI, CO, GI, GO.
   Span validity does not establish that the operator covered black and white.
 */
typedef struct {
  LineCalConfig config;
  int32_t black_delta[kSensorChannels], white_delta[kSensorChannels];
  uint32_t pair_count, rejected_count, valid_count;
  uint32_t begun_us, last_generation;
  bool active, ready, have_generation;
  // marker points (bit 0..3 = CI, CO, GI, GO) the
  // operator chose to run without. They always read 0 (no reaction).
  uint8_t missing_mask;
  // Both points of a side were low and the operator went on: read with
  // typical_span over the measured floor. The measured extrema are kept.
  uint8_t typical_mask;
  // Of those, the points that never gave an unsaturated value.
  uint8_t unseen_mask;
  int32_t typical_span;
} LineCal;

typedef struct {
  uint32_t marker_span[4];  // CI, CO, GI, GO, raw ADC counts.
  uint32_t line_median_x2;
  uint8_t missing_mask;  // Points the runs go without, same bit order.
  uint8_t typical_mask;  // Points read with the other points' span.
} LineCalSummary;

bool LineCalSummarize(const LineCal* cal, LineCalSummary* summary);
bool LineCalInit(LineCal*, const LineCalConfig*);
void LineCalBegin(LineCal*, LineCalPartial*, uint32_t now_us);
/* True when the extrema took the pair: all 20 channels unsaturated, as without
. The partial extrema keep their own last_us. */
bool LineCalPush(LineCal*, LineCalPartial*, const SensorPair*, uint32_t now_us);
/* Ready from the complete pairs alone, as without. */
bool LineCalFinish(LineCal*);
void LineCalCancel(LineCal*);
/* for the notice only; neither refuses anything.
   Low channels, bit 0..19 in channel order: a span below min_span or below
   half the median of the 16 line channels, or a marker point saturated in the
   last min_pairs pairs or (partial extrema) with fewer than min_pairs
   unsaturated values. When the complete pairs do not make a calibration and no
   channel is low, the marker points that were saturated. 0 without a pair. */
uint32_t LineCalLowMask(const LineCal*, const LineCalPartial*);
/* Enough pairs and every line[0..15] span at least min_span: the line can be
   followed whatever the four marker points read. */
bool LineCalLineUsable(const LineCal*, const LineCalPartial*);
/* Of the low marker points (bit 0..3 = CI, CO, GI, GO), those a "go on" reads
   with a typical span because their partner on the same side is low too. They
   are never left out together: the side could not be read. A point without a
   single unsaturated value is left out when its low partner has some. */
uint8_t LineCalTypicalMask(const LineCal*, const LineCalPartial*);
/* Finishes, also after a LineCalFinish that did not become ready, with the
   operator's "go on": a low marker point is missing when its partner is good;
   when both of a side are low, both take the median span of the good marker
   points (the same parts; the line's median when none is good). Takes the
   partial extrema when the complete pairs do not make a calibration. False when
   the line is not usable. */
bool LineCalAcceptLow(LineCal*, const LineCalPartial*);
/* Output remains untouched on failure. Freshness is checked by the caller
   during operation; this function checks completed calibration and raw range.
 */
bool LineCalNormalize(const LineCal*, const SensorPair*,
                      float output[kSensorChannels]);
/* Selected line presence, not physical reflectance. White line is the default;
   black line maps all 20 calibrated channels (including markers) to
   1-reflection. Uncalibrated/raw inputs fail and are never inverted.
   A missing marker point is 0 with either line color. */
bool LineCalLineStrength(const LineCal*, const SensorPair*, bool black_line,
                         float output[kSensorChannels]);
/* LineCalLineStrength of the four dedicated marker
   points alone (CI, CO, GI, GO): a line channel at the rail does not touch
   them. False, output untouched, without a calibration or with one of the
   four at the rail (a point the calibration leaves out is 0, as there).
: a point whose ON alone is at the rail, with a lower
   bound (ON - OFF) at or above on_threshold of its calibration, is white (1):
   the markers only ask "reflection >= on_threshold", and that bound settles
   it. on_threshold is the marker's own (kRunMarkerConfig.on_threshold).
   Its OFF at the rail, or a lower bound below on_threshold, has no value. */
bool LineCalMarkerStrength(const LineCal*, const SensorPair*, bool black_line,
                           float on_threshold, float output[4]);
#endif
