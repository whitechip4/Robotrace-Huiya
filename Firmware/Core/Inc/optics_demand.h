#ifndef HUIYA_CORE_INC_OPTICS_DEMAND_H_
#define HUIYA_CORE_INC_OPTICS_DEMAND_H_
#include <stdbool.h>
#include <stdint.h>

#include "sensor.h"
/* Who wants the optical pairs, and which pairs belong to that want.
   Portable; the sensor task owns it.

   Each consumer names its demand by a session number, 0 for none: the UI
   (a new number each time a screen starts to want the pairs) and a run that
   reads the pairs, of either image ("T:Line", and the runs of the normal
   image; a new number for each run armed, run_input_board.h). A change of
   either session is an edge, also when the demand as a whole stays on (one
   consumer hands over to another within a pass): the pairs and anything
   derived from them so far are dropped, the next request is due at once,
   and a pair still in progress for the old demand is aborted (outside a
   motor-exclusive window, whose quiesce stops the pair itself). Only pairs
   requested after the latest edge (generation past the sensor generation at
   that edge) are taken, and only while demanded: a pair that completes
   late, for an old demand, across a motor pause, never reaches a
   consumer. */
typedef struct {
  bool enabled;       // Some consumer wants the pairs now.
  uint32_t ui, run;   // The sessions last seen; 0 none.
  uint32_t demands;   // Times a demand began (also a hand-over).
  uint32_t floor;     // Sensor generation at the latest edge.
} OpticsDemand;
typedef struct {
  bool changed;  // An edge: drop the pairs, request again at once.
  bool abort;    // End the pair in progress (SensorAbort).
} OpticsDemandEdge;
OpticsDemandEdge OpticsDemandStep(OpticsDemand* d, uint32_t ui_session,
                                  uint32_t run_session, bool exclusive,
                                  bool sensor_ready,
                                  uint32_t sensor_generation);
/* Acquisition resumes after a motor-exclusive pause: pairs from before it
   are not taken. */
void OpticsDemandRebase(OpticsDemand* d, uint32_t sensor_generation);
// A completed pair may be used: demanded, and requested after the latest
// edge (generations compared modulo 2^32).
bool OpticsDemandTakes(const OpticsDemand* d, uint32_t pair_generation);

/* The single owner of the optical period: the 1 ms timing
   while a run wants the pairs, the slow one otherwise. Called every pass
   after SensorPoll and before any request. The timing changes only between
   pairs (SensorSetTiming refuses outside kSensorIdle): a fault keeps both the
   old timing and the ban on requests, so a pending return to the slow timing
   applies on the first pass after the recovery, before the next pair is
   asked for. */
typedef struct {
  uint32_t period_us, pulse_max_us;
} OpticsTiming;
void OpticsDemandTiming(Sensor* s, bool fast, OpticsTiming slow,
                        OpticsTiming fast_timing);
/* Just before a request, with the run's session read again (the run may have
   ended since the pass began): a pair is started only for the demand of this
   pass (the UI's, or the run's own session), and never at a fast timing no
   run wants any longer. */
bool OpticsDemandRequestAllowed(const OpticsDemand* d, uint32_t run_session,
                                bool fast_timing_held);
/* Just before a taken pair is published, with the run's session read again:
   only while the run's session is still the one this pass
   saw. A run armed (or ended) since then sets its mailbox floor first; a
   pair of the older demand published after it would look like the run's
   own. The pair is dropped; the next pass sees the edge. */
bool OpticsDemandPublishAllowed(const OpticsDemand* d, uint32_t run_session);
#endif  // HUIYA_CORE_INC_OPTICS_DEMAND_H_
