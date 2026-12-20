// The line sensor geometry and the primary steering coefficients in one place,
// shared by the robot and the Simulator. The values
// are the Course Lab's, unchanged. The black/white deltas here are the
// simulator's ideal scene; the robot replaces them with the operator's line
// calibration when a "T:Line" run is requested.
#ifndef HUIYA_CORE_INC_LINE_CONFIG_H_
#define HUIYA_CORE_INC_LINE_CONFIG_H_
#include "line_steer.h"

extern const LineProcessConfig kLineSensorConfig;
// track.process equals kLineSensorConfig.
extern const LineSteerConfig kLineSteerConfig;
#endif  // HUIYA_CORE_INC_LINE_CONFIG_H_
