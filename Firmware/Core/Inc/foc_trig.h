#ifndef HUIYA_CORE_INC_FOC_TRIG_H_
#define HUIYA_CORE_INC_FOC_TRIG_H_

#include <stdint.h>

// Linear interpolation of a 2048-segment float sine table in const ROM (8196
// bytes). Cosine shares the interpolation fraction with a quarter-turn offset.
// For finite |angle| <= 2*pi (float 6.28318530718f), observed absolute error
// versus libm is tested <=2e-6. Other inputs retain full-domain libm behavior.
// No fast-math, allocation, mutable state or I/O. Output pointers must be valid.
void FocTrigSinCos(float angle, float* sine, float* cosine);
// The same table for an integer angle: one turn is 2^32, the upper 11 bits
// index the table and the rest interpolate. No reduction, no sign handling.
void FocTrigSinCosTurn(uint32_t turn, float* sine, float* cosine);

#endif  // HUIYA_CORE_INC_FOC_TRIG_H_
