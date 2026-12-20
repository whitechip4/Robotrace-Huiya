#ifndef HUIYA_CORE_INC_FOC_CASES_H_
#define HUIYA_CORE_INC_FOC_CASES_H_

#include "foc.h"

// Profile-only corpus: explicitly link foc_cases.c in tests/profile builds.
// Preparation and checking MUST remain outside the measured FocStep interval.
typedef struct {
  Foc state;
  FocInput input;
  uint64_t now_us;
  FocFault expected_fault;
  bool expected_enabled;
  int8_t expected_saturated;  // -1: either, 0: false, 1: true.
  const char* label;          // Stable family; index identifies the exact case.
} FocCase;

uint32_t FocCaseCount(void);
bool FocCasePrepare(uint32_t index, FocCase* result);
bool FocCaseCheck(const FocCase* test, bool returned, const FocOutput* output);

#endif  // HUIYA_CORE_INC_FOC_CASES_H_
