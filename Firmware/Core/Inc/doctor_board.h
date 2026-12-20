// doctorTask: 2 ms, CMSIS Normal. Reads the published motor
// and runtime status and feeds doctor.c. It stops a run on the run time, the
// ground command and the battery, and renews the lease FOC needs to keep
// driving. The UI reads fatal_mask. Read gDoctorBoard over SWD
// (Software/tools/foc_timeline.py doctor).
#ifndef HUIYA_CORE_INC_DOCTOR_BOARD_H_
#define HUIYA_CORE_INC_DOCTOR_BOARD_H_
#include <stdbool.h>
#include <stdint.h>

#include "doctor.h"

typedef struct {
  DoctorStatus doctor;
  uint32_t period_max_us;   // Start to start of the task; the reflection time
                            // of a future stop is this plus 1 ms plus one FOC.
  uint32_t period_min_us;
  uint32_t late;            // Missed releases.
  uint32_t exec_max_us;     // One step, including preemption.
  uint32_t stack_free_words;
} DoctorBoardStatus;
extern volatile DoctorBoardStatus gDoctorBoard;

// Creates the task. Without it no run lasts longer than the lease.
bool DoctorBoardInit(void);
#endif  // HUIYA_CORE_INC_DOCTOR_BOARD_H_
