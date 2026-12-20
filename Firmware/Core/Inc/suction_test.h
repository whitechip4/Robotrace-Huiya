#ifndef HUIYA_CORE_INC_SUCTION_TEST_H_
#define HUIYA_CORE_INC_SUCTION_TEST_H_

#include <stdint.h>

typedef struct {
  uint32_t tick_ms;
  uint32_t pressed;
  uint32_t armed;
  uint32_t running;
  uint32_t fault;
  uint32_t frequency_hz;
  uint32_t duty_percent;
} SuctionTestStatus;
extern volatile SuctionTestStatus gSuctionTestStatus;
_Noreturn void SuctionTestRun(void);
_Noreturn void SuctionTestFaultStop(void);

#endif  // HUIYA_CORE_INC_SUCTION_TEST_H_
