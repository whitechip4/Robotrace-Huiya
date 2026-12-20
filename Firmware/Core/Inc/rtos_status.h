#ifndef HUIYA_RTOS_STATUS_H
#define HUIYA_RTOS_STATUS_H

#include <stdint.h>

/* RTOS call failures that the tasks and the sensor wake absorb instead of
 * stopping the robot. Record only: nothing
 * reads them to stop, refuse or latch. Since power-on; every underlying
 * counter has one writer (wait_errors is the sum of one per task,
 * sensor_notify_failures the sum of one per interrupt).
 * control_late, background_late: a periodic task released after its deadline
 *   (it blocked one period and resynchronized).
 * sensor_notify_failures: TIM7, SPI3 or TIM12 could not notify the sensor
 *   task; the task still runs at its 3-tick wait bound.
 * wait_errors: any other error returned by a task's delay or flag wait, in
 *   practice osErrorISR (the task waited with PRIMASK or BASEPRI masked). The
 *   task clears the mask, blocks one period or tick and goes on. */
typedef struct {
  uint32_t control_late, background_late, sensor_notify_failures, wait_errors;
} RtosStatus;

void RtosStatusRead(RtosStatus* out);

/* taskENTER_CRITICAL / taskEXIT_CRITICAL for application tasks, with a count
 * of the sections still open. A task that waits with one left open (a leak)
 * gets osErrorISR; the wait-error branch closes them, so the port's nesting
 * returns to 0 and the task really blocks. */
void RtosCriticalEnter(void);
void RtosCriticalExit(void);

#endif
