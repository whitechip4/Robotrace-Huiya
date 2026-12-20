// The MCU primitives of the route store's Bank 2 adapter. Implemented in param_flash_board.c, which owns the
// one Flash maintenance window, so a Bank 2 operation and a parameter (Bank 1)
// operation never overlap. Both share these rules:
//   - one operation (a sector CRC scan, a sector erase, or one program of at
//     most 480 bytes = 30 Flash words) per masked window: PRIMASK set, D-cache
//     cleaned and disabled, the ITCM routine runs, the I-cache is invalidated
//     after an erase or program, the D-cache is re-enabled (and invalidated);
//   - outputs off only, never from an interrupt, a busy controller resets
//     the MCU rather than returning to Flash;
//   - error flags: lone read errors are cleared, anything else refuses.
// They differ in what must be stopped: a parameter erase or program waits for
// the peripherals stopped (ParamFlashBoardSetMaintenance: UART, sensors, IMU,
// OLED quiet), a Bank 2 operation only needs Bank 2 held and does not wait.
// The sensors keep running during a store, and each erase masks interrupts
// for up to 2.2 ms. Whether a store waits for the peripherals stopped too is
// decided in. The hold is refused while that maintenance window is open.
// A read is not masked: it runs only while Bank 2 is held and idle, after
// the D-cache lines of its range are invalidated, and reads the array the
// adapter scanned before (route_store_flash.c refuses an unscanned sector).
// After the read, an ECC flag on Bank 2 (ParamFlashBoardReadEccErrors) fails
// it and is cleared, so it cannot refuse later operations on both banks.
// Bank 2 is held from RouteStoreFlashOpen to RouteStoreFlashClose; while it is
// held, the raw catalog read of object 2 and the UART Flash window answer BUSY
// (ParamFlashBoardReadRaw, uart_runtime.c), and the hold is refused while
// another maintenance window is open. Not called by any image yet.
#ifndef HUIYA_CORE_INC_ROUTE_STORE_BOARD_H_
#define HUIYA_CORE_INC_ROUTE_STORE_BOARD_H_

#include <stdbool.h>

#include "route_store_flash.h"

RouteStoreFlashOps RouteStoreBoardOps(void);
// Bank 2 is held by the route store.
bool RouteStoreBoardHeld(void);
// TIM1 and TIM8 main outputs and DRV_INL_EN are off: the condition every
// erase and program checks (the caller's outputs_off for the job).
bool RouteStoreBoardOutputsOff(void);

#endif  // HUIYA_CORE_INC_ROUTE_STORE_BOARD_H_
