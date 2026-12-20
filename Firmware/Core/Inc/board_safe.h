#ifndef HUIYA_BOARD_SAFE_H_
#define HUIYA_BOARD_SAFE_H_

/* Destructive minimal stop, including before peripheral initialization.
 * Returns with interrupts masked and DMA1/2 configurations discarded.
 * Fatal callers must park; only an explicit fresh boot initialization may
 * reconfigure peripherals and unmask interrupts. No automatic restart. */
void BoardSafeStop(void);

#endif
