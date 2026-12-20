#ifndef HUIYA_CORE_INC_UART_TRANSPORT_H_
#define HUIYA_CORE_INC_UART_TRANSPORT_H_
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
enum { kUartTransportBytes = 536, kUartTransportSlots = 4 };
typedef struct {
  uint8_t bytes[kUartTransportBytes];
  size_t size;
} UartPacket;
typedef struct {
  UartPacket packets[kUartTransportSlots];
  atomic_uint head, tail, drops;
  atomic_bool writing;
} UartQueue;
typedef struct {
  UartQueue queue;
  UartPacket partial;
  uint32_t errors;
  bool synchronized;
} UartTransportRx;
// Initialize before publishing. Multiple producers may try; one consumer owns
// Peek/Release. No wait, heap, IRQ masking or register access. Never use a
// queue from NMI. A failed try is an explicit loss, never a control failure.
void UartQueueInit(UartQueue* queue);
bool UartQueueTry(UartQueue* queue, const uint8_t* data, size_t size);
const UartPacket* UartQueuePeek(UartQueue* queue);
void UartQueueRelease(UartQueue* queue);
void UartTransportRxInit(UartTransportRx* rx);
// Establish a delimiter boundary after start/maintenance without an error.
void UartTransportRxResync(UartTransportRx* rx);
// Fault discards the partial frame and ignores bytes through the next 00.
// Already queued complete frames remain available; they precede the fault.
void UartTransportRxFault(UartTransportRx* rx);
// Opaque delimiter framing only: no protocol decode, dispatch or responses.
// Returns true on every delimiter, including discarded/empty frames.
bool UartTransportRxByte(UartTransportRx* rx, uint8_t byte);
#endif
