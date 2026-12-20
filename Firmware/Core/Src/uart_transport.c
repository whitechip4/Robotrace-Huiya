#include "uart_transport.h"

#include <string.h>
_Static_assert(ATOMIC_INT_LOCK_FREE == 2 && ATOMIC_BOOL_LOCK_FREE == 2,
               "UART try queues require lock-free native atomics");
void UartQueueInit(UartQueue* q) {
  atomic_init(&q->head, 0);
  atomic_init(&q->tail, 0);
  atomic_init(&q->drops, 0);
  atomic_init(&q->writing, false);
}
bool UartQueueTry(UartQueue* q, const uint8_t* data, size_t size) {
  bool expected = false;
  if (!data || !size || size > kUartTransportBytes ||
      !atomic_compare_exchange_strong(&q->writing, &expected, true)) {
    atomic_fetch_add(&q->drops, 1);
    return false;
  }
  const unsigned head = atomic_load_explicit(&q->head, memory_order_relaxed);
  bool okay = head - atomic_load_explicit(&q->tail, memory_order_acquire) <
              kUartTransportSlots;
  if (okay) {
    UartPacket* p = &q->packets[head % kUartTransportSlots];
    memcpy(p->bytes, data, size);
    p->size = size;
    atomic_store_explicit(&q->head, head + 1, memory_order_release);
  } else {
    atomic_fetch_add(&q->drops, 1);
  }
  atomic_store_explicit(&q->writing, false, memory_order_release);
  return okay;
}
const UartPacket* UartQueuePeek(UartQueue* q) {
  const unsigned tail = atomic_load_explicit(&q->tail, memory_order_relaxed);
  return tail == atomic_load_explicit(&q->head, memory_order_acquire)
             ? NULL
             : &q->packets[tail % kUartTransportSlots];
}
void UartQueueRelease(UartQueue* q) {
  if (UartQueuePeek(q)) {
    atomic_fetch_add_explicit(&q->tail, 1, memory_order_release);
  }
}
void UartTransportRxInit(UartTransportRx* rx) {
  UartQueueInit(&rx->queue);
  rx->partial.size = 0;
  rx->errors = 0;
  rx->synchronized = false;
}
void UartTransportRxResync(UartTransportRx* rx) {
  rx->partial.size = 0;
  rx->synchronized = false;
}
void UartTransportRxFault(UartTransportRx* rx) {
  UartTransportRxResync(rx);
  ++rx->errors;
}
bool UartTransportRxByte(UartTransportRx* rx, uint8_t byte) {
  if (!rx->synchronized) {
    if (!byte) {
      rx->synchronized = true;
    }
    return !byte;
  }
  if (rx->partial.size == kUartTransportBytes) {
    UartTransportRxFault(rx);
    if (!byte) {
      rx->synchronized = true;
    }
    return !byte;
  }
  rx->partial.bytes[rx->partial.size++] = byte;
  if (byte) {
    return false;
  }
  if (rx->partial.size > 1) {
    (void)UartQueueTry(&rx->queue, rx->partial.bytes, rx->partial.size);
  }
  rx->partial.size = 0;
  return true;
}
