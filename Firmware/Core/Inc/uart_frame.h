#ifndef HUIYA_CORE_INC_UART_FRAME_H_
#define HUIYA_CORE_INC_UART_FRAME_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
  kUartPayloadCapacity = 512,
  kUartRawCapacity = 532,
  kUartEncodedCapacity = 535,
  kUartWireCapacity = 536,
  kUartCommand = 1,
  kUartResponse = 2,
  kUartReadData = 3
};

typedef struct {
  uint32_t session, request;
  const uint8_t* payload;
  size_t length;
  uint8_t kind;
} UartFrame;

typedef struct {
  uint32_t frames, cobs, size, header, crc, direction, overflow, timeout;
} UartFrameStats;

typedef struct {
  uint8_t raw[kUartRawCapacity];
  UartFrameStats stats;
  size_t length, encoded_length;
  uint32_t last_byte_us;
  uint8_t remaining, kinds;
  bool synchronized, have_code, insert_zero, have_byte;
} UartReceiver;

// CRC-32/ISO-HDLC, state initialized to UINT32_MAX, finish with ^ UINT32_MAX.
// The input must be non-NULL unless length is zero. Supports bounded chunks.
uint32_t UartCrcUpdate(uint32_t state, const uint8_t* data, size_t length);
uint32_t UartCrc(const uint8_t* data, size_t length);

// No heap or raw-frame stack buffer. On failure *length is zero; the caller
// must not publish partially written bytes. Exact wire framing from UART v1.
bool UartFrameEncode(const UartFrame* frame, uint8_t* wire, size_t capacity,
                     size_t* length);

// allowed_kinds is a bit mask: robot RX uses 1u << kUartCommand, host RX uses
// (1u << kUartResponse) | (1u << kUartReadData). Initially discard until 00.
bool UartReceiverInit(UartReceiver* receiver, uint8_t allowed_kinds);
// One byte per call; the owner enforces the UART task's frame/work budget.
// A true result publishes a validated nonowning view into receiver.raw, valid
// until the next byte. Consume/copy it before feeding again. Invalid frames
// never expose a request ID or payload. No callbacks or protocol side effects.
bool UartReceiverByte(UartReceiver* receiver, uint8_t byte, uint32_t now_us,
                      UartFrame* frame);
// Call while idle as well as before feeding. Timed-out partial frames discard
// through the next delimiter. Unsigned elapsed time handles uint32 wrap.
void UartReceiverExpire(UartReceiver* receiver, uint32_t now_us);

#endif  // HUIYA_CORE_INC_UART_FRAME_H_
