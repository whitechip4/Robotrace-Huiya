#ifndef HUIYA_CORE_INC_UART_SESSION_H_
#define HUIYA_CORE_INC_UART_SESSION_H_

#include "uart_frame.h"

typedef void (*UartDispatch)(void* context, const uint8_t* command,
                             size_t length, uint32_t now_ms, uint8_t* kind,
                             uint8_t* response, size_t* response_length);
typedef struct {
  uint64_t boot;
  uint32_t session, allocated, last_request, last_ms, epoch;
  uint8_t last_command[kUartPayloadCapacity];
  uint8_t response[kUartPayloadCapacity];
  uint8_t cached[kUartWireCapacity];
  size_t command_length, cached_length;
  char nonce[17];
  bool active, have_cache;
} UartSession;

// boot must be the64 hardware-RNG bits sampled by the owner once per boot.
// No entropy is invented in this pure protocol module. Single serialized owner.
void UartSessionInit(UartSession* state, uint64_t boot);
// Expiration releases session identity/cache; epoch changes notify the service
// to close read handles. Accepted operations live outside the session.
void UartSessionExpire(UartSession* state, uint32_t now_ms);
// Input is already transport-validated. A complete536B output reservation must
// exist before dispatch can mutate anything. false means silent discard and
// *length=0. Dispatcher must return<=512B and kind2/3 in the supplied buffer.
// Encoded responses are cached before publication; exact retries never
// dispatch.
bool UartSessionProcess(UartSession* state, const UartFrame* request,
                        uint32_t now_ms, UartDispatch dispatch, void* context,
                        uint8_t* wire, size_t capacity, size_t* length);

#endif  // HUIYA_CORE_INC_UART_SESSION_H_
