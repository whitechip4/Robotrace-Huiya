#include "uart_session.h"

#include <inttypes.h>
#include <stdio.h>
#include <string.h>

static const uint32_t kLeaseMs = 30000;
void UartSessionInit(UartSession* state, uint64_t boot) {
  if (state != NULL) {
    *state = (UartSession){.boot = boot};
  }
}
void UartSessionExpire(UartSession* state, uint32_t now_ms) {
  if (state != NULL && state->active && now_ms - state->last_ms >= kLeaseMs) {
    state->active = false;
    state->session = 0;
    state->have_cache = false;
    ++state->epoch;
  }
}
static bool Reply(UartSession* s, const UartFrame* request, uint32_t session,
                  const char* text, uint8_t* wire, size_t capacity,
                  size_t* length) {
  const UartFrame response = {.session = session,
                              .request = request->request,
                              .payload = (const uint8_t*)text,
                              .length = strlen(text),
                              .kind = kUartResponse};
  (void)s;
  return UartFrameEncode(&response, wire, capacity, length);
}
static bool HelloSyntax(const UartFrame* request) {
  if (request->length != 22 || memcmp(request->payload, "HELLO ", 6) != 0) {
    return false;
  }
  for (size_t i = 6; i < 22; ++i) {
    const uint8_t c = request->payload[i];
    if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F'))) {
      return false;
    }
  }
  return true;
}
bool UartSessionProcess(UartSession* s, const UartFrame* r, uint32_t now_ms,
                        UartDispatch dispatch, void* context, uint8_t* wire,
                        size_t capacity, size_t* length) {
  if (length == NULL) {
    return false;
  }
  *length = 0;
  if (s == NULL || r == NULL || wire == NULL || capacity < kUartWireCapacity ||
      r->kind != kUartCommand || r->length > kUartPayloadCapacity ||
      (r->length != 0 && r->payload == NULL)) {
    return false;
  }
  UartSessionExpire(s, now_ms);
  const bool hello = r->length >= 5 && memcmp(r->payload, "HELLO", 5) == 0 &&
                     (r->length == 5 || r->payload[5] <= ' ');
  if (hello) {
    if (r->session != 0 || r->request != 1) {
      return Reply(s, r, r->session, "ERR SESSION", wire, capacity, length);
    }
    if (!HelloSyntax(r)) {
      return Reply(s, r, 0, "ERR SYNTAX", wire, capacity, length);
    }
    if (!s->active || memcmp(s->nonce, r->payload + 6, 16) != 0) {
      if (s->allocated == UINT32_MAX) {
        return Reply(s, r, 0, "ERR SIZE", wire, capacity, length);
      }
      s->session = ++s->allocated;
      s->active = true;
      s->have_cache = false;
      s->last_request = 1;
      memcpy(s->nonce, r->payload + 6, 16);
      s->nonce[16] = '\0';
      ++s->epoch;
    }
    s->last_ms = now_ms;
    char text[96];
    (void)snprintf(text, sizeof(text),
                   "OK HELLO %" PRIu32 " %08" PRIX32 "%08" PRIX32 " %s",
                   s->session, (uint32_t)(s->boot >> 32), (uint32_t)s->boot,
                   s->nonce);
    return Reply(s, r, s->session, text, wire, capacity, length);
  }
  if (!s->active || r->session == 0 || r->request == 0 ||
      r->session != s->session) {
    return Reply(s, r, r->session, "ERR SESSION", wire, capacity, length);
  }
  if (s->have_cache && r->request == s->last_request) {
    if (r->length != s->command_length ||
        (r->length != 0 &&
         memcmp(r->payload, s->last_command, r->length) != 0)) {
      return Reply(s, r, r->session, "ERR ID_REUSE", wire, capacity, length);
    }
    memcpy(wire, s->cached, s->cached_length);
    *length = s->cached_length;
    s->last_ms = now_ms;
    return true;
  }
  if (s->last_request == UINT32_MAX || r->request != s->last_request + 1U) {
    return Reply(s, r, r->session, "ERR SEQUENCE", wire, capacity, length);
  }
  uint8_t kind = kUartResponse;
  size_t payload_length = 0;
  if (dispatch != NULL) {
    dispatch(context, r->payload, r->length, now_ms, &kind, s->response,
             &payload_length);
  } else {
    memcpy(s->response, "ERR UNSUPPORTED", 15);
    payload_length = 15;
  }
  // The built-in dispatcher reserves/formats a bounded reply before mutation.
  // A broken external dispatcher is an owner-contract violation, not RX data.
  if (payload_length > kUartPayloadCapacity ||
      (kind != kUartResponse && kind != kUartReadData)) {
    memcpy(s->response, "ERR INTERNAL", 12);
    payload_length = 12;
    kind = kUartResponse;
  }
  const UartFrame response = {.session = s->session,
                              .request = r->request,
                              .payload = s->response,
                              .length = payload_length,
                              .kind = kind};
  if (!UartFrameEncode(&response, s->cached, sizeof(s->cached),
                       &s->cached_length)) {
    return false;
  }
  if (r->length != 0) {
    memcpy(s->last_command, r->payload, r->length);
  }
  s->command_length = r->length;
  s->last_request = r->request;
  s->have_cache = true;
  s->last_ms = now_ms;
  memcpy(wire, s->cached, s->cached_length);
  *length = s->cached_length;
  return true;
}
