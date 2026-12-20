#include "uart_frame.h"

#include <string.h>

#include "crc32.h"

static const uint32_t kPartialTimeoutUs = 250000;
static const uint8_t kKindMask =
    (1u << kUartCommand) | (1u << kUartResponse) | (1u << kUartReadData);

uint32_t UartCrcUpdate(uint32_t state, const uint8_t* data, size_t length) {
  return Crc32Update(state, data, length);
}
uint32_t UartCrc(const uint8_t* data, size_t length) {
  return Crc32(data, length);
}
static void Put32(uint8_t* p, uint32_t value) {
  for (unsigned i = 0; i < 4; ++i) {
    p[i] = (uint8_t)(value >> (i * 8));
  }
}
static uint32_t Get32(const uint8_t* p) {
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) |
         ((uint32_t)p[3] << 24);
}
typedef struct {
  uint8_t* bytes;
  size_t capacity, used, code_at;
  uint8_t code;
} Encoder;
static bool EncodeByte(Encoder* e, uint8_t byte) {
  if (e->used >= e->capacity) {
    return false;
  }
  if (byte == 0) {
    e->bytes[e->code_at] = e->code;
    e->code_at = e->used++;
    e->code = 1;
  } else {
    e->bytes[e->used++] = byte;
    ++e->code;
    if (e->code == UINT8_MAX) {
      e->bytes[e->code_at] = e->code;
      if (e->used >= e->capacity) {
        return false;
      }
      e->code_at = e->used++;
      e->code = 1;
    }
  }
  return true;
}
bool UartFrameEncode(const UartFrame* frame, uint8_t* wire, size_t capacity,
                     size_t* length) {
  if (length == NULL) {
    return false;
  }
  *length = 0;
  if (frame == NULL || wire == NULL || capacity < 2 ||
      frame->length > kUartPayloadCapacity ||
      (frame->length != 0 && frame->payload == NULL) ||
      frame->kind < kUartCommand || frame->kind > kUartReadData) {
    return false;
  }
  uint8_t header[16] = {0x48, 0x59, 1, frame->kind};
  Put32(header + 4, frame->session);
  Put32(header + 8, frame->request);
  header[12] = (uint8_t)frame->length;
  header[13] = (uint8_t)(frame->length >> 8);
  uint32_t crc = UartCrcUpdate(UINT32_MAX, header, sizeof(header));
  crc = UartCrcUpdate(crc, frame->payload, frame->length) ^ UINT32_MAX;
  uint8_t checksum[4];
  Put32(checksum, crc);
  Encoder e = {.bytes = wire, .capacity = capacity - 1, .used = 1, .code = 1};
  for (size_t i = 0; i < sizeof(header); ++i) {
    if (!EncodeByte(&e, header[i])) {
      return false;
    }
  }
  for (size_t i = 0; i < frame->length; ++i) {
    if (!EncodeByte(&e, frame->payload[i])) {
      return false;
    }
  }
  for (size_t i = 0; i < sizeof(checksum); ++i) {
    if (!EncodeByte(&e, checksum[i])) {
      return false;
    }
  }
  wire[e.code_at] = e.code;
  wire[e.used++] = 0;
  *length = e.used;
  return true;
}
static void ClearPartial(UartReceiver* r) {
  r->length = r->encoded_length = 0;
  r->remaining = 0;
  r->have_code = r->insert_zero = r->have_byte = false;
}
bool UartReceiverInit(UartReceiver* r, uint8_t kinds) {
  if (r == NULL || kinds == 0 || (kinds & (uint8_t)~kKindMask) != 0) {
    return false;
  }
  *r = (UartReceiver){.kinds = kinds};
  return true;
}
void UartReceiverExpire(UartReceiver* r, uint32_t now_us) {
  if (r != NULL && r->have_byte &&
      now_us - r->last_byte_us >= kPartialTimeoutUs) {
    ++r->stats.timeout;
    ClearPartial(r);
    r->synchronized = false;
  }
}
static bool Append(UartReceiver* r, uint8_t byte) {
  if (r->length == kUartRawCapacity) {
    ++r->stats.overflow;
    ClearPartial(r);
    r->synchronized = false;
    return false;
  }
  r->raw[r->length++] = byte;
  return true;
}
static bool Decode(UartReceiver* r, UartFrame* frame) {
  if (r->remaining != 0) {
    ++r->stats.cobs;
    return false;
  }
  if (r->length < 20) {
    ++r->stats.size;
    return false;
  }
  const uint8_t* p = r->raw;
  const size_t length = (size_t)p[12] | ((size_t)p[13] << 8);
  if (length > kUartPayloadCapacity || r->length != 20 + length) {
    ++r->stats.size;
    return false;
  }
  if (p[0] != 0x48 || p[1] != 0x59 || p[2] != 1 || p[14] != 0 || p[15] != 0 ||
      p[3] < kUartCommand || p[3] > kUartReadData) {
    ++r->stats.header;
    return false;
  }
  if (Get32(p + 16 + length) != UartCrc(p, 16 + length)) {
    ++r->stats.crc;
    return false;
  }
  if ((r->kinds & (1u << p[3])) == 0) {
    ++r->stats.direction;
    return false;
  }
  *frame = (UartFrame){.session = Get32(p + 4),
                       .request = Get32(p + 8),
                       .payload = p + 16,
                       .length = length,
                       .kind = p[3]};
  ++r->stats.frames;
  return true;
}
bool UartReceiverByte(UartReceiver* r, uint8_t byte, uint32_t now_us,
                      UartFrame* frame) {
  if (frame == NULL) {
    return false;
  }
  *frame = (UartFrame){0};
  if (r == NULL || r->kinds == 0) {
    return false;
  }
  UartReceiverExpire(r, now_us);
  if (byte == 0) {
    const bool ready = r->synchronized && r->have_code && Decode(r, frame);
    ClearPartial(r);
    r->synchronized = true;
    return ready;
  }
  if (!r->synchronized) {
    return false;
  }
  if (++r->encoded_length > kUartEncodedCapacity) {
    ++r->stats.overflow;
    ClearPartial(r);
    r->synchronized = false;
    return false;
  }
  r->last_byte_us = now_us;
  r->have_byte = true;
  if (r->remaining != 0) {
    --r->remaining;
    (void)Append(r, byte);
    return false;
  }
  if (r->have_code && r->insert_zero && !Append(r, 0)) {
    return false;
  }
  r->remaining = (uint8_t)(byte - 1u);
  r->insert_zero = byte != UINT8_MAX;
  r->have_code = true;
  return false;
}
