#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
class Recorder {
 public:
  uint64_t generation = 1, total = 0, overwritten = 0, skipped = 0;
  uint32_t errors = 0, gaps = 0, firstMs = 0, lastMs = 0;
  uint32_t fifoOverruns = 0, bufferFull = 0, frameErrors = 0, parityErrors = 0;
  uint32_t bridgeOverflows = 0, socketErrors = 0;
  uint32_t eventQueueFull = 0;
  bool recording = true;
  void init(uint8_t* memory, size_t capacity) {
    memory_ = memory;
    capacity_ = memory ? capacity : 0;
    recording = available();
  }
  bool available() const { return memory_ != nullptr; }
  size_t capacity() const { return capacity_; }
  size_t retained() const { return retained_; }
  void append(const uint8_t* data, size_t length, uint32_t now) {
    if (!recording || !available()) {
      skipped += length;
      return;
    }
    if (!total) firstMs = now;
    lastMs = now;
    for (size_t i = 0; i < length; ++i) {
      memory_[(head_ + retained_) % capacity_] = data[i];
      if (retained_ == capacity_) {
        head_ = (head_ + 1) % capacity_;
        ++overwritten;
      } else
        ++retained_;
      ++total;
    }
  }
  bool start() {
    if (!available() || generation == UINT64_MAX) return false;
    ++generation;
    head_ = retained_ = 0;
    total = overwritten = skipped = 0;
    errors = gaps = firstMs = lastMs = 0;
    fifoOverruns = bufferFull = frameErrors = parityErrors = 0;
    bridgeOverflows = socketErrors = 0;
    eventQueueFull = 0;
    recording = true;
    return true;
  }
  bool read(uint64_t gen, size_t offset, size_t length, uint8_t* target) const {
    if (!available() || recording || gen != generation || offset > retained_ ||
        length > retained_ - offset)
      return false;
    for (size_t i = 0; i < length; ++i)
      target[i] = memory_[(head_ + offset + i) % capacity_];
    return true;
  }

 private:
  uint8_t* memory_ = nullptr;
  size_t capacity_ = 0, head_ = 0, retained_ = 0;
};
inline uint32_t captureCrc32(const uint8_t* data, size_t n) {
  uint32_t crc = 0xffffffff;
  for (size_t i = 0; i < n; ++i) {
    crc ^= data[i];
    for (int j = 0; j < 8; ++j) crc = (crc >> 1) ^ ((crc & 1) ? 0xedb88320 : 0);
  }
  return crc ^ 0xffffffff;
}
