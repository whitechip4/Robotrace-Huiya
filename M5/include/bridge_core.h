#pragma once
#include <stddef.h>
#include <stdint.h>
#include <string.h>
template <size_t N>
class ByteQueue {
 public:
  size_t size() const { return count_; }
  size_t free() const { return N - count_; }
  void clear() { head_ = count_ = 0; }
  bool push(uint8_t value) {
    if (count_ == N) return false;
    bytes_[(head_ + count_) % N] = value;
    ++count_;
    return true;
  }
  size_t contiguous() const { return count_ < N - head_ ? count_ : N - head_; }
  const uint8_t* data() const { return bytes_ + head_; }
  void consume(size_t n) {
    if (n > count_) n = count_;
    head_ = (head_ + n) % N;
    count_ -= n;
  }

 private:
  uint8_t bytes_[N]{};
  size_t head_ = 0, count_ = 0;
};
class AuthLine {
 public:
  // Return 0 pending, 1 accepted, -1 rejected. Consumes only the handshake.
  int feed(uint8_t value, const char* token) {
    if (value == '\n') {
      if (used_ != 71 || memcmp(line_, "HUIYA1 ", 7) != 0) return -1;
      unsigned diff = 0;
      for (size_t i = 0; i < 64; ++i)
        diff |= static_cast<unsigned char>(line_[7 + i] ^ token[i]);
      return diff ? -1 : 1;
    }
    if (used_ == sizeof(line_)) return -1;
    line_[used_++] = static_cast<char>(value);
    return 0;
  }
  void clear() { used_ = 0; }

 private:
  char line_[71]{};
  size_t used_ = 0;
};
