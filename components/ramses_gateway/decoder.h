#pragma once

// Finds RAMSES II frames in the byte stream from the radio UART.
//
// In asynchronous serial mode the CC1101 outputs demodulated bits all the
// time (noise when nobody transmits). The ESP UART turns them into bytes; a
// frame starts after the sync/header bytes 00 33 55 53 and ends with the
// trailer 0x35. In between, every byte is a Manchester-coded nibble.

#include "message.h"

#include <cstdint>

namespace esphome {
namespace ramses_gateway {

class Decoder {
 public:
  enum class Result : uint8_t {
    NONE,     // nothing happened
    SYNC,     // frame start detected: sample RSSI now, the sender is on air
    MESSAGE,  // complete, valid message available in msg()
    ERROR,    // frame dropped (bad Manchester code, checksum, length)
  };

  Result push(uint8_t b);
  void reset();
  bool in_frame() const { return this->in_frame_; }
  const Message &msg() const { return this->msg_; }

 protected:
  bool in_frame_{false};
  uint32_t sync_{0};
  bool high_nibble_{true};
  uint8_t partial_{0};
  uint8_t n_{0};
  uint8_t bytes_[MAX_BYTES]{};
  Message msg_;
};

}  // namespace ramses_gateway
}  // namespace esphome
