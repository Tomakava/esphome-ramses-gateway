#include "decoder.h"

namespace esphome {
namespace ramses_gateway {

static const uint32_t SYNC_WORD = 0x00335553;  // last 4 bytes of FF 00 33 55 53
static const uint8_t TRAILER = 0x35;

void Decoder::reset() {
  this->in_frame_ = false;
  this->sync_ = 0;
  this->high_nibble_ = true;
  this->partial_ = 0;
  this->n_ = 0;
}

Decoder::Result Decoder::push(uint8_t b) {
  if (!this->in_frame_) {
    this->sync_ = (this->sync_ << 8) | b;
    if (this->sync_ != SYNC_WORD)
      return Result::NONE;
    this->reset();
    this->in_frame_ = true;
    return Result::SYNC;
  }

  if (b == TRAILER) {
    this->msg_ = Message();
    bool ok = this->high_nibble_ && this->msg_.from_bytes(this->bytes_, this->n_);
    this->reset();
    return ok ? Result::MESSAGE : Result::ERROR;
  }

  // Any other non-Manchester byte, or too much data, drops the frame and
  // goes straight back to looking for the next sync word.
  // If that byte is the 00 of the next frame's sync word (a frame cut short
  // by another sender), nothing is lost: reset() clears the sync search to 0.
  if (!manchester_valid(b) || this->n_ >= MAX_BYTES) {
    this->reset();
    return Result::ERROR;
  }

  if (this->high_nibble_) {
    this->partial_ = manchester_decode(b) << 4;
  } else {
    this->bytes_[this->n_++] = this->partial_ | manchester_decode(b);
  }
  this->high_nibble_ = !this->high_nibble_;
  return Result::NONE;
}

}  // namespace ramses_gateway
}  // namespace esphome
