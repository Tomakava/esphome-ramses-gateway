#pragma once

// RAMSES II message: binary <-> evofw3 text line, and the on-air byte stream.

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace esphome {
namespace ramses_gateway {

static constexpr uint8_t MAX_PAYLOAD = 64;
// header + 3 addresses + 2 params + opcode + len + payload + checksum
static constexpr uint8_t MAX_BYTES = 1 + 9 + 2 + 2 + 1 + MAX_PAYLOAD + 1;

enum class Verb : uint8_t { RQ = 0, I = 1, W = 2, RP = 3 };

struct Address {
  uint8_t cls{0};
  uint32_t id{0};

  static Address from_bytes(const uint8_t *b);
  static bool parse(const std::string &s, Address &out);  // "18:123456"
  void to_bytes(uint8_t *b) const;
  std::string str() const;
  bool operator==(const Address &o) const { return cls == o.cls && id == o.id; }
};

// Plain data (no heap members): it is copied through FreeRTOS queues.
struct Message {
  Verb verb{Verb::I};
  uint8_t addr_mask{0};  // bit i set = address slot i present
  uint8_t addr[3][3]{};
  bool has_param0{false};
  uint8_t param0{0};
  bool has_param1{false};
  uint8_t param1{0};
  uint16_t opcode{0};
  uint8_t len{0};
  uint8_t payload[MAX_PAYLOAD]{};
  uint8_t rssi{0};        // -dBm, 0 = unknown
  int8_t freq_offset{0};  // CC1101 FREQEST at sync (~1.59 kHz steps), 0 for echoes
  bool echo{false};       // our own transmission, reported back to the host
  bool tx_failed{false};  // our own transmission that could not be sent

  // Header byte, or 0xFF if the address combination cannot be encoded
  uint8_t header() const;
  // Parses a received byte sequence (header .. checksum); checks the checksum
  bool from_bytes(const uint8_t *b, size_t n);
  void to_bytes(std::vector<uint8_t> &out) const;  // header .. checksum

  // evofw3 / HGI80 text: "RSSI VERB SEQ ADDR0 ADDR1 ADDR2 CODE LEN PAYLOAD"
  std::string to_text() const;
  bool from_text(const std::string &line);

  // Complete on-air frame: preamble, sync, header, Manchester data, trailer.
  // Each byte is sent 8N1 by the UART.
  std::vector<uint8_t> to_air() const;

  Address address(int slot) const { return Address::from_bytes(this->addr[slot]); }
  void set_address(int slot, const Address &a) {
    a.to_bytes(this->addr[slot]);
    this->addr_mask |= 1 << slot;
  }

  // Point-to-point frame "VERB --- src dst --:------ CODE LEN PAYLOAD".
  // Use Address{18, 730} as src to send from the gateway's own ID.
  // A payload over MAX_PAYLOAD gives an invalid message (header() == 0xFF).
  static Message command(Verb verb, const Address &src, const Address &dst, uint16_t opcode, const uint8_t *payload,
                         uint8_t len);
};

// Manchester code used by RAMSES II (one data nibble per line byte)
uint8_t manchester_encode(uint8_t nibble);
bool manchester_valid(uint8_t code);
uint8_t manchester_decode(uint8_t code);

}  // namespace ramses_gateway
}  // namespace esphome
