#include "message.h"

#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <sstream>

namespace esphome {
namespace ramses_gateway {

// Non-empty and only decimal (or hex) digits: strtoul alone would also accept
// signs, leading blanks and a "0x" prefix.
static bool all_digits(const std::string &t, bool hex = false) {
  if (t.empty())
    return false;
  for (char c : t) {
    if (!(hex ? isxdigit((unsigned char) c) : isdigit((unsigned char) c)))
      return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Manchester code. Each data nibble is sent as one line byte; the codes are
// the big-endian nibble expanded into little-endian bit pairs (see ramses_esp
// frame.c). Bytes outside this set mark framing errors.

static const uint8_t MAN_ENCODE[16] = {0xAA, 0xA9, 0xA6, 0xA5, 0x9A, 0x99, 0x96, 0x95,
                                       0x6A, 0x69, 0x66, 0x65, 0x5A, 0x59, 0x56, 0x55};
static const uint8_t MAN_DECODE[16] = {0xF, 0xF, 0xF, 0xF, 0xF, 0x3, 0x2, 0xF, 0xF, 0x1, 0x0, 0xF, 0xF, 0xF, 0xF, 0xF};

uint8_t manchester_encode(uint8_t nibble) { return MAN_ENCODE[nibble & 0x0F]; }

bool manchester_valid(uint8_t code) { return MAN_DECODE[code & 0x0F] != 0xF && MAN_DECODE[(code >> 4) & 0x0F] != 0xF; }

uint8_t manchester_decode(uint8_t code) { return MAN_DECODE[code & 0x0F] | (MAN_DECODE[(code >> 4) & 0x0F] << 2); }

// ---------------------------------------------------------------------------
// Address: 6-bit class, 18-bit id, packed into 3 bytes

Address Address::from_bytes(const uint8_t *b) {
  Address a;
  a.cls = (b[0] >> 2) & 0x3F;
  a.id = (static_cast<uint32_t>(b[0] & 0x03) << 16) | (static_cast<uint32_t>(b[1]) << 8) | b[2];
  return a;
}

bool Address::parse(const std::string &s, Address &out) {
  if (s.size() != 9 || s[2] != ':' || !all_digits(s.substr(0, 2)) || !all_digits(s.substr(3)))
    return false;
  unsigned cls = (s[0] - '0') * 10 + (s[1] - '0');
  unsigned long id = strtoul(s.c_str() + 3, nullptr, 10);
  if (cls > 63 || id > 0x3FFFF)
    return false;
  out.cls = cls;
  out.id = id;
  return true;
}

void Address::to_bytes(uint8_t *b) const {
  b[0] = static_cast<uint8_t>((this->cls << 2) | ((this->id >> 16) & 0x03));
  b[1] = (this->id >> 8) & 0xFF;
  b[2] = this->id & 0xFF;
}

std::string Address::str() const {
  char buf[16];  // "NN:NNNNNN"; sized for the full argument range so GCC sees no truncation
  snprintf(buf, sizeof(buf), "%02u:%06lu", (unsigned) this->cls, (unsigned long) this->id);
  return buf;
}

// ---------------------------------------------------------------------------
// Header byte: TT AA P0 P1  (verb, address mode, param flags)
// Address modes select which of the three address slots are present.

static const uint8_t ADDR_MODES[4] = {0b111, 0b100, 0b101, 0b011};

uint8_t Message::header() const {
  for (uint8_t mode = 0; mode < 4; mode++) {
    if (ADDR_MODES[mode] == this->addr_mask) {
      uint8_t h = (static_cast<uint8_t>(this->verb) << 4) | (mode << 2);
      if (this->has_param0)
        h |= 0x02;
      if (this->has_param1)
        h |= 0x01;
      return h;
    }
  }
  return 0xFF;
}

void Message::to_bytes(std::vector<uint8_t> &out) const {
  size_t start = out.size();
  out.push_back(this->header());
  for (int i = 0; i < 3; i++) {
    if (this->addr_mask & (1 << i))
      out.insert(out.end(), this->addr[i], this->addr[i] + 3);
  }
  if (this->has_param0)
    out.push_back(this->param0);
  if (this->has_param1)
    out.push_back(this->param1);
  out.push_back(this->opcode >> 8);
  out.push_back(this->opcode & 0xFF);
  out.push_back(this->len);
  out.insert(out.end(), this->payload, this->payload + this->len);
  uint8_t sum = 0;
  for (size_t i = start; i < out.size(); i++)
    sum += out[i];
  out.push_back(static_cast<uint8_t>(-sum));
}

bool Message::from_bytes(const uint8_t *b, size_t n) {
  if (n < 1)
    return false;
  uint8_t sum = 0;
  for (size_t i = 0; i < n; i++)
    sum += b[i];
  if (sum != 0)
    return false;  // checksum makes the total zero

  uint8_t h = b[0];
  this->verb = static_cast<Verb>((h >> 4) & 0x03);
  this->addr_mask = ADDR_MODES[(h >> 2) & 0x03];
  this->has_param0 = h & 0x02;
  this->has_param1 = h & 0x01;

  size_t pos = 1;
  for (int i = 0; i < 3; i++) {
    if (this->addr_mask & (1 << i)) {
      if (pos + 3 > n)
        return false;
      memcpy(this->addr[i], b + pos, 3);
      pos += 3;
    }
  }
  if (this->has_param0) {
    if (pos >= n)
      return false;
    this->param0 = b[pos++];
  }
  if (this->has_param1) {
    if (pos >= n)
      return false;
    this->param1 = b[pos++];
  }
  if (pos + 3 > n)
    return false;
  this->opcode = (b[pos] << 8) | b[pos + 1];
  this->len = b[pos + 2];
  pos += 3;
  if (this->len > MAX_PAYLOAD || pos + this->len + 1 != n)
    return false;
  memcpy(this->payload, b + pos, this->len);
  return true;
}

Message Message::command(Verb verb, const Address &src, const Address &dst, uint16_t opcode, const uint8_t *payload,
                         uint8_t len) {
  Message m;
  if (len > MAX_PAYLOAD)
    return m;  // no addresses: header() is 0xFF, so send() rejects it
  m.verb = verb;
  m.set_address(0, src);
  m.set_address(1, dst);
  m.opcode = opcode;
  m.len = len;
  if (m.len > 0)
    memcpy(m.payload, payload, m.len);
  return m;
}

// ---------------------------------------------------------------------------
// Text format (evofw3 / ramses_esp)

static const char *const VERB_TEXT[4] = {"RQ", " I", " W", "RP"};

std::string Message::to_text() const {
  char buf[64 + 2 * MAX_PAYLOAD];
  int pos = 0;
  if (this->echo)
    pos += snprintf(buf + pos, sizeof(buf) - pos, "000 ");
  else if (this->rssi > 0)
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%03u ", (unsigned) this->rssi);
  else
    pos += snprintf(buf + pos, sizeof(buf) - pos, "--- ");

  pos += snprintf(buf + pos, sizeof(buf) - pos, "%s ", VERB_TEXT[static_cast<uint8_t>(this->verb)]);

  if (this->has_param0)
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%03u ", (unsigned) this->param0);
  else
    pos += snprintf(buf + pos, sizeof(buf) - pos, "--- ");

  for (int i = 0; i < 3; i++) {
    std::string a = (this->addr_mask & (1 << i)) ? this->address(i).str() : "--:------";
    pos += snprintf(buf + pos, sizeof(buf) - pos, "%s ", a.c_str());
  }

  pos += snprintf(buf + pos, sizeof(buf) - pos, "%04X %03u", (unsigned) this->opcode, (unsigned) this->len);
  // A len over MAX_PAYLOAD (a hand-built Message) would overrun buf and payload
  uint8_t n = this->len > MAX_PAYLOAD ? MAX_PAYLOAD : this->len;
  if (n > 0) {
    buf[pos++] = ' ';
    for (uint8_t i = 0; i < n; i++)
      pos += snprintf(buf + pos, sizeof(buf) - pos, "%02X", this->payload[i]);
  }
  return std::string(buf, pos);
}

static bool is_verb(const std::string &t) { return t == "RQ" || t == "I" || t == "W" || t == "RP"; }

bool Message::from_text(const std::string &line) {
  *this = Message();
  std::istringstream iss(line);
  std::vector<std::string> tok;
  for (std::string t; iss >> t;)
    tok.push_back(t);

  size_t i = 0;
  // Optional RSSI column: "---" or up to 3 digits ("045", "000")
  if (i < tok.size() && !is_verb(tok[i]) && (tok[i] == "---" || (all_digits(tok[i]) && tok[i].size() <= 3)))
    i++;
  if (i >= tok.size() || !is_verb(tok[i]))
    return false;
  const std::string &v = tok[i++];
  this->verb = v == "RQ" ? Verb::RQ : v == "I" ? Verb::I : v == "W" ? Verb::W : Verb::RP;

  // Sequence number / param0: "---" or 3 digits
  if (i < tok.size() && tok[i].find(':') == std::string::npos) {
    if (tok[i] != "---") {
      unsigned long p = strtoul(tok[i].c_str(), nullptr, 10);
      if (!all_digits(tok[i]) || tok[i].size() > 3 || p > 255)
        return false;
      this->has_param0 = true;
      this->param0 = p;
    }
    i++;
  }

  // Exactly three address columns
  for (int slot = 0; slot < 3; slot++, i++) {
    if (i >= tok.size())
      return false;
    if (tok[i] == "--:------")
      continue;
    Address a;
    if (!Address::parse(tok[i], a))
      return false;
    a.to_bytes(this->addr[slot]);
    this->addr_mask |= 1 << slot;
  }
  if (this->header() == 0xFF)
    return false;  // address combination not encodable

  // Opcode: 4 hex digits
  if (i >= tok.size() || tok[i].size() != 4 || !all_digits(tok[i], true))
    return false;
  this->opcode = strtoul(tok[i++].c_str(), nullptr, 16);

  // Length: decimal
  if (i >= tok.size() || !all_digits(tok[i]) || tok[i].size() > 3)
    return false;
  unsigned long len = strtoul(tok[i++].c_str(), nullptr, 10);
  if (len > MAX_PAYLOAD)
    return false;
  this->len = len;

  // Payload: 2 * len hex digits
  std::string hex = i < tok.size() ? tok[i++] : "";
  if (hex.size() != 2 * len || i != tok.size())
    return false;
  for (size_t k = 0; k < len; k++) {
    char pair[3] = {hex[2 * k], hex[2 * k + 1], 0};
    if (!isxdigit((unsigned char) pair[0]) || !isxdigit((unsigned char) pair[1]))
      return false;
    this->payload[k] = strtoul(pair, nullptr, 16);
  }
  return true;
}

// ---------------------------------------------------------------------------
// On-air frame. The receiver's UART decodes these bytes; the header and
// trailer are deliberately not valid Manchester codes.

std::vector<uint8_t> Message::to_air() const {
  static const uint8_t PREFIX[] = {
      0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,  // preamble
      0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55, 0x55,  //
      0xFF, 0x00,                                                  // sync
      0x33, 0x55, 0x53,                                            // header
  };
  std::vector<uint8_t> data;
  this->to_bytes(data);

  std::vector<uint8_t> air(PREFIX, PREFIX + sizeof(PREFIX));
  air.reserve(sizeof(PREFIX) + 2 * data.size() + 2);
  for (uint8_t b : data) {
    air.push_back(manchester_encode(b >> 4));
    air.push_back(manchester_encode(b & 0x0F));
  }
  air.push_back(0x35);  // trailer
  air.push_back(0x55);  // training
  return air;
}

}  // namespace ramses_gateway
}  // namespace esphome
