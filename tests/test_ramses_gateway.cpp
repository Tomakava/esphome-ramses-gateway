// Host tests for the parts of ramses_gateway that do not need the ESP32:
// message conversion (text, bytes, on-air frame) and the frame decoder.
//
// Build and run from the repository root: make -C tests
//
// Device IDs are examples (ramses_cc documentation and test fixtures).

#include "decoder.h"
#include "message.h"

#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

using namespace esphome::ramses_gateway;

// ---------------------------------------------------------------------------
// Minimal test harness

static int g_failures = 0;
static int g_checks = 0;

#define CHECK(cond) \
  do { \
    g_checks++; \
    if (!(cond)) { \
      g_failures++; \
      fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    } \
  } while (0)

#define CHECK_EQ(a, b) \
  do { \
    g_checks++; \
    if (!((a) == (b))) { \
      g_failures++; \
      fprintf(stderr, "%s:%d: CHECK_EQ failed: %s == %s\n", __FILE__, __LINE__, #a, #b); \
    } \
  } while (0)

#define CHECK_STR(a, b) \
  do { \
    g_checks++; \
    std::string sa_ = (a), sb_ = (b); \
    if (sa_ != sb_) { \
      g_failures++; \
      fprintf(stderr, "%s:%d: CHECK_STR failed:\n  got:      '%s'\n  expected: '%s'\n", __FILE__, __LINE__, \
              sa_.c_str(), sb_.c_str()); \
    } \
  } while (0)

static std::string hex(const std::vector<uint8_t> &v) {
  std::string s;
  char buf[4];
  for (uint8_t b : v) {
    snprintf(buf, sizeof(buf), "%02X", b);
    s += buf;
  }
  return s;
}

static Message parse_ok(const std::string &line) {
  Message m;
  bool ok = m.from_text(line);
  if (!ok) {
    g_failures++;
    fprintf(stderr, "from_text rejected a valid line: '%s'\n", line.c_str());
  }
  g_checks++;
  return m;
}

static bool parses(const std::string &line) {
  Message m;
  return m.from_text(line);
}

// Runs bytes through a decoder; returns the decoded messages and counts the other results
struct DecodeResult {
  std::vector<Message> messages;
  int syncs{0};
  int errors{0};
};

static DecodeResult decode(Decoder &d, const std::vector<uint8_t> &bytes) {
  DecodeResult r;
  for (uint8_t b : bytes) {
    switch (d.push(b)) {
      case Decoder::Result::SYNC:
        r.syncs++;
        break;
      case Decoder::Result::MESSAGE:
        r.messages.push_back(d.msg());
        break;
      case Decoder::Result::ERROR:
        r.errors++;
        break;
      case Decoder::Result::NONE:
        break;
    }
  }
  return r;
}

// Typical frames as ramses_rf logs them: every verb and address layout,
// with and without payload. The RSSI column is filled in on the way back.
static const char *const SAMPLE_LINES[] = {
    "045 RP --- 01:145038 18:006402 --:------ 000C 006 000F0035D5B1",
    "045 RP --- 01:145038 18:006402 --:------ 0004 022 02004B69746368656E00000000000000000000000000",
    "045  I --- 01:145038 --:------ 01:145038 000A 012 001001F40BB8011001F40BB8",
    "038  I --- 32:097710 --:------ 32:097710 1298 003 000323",
    "068  I --- 32:139773 --:------ 32:139773 12A0 007 003908217FFF00",
    "052  I --- 29:179540 32:157747 --:------ 22F1 003 000404",
    "052 RQ --- 18:123456 32:153289 --:------ 10D0 001 00",
    "052 RQ --- 18:123456 32:153289 --:------ 31DA 001 00",
    "060  W --- 30:123456 32:153289 --:------ 2411 023 0000310000000000000000000000000000000000000000",
    "071  I --- --:------ --:------ 12:010740 2309 003 0201F4",
    "071  I 001 18:123456 32:153289 37:111111 0001 000",
};

// ---------------------------------------------------------------------------
// Manchester code

static void test_manchester() {
  int valid = 0;
  for (int code = 0; code < 256; code++) {
    if (manchester_valid(code))
      valid++;
  }
  CHECK_EQ(valid, 16);  // exactly one valid code per nibble

  for (uint8_t n = 0; n < 16; n++) {
    uint8_t code = manchester_encode(n);
    CHECK(manchester_valid(code));
    CHECK_EQ(manchester_decode(code), n);
  }

  // Framing bytes must never be mistaken for data
  for (uint8_t b : {0x00, 0xFF, 0x33, 0x53, 0x35})
    CHECK(!manchester_valid(b));
}

// ---------------------------------------------------------------------------
// Address

static void test_address() {
  Address a;
  CHECK(Address::parse("18:123456", a));
  CHECK_EQ(a.cls, 18);
  CHECK_EQ(a.id, 123456u);
  CHECK_STR(a.str(), "18:123456");

  // Known encoding: 18:000730 is "4802DA" on the wire
  CHECK(Address::parse("18:000730", a));
  uint8_t b[3];
  a.to_bytes(b);
  CHECK_EQ(b[0], 0x48);
  CHECK_EQ(b[1], 0x02);
  CHECK_EQ(b[2], 0xDA);
  CHECK(Address::from_bytes(b) == a);

  // Limits: 6-bit class, 18-bit id
  CHECK(Address::parse("63:262143", a));
  a.to_bytes(b);
  CHECK_EQ(b[0], 0xFF);
  CHECK_EQ(b[1], 0xFF);
  CHECK_EQ(b[2], 0xFF);
  CHECK(Address::parse("00:000000", a));
  CHECK(!Address::parse("64:000000", a));
  CHECK(!Address::parse("18:262144", a));

  // Round trip over all classes and a spread of ids
  for (uint8_t cls = 0; cls < 64; cls++) {
    for (uint32_t id : {0u, 1u, 730u, 65535u, 65536u, 131072u, 262143u}) {
      Address x{cls, id};
      x.to_bytes(b);
      CHECK(Address::from_bytes(b) == x);
      Address y;
      CHECK(Address::parse(x.str(), y));
      CHECK(y == x);
    }
  }

  // Malformed
  for (const char *s : {"", "18:12345", "18:1234567", "1:1234567", "18-123456", "18:12345a", "1a:123456", " 8:123456",
                        "+8:123456", "18:+12345", "18: 12345", "18:-12345", "--:------"})
    CHECK(!Address::parse(s, a));
}

// ---------------------------------------------------------------------------
// Binary form: header byte, checksum

static void test_bytes_known() {
  // Worked out by hand: header 0C (RQ, src+dst), 18:123456 = 49E240,
  // 32:153289 = 8256C9, opcode 10D0, length 01, payload 00, checksum 07
  Message m = parse_ok("RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  std::vector<uint8_t> out;
  m.to_bytes(out);
  CHECK_STR(hex(out), "0C49E2408256C910D0010007");

  Message back;
  CHECK(back.from_bytes(out.data(), out.size()));
  CHECK_STR(back.to_text(), "--- RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
}

static void test_header() {
  // Verb in bits 4-5, address mode in bits 2-3, param0 flag in bit 1
  CHECK_EQ(parse_ok("RQ --- 18:123456 32:153289 --:------ 10D0 001 00").header(), 0x0C);
  CHECK_EQ(parse_ok(" I --- 18:123456 32:153289 --:------ 22F1 003 000404").header(), 0x1C);
  CHECK_EQ(parse_ok(" W --- 18:123456 32:153289 --:------ 22F1 003 000404").header(), 0x2C);
  CHECK_EQ(parse_ok("RP --- 18:123456 32:153289 --:------ 10D0 001 00").header(), 0x3C);
  CHECK_EQ(parse_ok(" I --- 18:123456 32:153289 37:111111 0001 000").header(), 0x10);
  CHECK_EQ(parse_ok(" I --- --:------ --:------ 12:010740 2309 003 0201F4").header(), 0x14);
  CHECK_EQ(parse_ok(" I --- 32:097710 --:------ 32:097710 1298 003 000323").header(), 0x18);
  CHECK_EQ(parse_ok(" I 001 18:123456 32:153289 37:111111 0001 000").header(), 0x12);

  // Address combinations without a header mode cannot be encoded
  Message m;
  m.set_address(1, Address{32, 153289});
  CHECK_EQ(m.header(), 0xFF);
}

static void test_bytes_round_trip() {
  for (const char *line : SAMPLE_LINES) {
    Message m = parse_ok(line);
    std::vector<uint8_t> out;
    m.to_bytes(out);

    uint8_t sum = 0;
    for (uint8_t b : out)
      sum += b;
    CHECK_EQ(sum, 0);  // the checksum makes the total zero

    Message back;
    CHECK(back.from_bytes(out.data(), out.size()));
    CHECK_STR(back.to_text(), m.to_text());

    // Any single corrupted byte fails the checksum
    for (size_t i = 0; i < out.size(); i++) {
      std::vector<uint8_t> bad = out;
      bad[i] ^= 0x01;
      CHECK(!back.from_bytes(bad.data(), bad.size()));
    }
    // Truncated frames (checksum fixed up) are rejected
    for (size_t n = 1; n < out.size(); n++) {
      std::vector<uint8_t> cut(out.begin(), out.begin() + n);
      uint8_t s = 0;
      for (size_t i = 0; i + 1 < n; i++)
        s += cut[i];
      cut[n - 1] = static_cast<uint8_t>(-s);
      CHECK(!back.from_bytes(cut.data(), cut.size()));
    }
  }

  Message m;
  CHECK(!m.from_bytes(nullptr, 0));
}

static void test_bytes_length_field() {
  // Length byte larger than the data that follows, or above MAX_PAYLOAD
  Message m = parse_ok("RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  for (uint8_t len : {0, 2, 65, 255}) {
    std::vector<uint8_t> out;
    m.to_bytes(out);
    out[9] = len;  // header + 2 addresses + opcode
    out.pop_back();
    uint8_t s = 0;
    for (uint8_t b : out)
      s += b;
    out.push_back(static_cast<uint8_t>(-s));
    Message back;
    CHECK(!back.from_bytes(out.data(), out.size()));
  }
}

// ---------------------------------------------------------------------------
// Text form

static void test_text_round_trip() {
  for (const char *line : SAMPLE_LINES) {
    Message m = parse_ok(line);
    m.rssi = static_cast<uint8_t>(atoi(line));
    CHECK_STR(m.to_text(), line);
  }
}

static void test_text_columns() {
  // RSSI column optional, "---" for unknown, "000" for our own echo
  Message m = parse_ok("RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  CHECK_STR(m.to_text(), "--- RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  m.echo = true;
  CHECK_STR(m.to_text(), "000 RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  m.echo = false;
  m.rssi = 7;
  CHECK_STR(m.to_text(), "007 RQ --- 18:123456 32:153289 --:------ 10D0 001 00");

  // Sequence column optional; extra blanks and lowercase hex accepted
  m = parse_ok("RQ 18:123456 32:153289 --:------ 10d0 001 0a");
  CHECK_STR(m.to_text(), "--- RQ --- 18:123456 32:153289 --:------ 10D0 001 0A");
  m = parse_ok("  RQ   ---  18:123456 32:153289 --:------  10D0 001 00  ");
  CHECK_STR(m.to_text(), "--- RQ --- 18:123456 32:153289 --:------ 10D0 001 00");

  // Empty payload
  m = parse_ok("RQ --- 18:123456 32:153289 --:------ 0016 000");
  CHECK_EQ(m.len, 0);
  CHECK_STR(m.to_text(), "--- RQ --- 18:123456 32:153289 --:------ 0016 000");

  // Sequence number
  m = parse_ok(" I 255 18:123456 32:153289 --:------ 0001 000");
  CHECK(m.has_param0);
  CHECK_EQ(m.param0, 255);
}

static void test_text_max_payload() {
  std::string payload(2 * MAX_PAYLOAD, 'A');
  Message m = parse_ok(" I --- 18:123456 32:153289 --:------ 3220 064 " + payload);
  CHECK_EQ(m.len, MAX_PAYLOAD);
  CHECK_STR(m.to_text(), "---  I --- 18:123456 32:153289 --:------ 3220 064 " + payload);
  CHECK(!parses(" I --- 18:123456 32:153289 --:------ 3220 065 " + payload + "AA"));
}

static void test_text_invalid() {
  const char *const bad[] = {
      "",
      "   ",
      "XX --- 18:123456 32:153289 --:------ 10D0 001 00",            // unknown verb
      "--- --- 18:123456 32:153289 --:------ 10D0 001 00",           // no verb
      "XRQ RQ --- 18:123456 32:153289 --:------ 10D0 001 00",        // bad RSSI column
      "0450 RQ --- 18:123456 32:153289 --:------ 10D0 001 00",       // RSSI too long
      "045 --- 18:123456 32:153289 --:------ 10D0 001 00",           // RSSI, no verb
      "RQ --- 18:123456 32:153289 10D0 001 00",                      // two addresses
      "RQ --- 18:123456 32:153289 --:------ --:------ 10D0 001 00",  // four addresses
      "RQ --- 18:12345 32:153289 --:------ 10D0 001 00",             // short address
      "RQ --- 64:123456 32:153289 --:------ 10D0 001 00",            // class out of range
      "RQ --- --:------ 32:153289 --:------ 10D0 001 00",            // no header mode for this
      "RQ --- 18:123456 32:153289 --:------ 10D 001 00",             // short opcode
      "RQ --- 18:123456 32:153289 --:------ 10DX 001 00",            // bad opcode
      "RQ --- 18:123456 32:153289 --:------ 0x10 001 00",            // hex prefix
      "RQ --- 18:123456 32:153289 --:------ 10D0",                   // no length
      "RQ --- 18:123456 32:153289 --:------ 10D0 +01 00",            // signed length
      "RQ --- 18:123456 32:153289 --:------ 10D0 0x1 00",            // hex length
      "RQ --- 18:123456 32:153289 --:------ 10D0 001",               // missing payload
      "RQ --- 18:123456 32:153289 --:------ 10D0 002 00",            // payload too short
      "RQ --- 18:123456 32:153289 --:------ 10D0 001 0000",          // payload too long
      "RQ --- 18:123456 32:153289 --:------ 10D0 001 0G",            // bad hex
      "RQ --- 18:123456 32:153289 --:------ 10D0 001 00 00",         // extra token
      "RQ --- 18:123456 32:153289 --:------ 10D0 000 00",            // payload with length 0
      "RQ 256 18:123456 32:153289 --:------ 10D0 001 00",            // sequence > 255
      "RQ -01 18:123456 32:153289 --:------ 10D0 001 00",            // signed sequence
  };
  for (const char *line : bad) {
    bool ok = parses(line);
    if (ok)
      fprintf(stderr, "from_text accepted an invalid line: '%s'\n", line);
    CHECK(!ok);
  }
}

static void test_command() {
  const uint8_t payload[] = {0x00, 0x03, 0x07};
  Message m = Message::command(Verb::I, Address{18, 730}, Address{32, 153289}, 0x22F1, payload, 3);
  CHECK_STR(m.to_text(), "---  I --- 18:000730 32:153289 --:------ 22F1 003 000307");

  // Payload longer than MAX_PAYLOAD gives an invalid message
  std::vector<uint8_t> big(MAX_PAYLOAD + 10, 0x11);
  m = Message::command(Verb::RQ, Address{18, 730}, Address{32, 153289}, 0x3220, big.data(), big.size());
  CHECK_EQ(m.header(), 0xFF);
  CHECK_EQ(m.len, 0);

  // Exactly MAX_PAYLOAD is fine
  big.resize(MAX_PAYLOAD);
  m = Message::command(Verb::RQ, Address{18, 730}, Address{32, 153289}, 0x3220, big.data(), big.size());
  CHECK_EQ(m.len, MAX_PAYLOAD);
  CHECK(m.header() != 0xFF);

  m = Message::command(Verb::RQ, Address{18, 730}, Address{32, 153289}, 0x0016, nullptr, 0);
  CHECK_STR(m.to_text(), "--- RQ --- 18:000730 32:153289 --:------ 0016 000");

  // A hand-built Message with len over MAX_PAYLOAD: to_text() stays in bounds
  m.len = 200;
  std::string t = m.to_text();
  CHECK_EQ(t.size(), std::string("--- RQ --- 18:000730 32:153289 --:------ 0016 200 ").size() + 2 * MAX_PAYLOAD);
}

// ---------------------------------------------------------------------------
// On-air frame

static void test_air_layout() {
  Message m = parse_ok("RQ --- 18:123456 32:153289 --:------ 10D0 001 00");
  std::vector<uint8_t> air = m.to_air();
  std::vector<uint8_t> data;
  m.to_bytes(data);

  CHECK_EQ(air.size(), 25 + 2 * data.size() + 2);
  for (size_t i = 0; i < 20; i++)
    CHECK_EQ(air[i], 0x55);
  CHECK_STR(hex(std::vector<uint8_t>(air.begin() + 20, air.begin() + 25)), "FF00335553");
  for (size_t i = 0; i < data.size(); i++) {
    CHECK_EQ(air[25 + 2 * i], manchester_encode(data[i] >> 4));
    CHECK_EQ(air[25 + 2 * i + 1], manchester_encode(data[i] & 0x0F));
  }
  CHECK_EQ(air[air.size() - 2], 0x35);
  CHECK_EQ(air[air.size() - 1], 0x55);
}

// ---------------------------------------------------------------------------
// Decoder

static void test_decoder_round_trip() {
  for (const char *line : SAMPLE_LINES) {
    Message m = parse_ok(line);
    Decoder d;
    DecodeResult r = decode(d, m.to_air());
    CHECK_EQ(r.syncs, 1);
    CHECK_EQ(r.errors, 0);
    CHECK_EQ(r.messages.size(), 1u);
    if (!r.messages.empty())
      CHECK_STR(r.messages[0].to_text(), m.to_text());
    CHECK(!d.in_frame());
  }
}

static void test_decoder_stream() {
  // Noise, frame, noise, frame: both frames found
  Message a = parse_ok("RQ --- 18:123456 32:153289 --:------ 31DA 001 00");
  Message b = parse_ok(" I --- 32:153289 --:------ 32:153289 31D9 003 000A00");
  std::vector<uint8_t> stream = {0x12, 0xFE, 0x00, 0x33, 0x00, 0x33, 0x55, 0x00, 0xA5};
  // The noise above contains 00 33 55 then breaks the pattern
  std::vector<uint8_t> fa = a.to_air(), fb = b.to_air();
  stream.insert(stream.end(), fa.begin(), fa.end());
  stream.insert(stream.end(), {0x00, 0xC3, 0x9A, 0x00, 0x00});
  stream.insert(stream.end(), fb.begin(), fb.end());

  Decoder d;
  DecodeResult r = decode(d, stream);
  CHECK_EQ(r.messages.size(), 2u);
  if (r.messages.size() == 2) {
    CHECK_STR(r.messages[0].to_text(), a.to_text());
    CHECK_STR(r.messages[1].to_text(), b.to_text());
  }
  CHECK_EQ(r.errors, 0);
}

static void test_decoder_errors() {
  Message m = parse_ok(" I --- 29:179540 32:157747 --:------ 22F1 003 000404");
  std::vector<uint8_t> air = m.to_air();
  const size_t data_start = 25, data_end = air.size() - 2;  // trailer index

  // A non-Manchester byte inside the frame drops it
  {
    std::vector<uint8_t> bad = air;
    bad[data_start + 5] = 0x00;
    Decoder d;
    DecodeResult r = decode(d, bad);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 0u);
    CHECK(!d.in_frame());
  }
  // A valid code with the wrong value fails the checksum
  {
    std::vector<uint8_t> bad = air;
    bad[data_start + 5] = bad[data_start + 5] == manchester_encode(0) ? manchester_encode(1) : manchester_encode(0);
    Decoder d;
    DecodeResult r = decode(d, bad);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 0u);
  }
  // Odd number of nibbles before the trailer
  {
    std::vector<uint8_t> bad = air;
    bad.erase(bad.begin() + data_end - 1);
    Decoder d;
    DecodeResult r = decode(d, bad);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 0u);
  }
  // Frame cut short: trailer right after the header
  {
    std::vector<uint8_t> bad(air.begin(), air.begin() + data_start);
    bad.push_back(0x35);
    Decoder d;
    DecodeResult r = decode(d, bad);
    CHECK_EQ(r.errors, 1);
  }
  // Endless data without a trailer is dropped after MAX_BYTES
  {
    std::vector<uint8_t> bad(air.begin(), air.begin() + data_start);
    for (int i = 0; i < 2 * MAX_BYTES + 2; i++)
      bad.push_back(manchester_encode(i & 0x0F));
    Decoder d;
    DecodeResult r = decode(d, bad);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 0u);
    CHECK(!d.in_frame());
  }
  // After any error, the next frame decodes normally
  {
    std::vector<uint8_t> stream = air;
    stream[data_start + 3] = 0xFF;
    stream.insert(stream.end(), air.begin(), air.end());
    Decoder d;
    DecodeResult r = decode(d, stream);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 1u);
  }
  // A frame cut short by the next one: the byte that breaks it is the 00 of
  // the next sync word (its FF lost), and the next frame still decodes
  {
    std::vector<uint8_t> stream(air.begin(), air.begin() + data_start + 6);
    stream.insert(stream.end(), air.begin() + 21, air.end());  // from 00 33 55 53
    Decoder d;
    DecodeResult r = decode(d, stream);
    CHECK_EQ(r.errors, 1);
    CHECK_EQ(r.messages.size(), 1u);
  }
  // reset() abandons a frame in progress
  {
    Decoder d;
    decode(d, std::vector<uint8_t>(air.begin(), air.begin() + data_start + 4));
    CHECK(d.in_frame());
    d.reset();
    CHECK(!d.in_frame());
    DecodeResult r = decode(d, air);
    CHECK_EQ(r.messages.size(), 1u);
  }
}

static void test_decoder_max_frame() {
  // Largest frame: three addresses, sequence number, 64 byte payload
  std::string payload;
  for (int i = 0; i < MAX_PAYLOAD; i++) {
    char buf[3];
    snprintf(buf, sizeof(buf), "%02X", i);
    payload += buf;
  }
  Message m = parse_ok(" I 123 18:123456 32:153289 37:111111 3220 064 " + payload);
  std::vector<uint8_t> data;
  m.to_bytes(data);
  CHECK_EQ(data.size(), static_cast<size_t>(MAX_BYTES) - 1);  // no param1 in the text form

  Decoder d;
  DecodeResult r = decode(d, m.to_air());
  CHECK_EQ(r.errors, 0);
  CHECK_EQ(r.messages.size(), 1u);
  if (!r.messages.empty())
    CHECK_STR(r.messages[0].to_text(), m.to_text());
}

// ---------------------------------------------------------------------------

int main() {
  test_manchester();
  test_address();
  test_bytes_known();
  test_header();
  test_bytes_round_trip();
  test_bytes_length_field();
  test_text_round_trip();
  test_text_columns();
  test_text_max_payload();
  test_text_invalid();
  test_command();
  test_air_layout();
  test_decoder_round_trip();
  test_decoder_stream();
  test_decoder_errors();
  test_decoder_max_frame();

  if (g_failures) {
    fprintf(stderr, "%d of %d checks failed\n", g_failures, g_checks);
    return 1;
  }
  printf("All %d checks passed\n", g_checks);
  return 0;
}
