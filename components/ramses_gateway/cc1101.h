#pragma once

// Minimal CC1101 driver for RAMSES II: 868 MHz, 38.4 kbaud GFSK, asynchronous
// serial mode. The radio never handles packets; it only (de)modulates:
//   RX: demodulated bits come out on GDO2 -> ESP UART RX
//   TX: the ESP UART TX drives GDO0 -> modulator
// so the ESP UART does all 8N1 framing in both directions.

#include "driver/spi_master.h"

#include <cstddef>
#include <cstdint>

namespace esphome {
namespace ramses_gateway {

class CC1101 {
 public:
  bool init(spi_host_device_t host, int sck, int mosi, int miso, int cs, uint32_t frequency_hz);

  // init(): SPI bus and chip reset only; call configure() afterwards
  bool configure();  // load all registers and enter RX; false if RX not reached
  bool enter_rx();   // IDLE -> RX; the synthesizer recalibrates on the way
  bool enter_tx();   // IDLE -> TX; GDO0 level is transmitted from now on
  bool idle();
  // Wiring check: GDO0 or GDO2 (gdo 0 or 2) outputs a fixed level, the other
  // one goes high-Z. configure() restores both.
  void drive_gdo(int gdo, bool high);

  uint8_t read_rssi();  // signal strength as -dBm (e.g. 51 = -51 dBm)
  // FREQEST: carrier offset from our frequency, as estimated by the frequency
  // offset compensation; positive = sender above us. Step 26 MHz / 2^14 (~1.59 kHz).
  int8_t read_freq_offset() { return static_cast<int8_t>(this->read_status_(0x32)); }
  uint8_t version() { return this->read_status_(0x31); }
  uint8_t partnum() { return this->read_status_(0x30); }
  uint8_t patable0() { return this->read_reg_(0x3E | 0x40); }
  uint32_t frequency_hz() const { return this->frequency_hz_; }
  // PATABLE[0] value (TX power); takes effect at the next configure()
  void set_pa_power(uint8_t pa) { this->pa_power_ = pa; }
  uint8_t pa_power() const { return this->pa_power_; }

 protected:
  uint8_t strobe_(uint8_t cmd);
  uint8_t read_reg_(uint8_t addr);
  uint8_t read_status_(uint8_t addr) { return this->read_reg_(addr | 0x40); }
  void write_reg_(uint8_t addr, uint8_t value);
  void write_burst_(uint8_t addr, const uint8_t *data, size_t len);
  bool transfer_(const uint8_t *tx, uint8_t *rx, size_t len);

  spi_device_handle_t dev_{nullptr};
  uint32_t frequency_hz_{868300000};
  uint8_t pa_power_{0xC3};  // ~10 dBm, the evofw3 / ramses_esp value
};

}  // namespace ramses_gateway
}  // namespace esphome
