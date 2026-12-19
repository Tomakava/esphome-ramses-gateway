#include "cc1101.h"

#include "driver/gpio.h"
#include "esp_rom_sys.h"

#include <cstring>

namespace esphome {
namespace ramses_gateway {

// Register addresses / strobes used here
static const uint8_t REG_IOCFG2 = 0x00;
static const uint8_t REG_IOCFG0 = 0x02;
static const uint8_t GDO_HIGH_Z = 0x2E, GDO_LOW = 0x2F, GDO_INV = 0x40;  // IOCFGx values
static const uint8_t REG_PKTCTRL0 = 0x08;
static const uint8_t REG_FREQ2 = 0x0D;
static const uint8_t REG_PATABLE = 0x3E;
static const uint8_t SRES = 0x30, SRX = 0x34, STX = 0x35, SIDLE = 0x36, SFRX = 0x3A, SFTX = 0x3B;
static const uint8_t STATUS_RSSI = 0x34;
static const uint8_t READ = 0x80, BURST = 0x40;

static const uint8_t STATE_MASK = 0x70, STATE_IDLE = 0x00, STATE_RX = 0x10, STATE_TX = 0x20;

// Register values 0x00..0x2E, from ramses_esp (Peter Price). FREQ2..0 are
// filled in from the configured frequency.
static const uint8_t CONFIG[0x2F] = {
    0x0D,  // IOCFG2    GDO2: serial data out (RX)
    0x2E,  // IOCFG1    high-Z
    0x2E,  // IOCFG0    high-Z: GDO0 is wired to the ESP UART TX pin
    0x07,  // FIFOTHR
    0xD3,  // SYNC1
    0x91,  // SYNC0
    0x3D,  // PKTLEN
    0x04,  // PKTCTRL1
    0x32,  // PKTCTRL0  asynchronous serial mode, infinite length
    0x00,  // ADDR
    0x00,  // CHANNR
    0x0F,  // FSCTRL1
    0x00,  // FSCTRL0
    0x00,  // FREQ2     (set from frequency)
    0x00,  // FREQ1
    0x00,  // FREQ0
    0x6A,  // MDMCFG4   RX filter ~270 kHz
    0x83,  // MDMCFG3   data rate 38,383 baud
    0x10,  // MDMCFG2   GFSK, no preamble/sync handling
    0x22,  // MDMCFG1
    0xF8,  // MDMCFG0
    0x50,  // DEVIATN   ~50.8 kHz
    0x07,  // MCSM2
    0x30,  // MCSM1
    0x18,  // MCSM0     calibrate on IDLE -> RX/TX
    0x16,  // FOCCFG
    0x6C,  // BSCFG
    0x43,  // AGCCTRL2
    0x40,  // AGCCTRL1
    0x91,  // AGCCTRL0
    0x87,  // WOREVT1
    0x6B,  // WOREVT0
    0xF8,  // WORCTRL
    0x56,  // FREND1
    0x10,  // FREND0    PA power from PATABLE[0]
    0xE9,  // FSCAL3
    0x21,  // FSCAL2
    0x00,  // FSCAL1
    0x1F,  // FSCAL0
    0x41,  // RCCTRL1
    0x00,  // RCCTRL0
    0x59,  // FSTEST
    0x7F,  // PTEST
    0x3F,  // AGCTEST
    0x81,  // TEST2
    0x35,  // TEST1
    0x09,  // TEST0
};

bool CC1101::init(spi_host_device_t host, int sck, int mosi, int miso, int cs, uint32_t frequency_hz) {
  this->frequency_hz_ = frequency_hz;

  // Manual reset handshake on CS before the SPI driver takes the pin
  gpio_reset_pin(static_cast<gpio_num_t>(cs));
  gpio_set_direction(static_cast<gpio_num_t>(cs), GPIO_MODE_OUTPUT);
  gpio_set_level(static_cast<gpio_num_t>(cs), 1);
  esp_rom_delay_us(1);
  gpio_set_level(static_cast<gpio_num_t>(cs), 0);
  esp_rom_delay_us(10);
  gpio_set_level(static_cast<gpio_num_t>(cs), 1);
  esp_rom_delay_us(41);

  spi_bus_config_t bus = {};
  bus.mosi_io_num = mosi;
  bus.miso_io_num = miso;
  bus.sclk_io_num = sck;
  bus.quadwp_io_num = -1;
  bus.quadhd_io_num = -1;
  bus.max_transfer_sz = 64;
  // ESP_ERR_INVALID_STATE: the bus is already set up by another component,
  // on its own pins. Adding the CC1101 there would ignore our pins.
  if (spi_bus_initialize(host, &bus, SPI_DMA_DISABLED) != ESP_OK)
    return false;

  spi_device_interface_config_t dev = {};
  dev.mode = 0;
  dev.clock_speed_hz = 5000000;  // burst access is specified up to 6.5 MHz
  dev.spics_io_num = cs;
  dev.queue_size = 1;
  if (spi_bus_add_device(host, &dev, &this->dev_) != ESP_OK)
    return false;

  this->strobe_(SRES);
  esp_rom_delay_us(1000);
  return true;
}

bool CC1101::transfer_(const uint8_t *tx, uint8_t *rx, size_t len) {
  spi_transaction_t t = {};
  t.length = len * 8;
  t.tx_buffer = tx;
  t.rx_buffer = rx;  // full duplex: rx must hold len bytes
  return spi_device_polling_transmit(this->dev_, &t) == ESP_OK;
}

uint8_t CC1101::strobe_(uint8_t cmd) {
  uint8_t status = 0;
  this->transfer_(&cmd, &status, 1);
  return status;
}

uint8_t CC1101::read_reg_(uint8_t addr) {
  uint8_t tx[2] = {static_cast<uint8_t>(addr | READ), 0};
  uint8_t rx[2] = {0, 0};
  this->transfer_(tx, rx, 2);
  return rx[1];
}

void CC1101::write_reg_(uint8_t addr, uint8_t value) {
  uint8_t tx[2] = {addr, value};
  uint8_t rx[2];
  this->transfer_(tx, rx, 2);
}

void CC1101::write_burst_(uint8_t addr, const uint8_t *data, size_t len) {
  uint8_t tx[1 + 0x2F];
  uint8_t rx[sizeof(tx)];
  if (len > sizeof(tx) - 1)
    return;
  tx[0] = addr | BURST;
  memcpy(tx + 1, data, len);
  this->transfer_(tx, rx, len + 1);
}

bool CC1101::idle() {
  for (int i = 0; i < 1000; i++) {
    if ((this->strobe_(SIDLE) & STATE_MASK) == STATE_IDLE)
      return true;
    esp_rom_delay_us(10);
  }
  return false;
}

void CC1101::drive_gdo(int gdo, bool high) {
  const uint8_t level = high ? (GDO_LOW | GDO_INV) : GDO_LOW;
  this->write_reg_(REG_IOCFG2, gdo == 2 ? level : GDO_HIGH_Z);
  this->write_reg_(REG_IOCFG0, gdo == 0 ? level : GDO_HIGH_Z);
}

bool CC1101::configure() {
  this->idle();
  uint8_t cfg[sizeof(CONFIG)];
  memcpy(cfg, CONFIG, sizeof(cfg));
  // FREQ = f * 2^16 / 26 MHz, rounded (868.3 MHz -> 0x21656A)
  uint32_t freq =
      static_cast<uint32_t>(((static_cast<uint64_t>(this->frequency_hz_) << 16) + 13000000ULL) / 26000000ULL);
  cfg[REG_FREQ2] = (freq >> 16) & 0xFF;
  cfg[REG_FREQ2 + 1] = (freq >> 8) & 0xFF;
  cfg[REG_FREQ2 + 2] = freq & 0xFF;
  for (uint8_t i = 0; i < sizeof(cfg); i++)
    this->write_reg_(i, cfg[i]);
  // PA power is PATABLE[0] (FREND0 = 0x10). Must be written as a burst:
  // single writes to PATABLE all land in entry 0, so writing the value
  // followed by zeros one by one leaves 0x00 (no power).
  const uint8_t patable[8] = {this->pa_power_, 0, 0, 0, 0, 0, 0, 0};
  this->write_burst_(REG_PATABLE, patable, sizeof(patable));
  return this->enter_rx();
}

bool CC1101::enter_rx() {
  this->idle();
  this->write_reg_(REG_IOCFG0, 0x2E);    // never drive GDO0
  this->write_reg_(REG_PKTCTRL0, 0x32);  // asynchronous serial
  this->strobe_(SFRX);
  for (int i = 0; i < 1000; i++) {
    if ((this->strobe_(SRX) & STATE_MASK) == STATE_RX)
      return true;
    esp_rom_delay_us(10);
  }
  return false;
}

bool CC1101::enter_tx() {
  this->idle();
  this->write_reg_(REG_IOCFG0, 0x2E);    // GDO0 is the TX data input here
  this->write_reg_(REG_PKTCTRL0, 0x32);  // asynchronous serial
  this->strobe_(SFTX);
  for (int i = 0; i < 1000; i++) {
    if ((this->strobe_(STX) & STATE_MASK) == STATE_TX)
      return true;
    esp_rom_delay_us(10);
  }
  return false;
}

uint8_t CC1101::read_rssi() {
  int8_t raw = static_cast<int8_t>(this->read_status_(STATUS_RSSI));
  int dbm = raw / 2 - 74;
  return static_cast<uint8_t>(-dbm);
}

}  // namespace ramses_gateway
}  // namespace esphome
