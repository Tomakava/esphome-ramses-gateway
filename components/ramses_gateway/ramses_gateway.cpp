#include "ramses_gateway.h"

#include "esphome/core/application.h"
#include "esphome/core/log.h"

#include "driver/gpio.h"
#include "esp_mac.h"
#include "esp_rom_sys.h"
#include "esp_timer.h"

#include <algorithm>
#include <cmath>

namespace esphome {
namespace ramses_gateway {

static const char *const TAG = "ramses_gateway";

static const uint32_t TX_GAP_MS = 50;               // quiet time after any frame before we transmit
static const uint32_t FRAME_STALL_MS = 20;          // no byte this long inside a frame: frame lost
static const uint32_t CAL_INTERVAL_MS = 30000;      // recalibrate the synthesizer when idle this long
static const uint32_t DIAG_INTERVAL_MS = 60000;     // diagnostic sensor updates
static const size_t HOST_RX_MAX = 4096;             // unread lines kept for the UART consumer
static const uint32_t HOST_STALE_MS = 2000;         // unread this long: no consumer, drop the lines
static const Address PLACEHOLDER_GATEWAY{18, 730};  // 18:000730, replaced by our own address

static uint32_t now_ms() { return static_cast<uint32_t>(esp_timer_get_time() / 1000); }

// ---------------------------------------------------------------------------
// Setup

void RamsesGateway::setup() {
  if (!this->gateway_set_) {
    // Same rule as ramses_esp: class 18, id from the low 18 bits of the MAC
    uint8_t mac[6];
    esp_efuse_mac_get_default(mac);
    this->gateway_.cls = 18;
    this->gateway_.id = ((mac[3] << 16) | (mac[4] << 8) | mac[5]) & 0x3FFFF;
  }

  this->rx_queue_ = xQueueCreate(16, sizeof(Message));
  this->tx_queue_ = xQueueCreate(8, sizeof(Message));
  if (this->rx_queue_ == nullptr || this->tx_queue_ == nullptr) {
    ESP_LOGE(TAG, "Queues could not be created (out of memory?)");
    this->mark_failed();
    return;
  }

  // Radio first: it sets GDO0 to high-Z before the UART starts driving it
  if (!this->radio_.init(SPI2_HOST, this->sck_, this->mosi_, this->miso_, this->cs_, this->frequency_)) {
    ESP_LOGE(TAG, "CC1101 SPI setup failed (SPI2 already used by another component, e.g. spi:?)");
    this->mark_failed();
    return;
  }
  uint8_t version = this->radio_.version();
  if (version == 0x00 || version == 0xFF) {
    ESP_LOGE(TAG, "No CC1101 found (version 0x%02X): check SPI wiring", version);
    this->mark_failed();
    return;
  }
  // The SPI check above does not cover the two data lines. A line not found
  // only warns: the gateway still starts. configure() below resets both GDOs.
  const bool gdo0 = this->gdo_connected_(0, this->gdo0_);
  const bool gdo2 = this->gdo_connected_(2, this->gdo2_);
  // gdo0_pin on the CC1101's GDO2 output (swapped wires or pin numbers): the
  // UART TX would drive against it for good. Stop with both ESP pins as inputs.
  if (!gdo0 && this->gdo_connected_(2, this->gdo0_)) {
    this->gdo_problem_ = "gdo0_pin is wired to the CC1101 GDO2 (gdo0_pin and gdo2_pin swapped?)";
    ESP_LOGE(TAG, "Wiring check: %s (gdo0_pin GPIO%d, gdo2_pin GPIO%d); not starting", this->gdo_problem_, this->gdo0_,
             this->gdo2_);
    this->mark_failed();
    return;
  }
  if (!gdo0 && !gdo2) {
    this->gdo_problem_ = "CC1101 GDO0 and GDO2 not found on gdo0_pin and gdo2_pin";
  } else if (!gdo0) {
    this->gdo_problem_ = "CC1101 GDO0 not found on gdo0_pin: no transmit";
  } else if (!gdo2) {
    this->gdo_problem_ = "CC1101 GDO2 not found on gdo2_pin: no receive";
  }
  if (this->gdo_problem_ != nullptr) {
    ESP_LOGW(TAG, "Wiring check: %s (gdo0_pin GPIO%d, gdo2_pin GPIO%d)", this->gdo_problem_, this->gdo0_, this->gdo2_);
    this->status_set_warning(this->gdo_problem_);
  }
  if (!this->radio_.configure()) {
    ESP_LOGE(TAG, "CC1101 did not enter RX");
    this->mark_failed();
    return;
  }
  uint8_t pa = this->radio_.patable0();
  ESP_LOGI(TAG, "CC1101 version 0x%02X, PATABLE[0]=0x%02X", version, pa);
  if (pa == 0x00)
    ESP_LOGE(TAG, "PA power is 0: the radio will not transmit");

  if (!this->start_uart_()) {
    ESP_LOGE(TAG, "UART%d setup failed", (int) this->uart_);
    this->mark_failed();
    return;
  }

  if (xTaskCreate(RamsesGateway::radio_task_entry_, "ramses_radio", 4096, this, 10, &this->task_) != pdPASS) {
    ESP_LOGE(TAG, "Radio task could not be created (out of memory?)");
    this->mark_failed();
    return;
  }

#ifdef USE_SENSOR
  this->set_interval("diagnostics", DIAG_INTERVAL_MS, [this]() { this->publish_diagnostics_(); });
#endif
}

// The CC1101 drives its GDOx high, then low; the ESP pin must follow both. The
// weak pull is set against the expected level, so an unconnected pin fails
// (input-only pins without pulls, GPIO34-39 on the ESP32, are only less sure).
// Both ESP pins are inputs here: nothing drives against the CC1101.
bool RamsesGateway::gdo_connected_(int gdo, int pin) {
  const auto p = static_cast<gpio_num_t>(pin);
  gpio_reset_pin(p);  // GPIO function (some pins start as JTAG), input
  gpio_set_direction(p, GPIO_MODE_INPUT);
  const bool has_pulls = GPIO_IS_VALID_OUTPUT_GPIO(p);  // input-only pins have none
  bool ok = true;
  for (const bool high : {true, false}) {
    if (has_pulls)
      gpio_set_pull_mode(p, high ? GPIO_PULLDOWN_ONLY : GPIO_PULLUP_ONLY);
    this->radio_.drive_gdo(gdo, high);
    esp_rom_delay_us(50);
    if (gpio_get_level(p) != (high ? 1 : 0))
      ok = false;
  }
  if (has_pulls)
    gpio_set_pull_mode(p, GPIO_FLOATING);
  return ok;
}

bool RamsesGateway::start_uart_() {
  uart_config_t cfg = {};
  cfg.baud_rate = 38400;
  cfg.data_bits = UART_DATA_8_BITS;
  cfg.parity = UART_PARITY_DISABLE;
  cfg.stop_bits = UART_STOP_BITS_1;
  cfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
  cfg.source_clk = UART_SCLK_DEFAULT;
  if (uart_param_config(this->uart_, &cfg) != ESP_OK ||
      uart_set_pin(this->uart_, this->gdo0_, this->gdo2_, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE) != ESP_OK ||
      uart_driver_install(this->uart_, 1024, 256, 0, nullptr, 0) != ESP_OK)
    return false;
  // The radio streams noise continuously, so the RX timeout never fires:
  // hand over every byte at once to keep frame detection and RSSI timely.
  uart_set_rx_full_threshold(this->uart_, 1);
  uart_set_rx_timeout(this->uart_, 2);
  return true;
}

void RamsesGateway::dump_config() {
  ESP_LOGCONFIG(TAG, "RAMSES II gateway:");
  ESP_LOGCONFIG(TAG, "  Gateway ID: %s%s", this->gateway_.str().c_str(), this->gateway_set_ ? "" : " (from MAC)");
  ESP_LOGCONFIG(TAG, "  Frequency: %.3f MHz, PA 0x%02X", this->frequency_ / 1e6, this->radio_.pa_power());
  ESP_LOGCONFIG(TAG, "  Pins: CS=%d SCK=%d MOSI=%d MISO=%d GDO0(TX)=%d GDO2(RX)=%d, UART%d", this->cs_, this->sck_,
                this->mosi_, this->miso_, this->gdo0_, this->gdo2_, (int) this->uart_);
  if (this->gdo_problem_ != nullptr) {
    ESP_LOGW(TAG, "  Wiring check: %s", this->gdo_problem_);
  } else if (!this->is_failed()) {
    ESP_LOGCONFIG(TAG, "  Wiring check: GDO0 and GDO2 OK");
  }
  ESP_LOGCONFIG(TAG, "  Frames: RX %u (errors %u, dropped %u), TX %u (failed %u, dropped %u, echo lost %u)",
                (unsigned) this->rx_ok_, (unsigned) this->rx_errors_, (unsigned) this->rx_dropped_,
                (unsigned) this->tx_ok_, (unsigned) this->tx_failed_, (unsigned) this->tx_dropped_,
                (unsigned) this->echo_lost_);
  ESP_LOGCONFIG(TAG, "  Radio did not return to RX: %u times, UART restart failed: %u times",
                (unsigned) this->radio_errors_, (unsigned) this->uart_errors_);
  if (this->is_failed())
    ESP_LOGE(TAG, "  Setup failed");
}

// ---------------------------------------------------------------------------
// Radio task: owns the CC1101, the radio UART and the decoder.

void RamsesGateway::radio_task_entry_(void *arg) { static_cast<RamsesGateway *>(arg)->radio_task_(); }

void RamsesGateway::radio_task_() {
  const TickType_t pause = pdMS_TO_TICKS(1) > 0 ? pdMS_TO_TICKS(1) : 1;
  uint8_t buf[128];
  uint8_t rssi = 0;
  int8_t freq_offset = 0;
  uint32_t last_frame = 0;
  uint32_t last_cal = now_ms();
  uint8_t prev = 0;
  uint32_t last_byte = 0;
  uint32_t uart_retry = 0;

  for (;;) {
    if (this->stop_) {
      // Shutdown: never between a frame's bytes (transmit_() returns only
      // after the frame), so the modulator is off when the ESP resets
      this->radio_.idle();
      this->stopped_ = true;
      vTaskDelete(nullptr);
      return;
    }

    if (this->uart_down_) {
      // UART restart after a TX timeout failed: retry once a second
      uint32_t now = now_ms();
      if (now - uart_retry >= 1000) {
        uart_retry = now;
        uart_driver_delete(this->uart_);
        this->uart_down_ = !this->start_uart_();
      }
      vTaskDelay(pause);
      continue;
    }

    int n;
    while ((n = uart_read_bytes(this->uart_, buf, sizeof(buf), 0)) > 0) {
      last_byte = now_ms();
      for (int i = 0; i < n; i++) {
        // Preamble (0x55 0x55 ...) of a frame about to start: the sync word
        // follows within ~5 ms, so neither transmit nor recalibrate now
        if (buf[i] == 0x55 && prev == 0x55 && !this->decoder_.in_frame())
          last_frame = now_ms();
        prev = buf[i];
        switch (this->decoder_.push(buf[i])) {
          case Decoder::Result::SYNC:
            rssi = this->radio_.read_rssi();  // sender is still on air
            freq_offset = this->radio_.read_freq_offset();
            last_frame = now_ms();
            break;
          case Decoder::Result::MESSAGE: {
            Message msg = this->decoder_.msg();
            msg.rssi = rssi;
            msg.freq_offset = freq_offset;
            if (xQueueSend(this->rx_queue_, &msg, 0) == pdTRUE) {
              App.wake_loop_threadsafe();  // deliver now, not at the next 16 ms loop tick
              this->rx_ok_++;
            } else {
              this->rx_dropped_++;
            }
            this->last_rssi_ = rssi;
            last_frame = now_ms();
            break;
          }
          case Decoder::Result::ERROR:
            // A broken frame: its sender may still be on air, so the quiet
            // time before we transmit counts from here too
            this->rx_errors_++;
            last_frame = now_ms();
            break;
          default:
            break;
        }
      }
    }

    // Transmit only between frames, after a short quiet time
    uint32_t now = now_ms();
    // A frame's bytes come back to back (0.26 ms each). None for this long
    // (a steady carrier or idle line after a sync) ends it, or the decoder
    // would stay in the frame and block TX and recalibration for good.
    if (this->decoder_.in_frame() && now - last_byte > FRAME_STALL_MS) {
      this->decoder_.reset();
      this->rx_errors_++;
      last_frame = now;
    }
    Message tx;
    if (this->decoder_.in_frame() || now - last_frame < TX_GAP_MS) {
      // receiving: wait
    } else if (xQueueReceive(this->tx_queue_, &tx, 0) == pdTRUE) {
      this->transmit_(tx);
      last_frame = last_cal = uart_retry = now_ms();
    } else if (now - last_cal > CAL_INTERVAL_MS) {
      this->back_to_rx_();  // IDLE -> RX recalibrates against temperature drift
      uart_flush_input(this->uart_);
      this->decoder_.reset();
      last_cal = now;
    }
    vTaskDelay(pause);
  }
}

void RamsesGateway::transmit_(Message &msg) {
  std::vector<uint8_t> air = msg.to_air();

  // CC1101 in async TX modulates the GDO0 level; the UART on GDO0 adds the
  // 8N1 framing. Pauses between bytes are harmless (the line idles at 1).
  bool ok = this->radio_.enter_tx();
  if (ok) {
    ok = uart_write_bytes(this->uart_, air.data(), air.size()) == static_cast<int>(air.size()) &&
         uart_wait_tx_done(this->uart_, pdMS_TO_TICKS(250)) == ESP_OK;
    esp_rom_delay_us(100);  // last stop bit through the modulator
    if (!ok) {
      // Bytes may be left in the UART TX buffer: stop the modulator, then
      // restart the UART so they cannot go out with the next frame
      this->radio_.idle();
      uart_driver_delete(this->uart_);
      if (!this->start_uart_()) {
        this->uart_down_ = true;  // the radio task retries
        this->uart_errors_++;
      }
    }
  }

  // Straight back to RX: replies start 10-15 ms after our frame ends
  if (ok) {
    this->back_to_rx_();
  } else if (!this->radio_.configure()) {
    this->radio_errors_++;
  }
  if (!this->uart_down_)
    uart_flush_input(this->uart_);
  this->decoder_.reset();

  if (ok) {
    this->tx_ok_++;
    msg.echo = true;  // hosts (ramses_rf) wait for the echo of each command
  } else {
    this->tx_failed_++;
    msg.tx_failed = true;  // reported from the main loop
  }
  if (xQueueSend(this->rx_queue_, &msg, 0) != pdTRUE && ok)
    this->echo_lost_++;  // sent, but the host never hears of it
  // ramses_rf resends a command if its echo is not back within 50 ms
  App.wake_loop_threadsafe();
}

void RamsesGateway::on_shutdown() { this->stop_ = true; }

// Safe reboot (OTA, API, restart button): the main loop waits here, up to
// ESPHome's teardown timeout, until the radio task has idled the radio
bool RamsesGateway::teardown() { return this->task_ == nullptr || this->stopped_; }

// Last hook before the reset, also on a forced reboot (no teardown): the
// radio task finishes at most one frame (~50 ms) before it stops
void RamsesGateway::on_powerdown() { this->wait_radio_stopped_(300); }

void RamsesGateway::wait_radio_stopped_(uint32_t timeout_ms) {
  if (this->task_ == nullptr)
    return;
  this->stop_ = true;
  uint32_t start = now_ms();
  while (!this->stopped_ && now_ms() - start < timeout_ms)
    vTaskDelay(1);
}

void RamsesGateway::back_to_rx_() {
  if (this->radio_.enter_rx())
    return;
  // Not in RX (stuck calibrating?): reload everything and try once more
  if (!this->radio_.configure())
    this->radio_errors_++;
}

// ---------------------------------------------------------------------------
// Main loop: report frames to the UART consumer and callbacks

void RamsesGateway::loop() {
  if (this->rx_queue_ == nullptr)
    return;
  const bool host_read = this->host_read_;
  this->host_read_ = false;

  // Counted by the radio task, logged here (no logging in the radio task)
  if (uxQueueMessagesWaiting(this->rx_queue_) == 0) {
    if (this->radio_errors_ != this->radio_errors_logged_) {
      this->radio_errors_logged_ = this->radio_errors_;
      ESP_LOGW(TAG, "Radio did not return to RX (%u times so far)", (unsigned) this->radio_errors_logged_);
    }
    if (this->uart_errors_ != this->uart_errors_logged_) {
      this->uart_errors_logged_ = this->uart_errors_;
      ESP_LOGW(TAG, "UART%d restart after a TX timeout failed (%u times so far); retrying every second",
               (int) this->uart_, (unsigned) this->uart_errors_logged_);
    }
  }

  // 1. Callbacks and logging for the frames handed to the host on an earlier
  // pass: the consumer (serial_proxy, uart_tcp) has had its chance to read
  // them. Stop as soon as the radio task queues something (an echo): that is
  // delivered first, the rest waits for the next pass.
  size_t done = 0;
  while (done < this->pending_.size() && uxQueueMessagesWaiting(this->rx_queue_) == 0) {
    this->report_(this->pending_[done].first, this->pending_[done].second);
    done++;
  }
  this->pending_.erase(this->pending_.begin(), this->pending_.begin() + done);

  // No consumer (serial_proxy reads only while a client is subscribed):
  // don't keep old frames for whoever connects next, as if they were live.
  // The rest of a line the consumer has started stays: dropping it would join
  // that line's start to the next line if the same consumer reads again.
  if (!this->host_rx_.empty() && now_ms() - this->host_progress_ms_ > HOST_STALE_MS) {
    size_t before = this->host_rx_.size();
    this->drop_host_lines_(0);
    ESP_LOGV(TAG, "No reader for %u ms: dropped %u bytes", (unsigned) HOST_STALE_MS,
             (unsigned) (before - this->host_rx_.size()));
    this->host_progress_ms_ = now_ms();  // the kept rest waits another period
  }

  // 2. Hand new frames and echoes to the host. Nothing slow after this.
  Message msg;
  while (xQueueReceive(this->rx_queue_, &msg, 0) == pdTRUE) {
    std::string line = msg.to_text();
    if (!msg.tx_failed)  // no echo for a failed send: hosts retry after their timeout
      this->push_to_host_(line + "\r\n");
    this->pending_.emplace_back(msg, std::move(line));
  }
  // One more loop pass right away, so a consumer that ran before us in this
  // pass picks the lines up now (serial_proxy reads 256 bytes per pass), and
  // the pending work runs after it
  if (!this->pending_.empty() || (host_read && !this->host_rx_.empty()))
    App.wake_loop_threadsafe();
}

void RamsesGateway::report_(const Message &msg, const std::string &line) {
  if (msg.tx_failed) {
    ESP_LOGW(TAG, "TX failed: %s", line.c_str());
    this->tx_failed_callbacks_.call(msg);
    return;
  }
  this->frame_callbacks_.call(msg);
  this->line_callbacks_.call(line);
  // Frequency offset of the sender, so the configured frequency can be
  // checked per device
  if (msg.echo) {
    ESP_LOGD(TAG, "TX %s", line.c_str());
  } else {
    ESP_LOGD(TAG, "RX %s (%+.1f kHz)", line.c_str(), msg.freq_offset * (26000.0f / 16384.0f));
  }
}

bool RamsesGateway::send(const std::string &line) {
  Message msg;
  if (!msg.from_text(line)) {
    ESP_LOGW(TAG, "Invalid command: '%s'", line.c_str());
    return false;
  }
  return this->send(msg);
}

bool RamsesGateway::send(const Message &msg) {
  if (this->is_failed()) {
    ESP_LOGW(TAG, "Setup failed: not sending");
    return false;
  }
  if (this->tx_queue_ == nullptr) {
    ESP_LOGW(TAG, "Not set up yet: not sending");
    return false;
  }
  Message tx = msg;
  tx.echo = false;
  tx.tx_failed = false;
  tx.rssi = 0;
  tx.freq_offset = 0;
  if (tx.len > MAX_PAYLOAD) {  // before to_text(), which assumes a valid length
    ESP_LOGW(TAG, "Frame cannot be encoded: %04X payload of %u bytes (max %u)", (unsigned) tx.opcode, (unsigned) tx.len,
             (unsigned) MAX_PAYLOAD);
    return false;
  }
  // Like an HGI80 / evofw3: the host sends from 18:000730, we use our own ID.
  // Source slot only, as evofw3 (msg_change_addr(tx, 0, ...)) and ramses_rf
  // (which patches addr1 only) do.
  if ((tx.addr_mask & 1) && tx.address(0) == PLACEHOLDER_GATEWAY)
    this->gateway_.to_bytes(tx.addr[0]);
  if (tx.header() == 0xFF) {
    ESP_LOGW(TAG, "Frame cannot be encoded: %s", tx.to_text().c_str());
    return false;
  }

  if (xQueueSend(this->tx_queue_, &tx, 0) != pdTRUE) {
    this->tx_dropped_++;
    ESP_LOGW(TAG, "TX queue full, dropped: %s", tx.to_text().c_str());
    return false;
  }
  return true;
}

std::string RamsesGateway::process_line(const std::string &line) {
  size_t start = line.find_first_not_of(' ');
  if (start == std::string::npos)
    return "";
  if (line[start] == '!') {
    // evofw3 commands; ramses_rf only needs the version query
    if (line.compare(start, 2, "!V") == 0)
      return "# evofw3 0.7.1\r\n";
    return "# " + line.substr(start) + " not supported\r\n";
  }
  this->send(line);
  return "";
}

// ---------------------------------------------------------------------------
// UART interface: one evofw3 text line per frame, CR LF terminated

void RamsesGateway::push_to_host_(const std::string &text) {
  if (this->host_rx_.empty())
    this->host_progress_ms_ = now_ms();  // the wait for a reader starts now
  this->host_rx_.insert(this->host_rx_.end(), text.begin(), text.end());
  // Nobody reading: drop the oldest whole lines
  if (this->host_rx_.size() > HOST_RX_MAX)
    this->drop_host_lines_(HOST_RX_MAX);
}

// Drop the oldest whole lines until at most `keep` bytes are left. A line the
// consumer has started reading is kept to its end, so the consumer never gets
// the start of one line joined to another.
void RamsesGateway::drop_host_lines_(size_t keep) {
  auto start = this->host_rx_.begin();
  if (this->host_mid_line_) {
    start = std::find(this->host_rx_.begin(), this->host_rx_.end(), '\n');
    if (start == this->host_rx_.end())
      return;
    ++start;
  }
  while (this->host_rx_.size() > keep && start != this->host_rx_.end()) {
    auto nl = std::find(start, this->host_rx_.end(), '\n');
    start = this->host_rx_.erase(start, nl == this->host_rx_.end() ? nl : nl + 1);
  }
}

void RamsesGateway::write_array(const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; i++) {
    char c = static_cast<char>(data[i]);
    if (c == '\r' || c == '\n') {
      if (!this->host_line_.empty() && !this->host_discard_) {
        std::string reply = this->process_line(this->host_line_);
        if (!reply.empty())
          this->push_to_host_(reply);
      }
      this->host_line_.clear();
      this->host_discard_ = false;
    } else if (this->host_discard_) {
      // rest of an over-long line: dropped up to its end
    } else if (this->host_line_.size() < 512) {
      this->host_line_ += c;
    } else {
      this->host_line_.clear();  // no line end: garbage, also the rest of it
      this->host_discard_ = true;
    }
  }
}

bool RamsesGateway::peek_byte(uint8_t *data) {
  if (this->host_rx_.empty())
    return false;
  *data = this->host_rx_.front();
  return true;
}

bool RamsesGateway::read_array(uint8_t *data, size_t len) {
  if (this->host_rx_.size() < len)
    return false;
  std::copy(this->host_rx_.begin(), this->host_rx_.begin() + len, data);
  this->host_rx_.erase(this->host_rx_.begin(), this->host_rx_.begin() + len);
  if (len > 0) {
    this->host_mid_line_ = data[len - 1] != '\n';
    this->host_progress_ms_ = now_ms();
    this->host_read_ = true;
  }
  return true;
}

// ---------------------------------------------------------------------------
// Diagnostic sensors

#ifdef USE_SENSOR
void RamsesGateway::publish_diagnostics_() {
  if (this->frames_received_sensor_ != nullptr)
    this->frames_received_sensor_->publish_state(this->rx_ok_);
  if (this->receive_errors_sensor_ != nullptr)
    this->receive_errors_sensor_->publish_state(this->rx_errors_ + this->rx_dropped_);
  if (this->frames_sent_sensor_ != nullptr)
    this->frames_sent_sensor_->publish_state(this->tx_ok_);
  if (this->transmit_failures_sensor_ != nullptr)
    this->transmit_failures_sensor_->publish_state(this->tx_failed_ + this->tx_dropped_ + this->echo_lost_);
  if (this->last_rssi_sensor_ != nullptr)
    this->last_rssi_sensor_->publish_state(this->last_rssi_ > 0 ? -static_cast<float>(this->last_rssi_) : NAN);
}
#endif

}  // namespace ramses_gateway
}  // namespace esphome
