#pragma once

#include "cc1101.h"
#include "decoder.h"
#include "message.h"

#include "esphome/components/uart/uart_component.h"
#include "esphome/core/automation.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#ifdef USE_SENSOR
#include "esphome/components/sensor/sensor.h"
#endif

#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include <atomic>
#include <deque>
#include <string>
#include <utility>
#include <vector>

namespace esphome {
namespace ramses_gateway {

// RAMSES II RF gateway. Towards ESPHome it is itself a UART carrying the
// evofw3 text line stream, so serial_proxy (Home Assistant) or uart_tcp
// (TCP clients) can expose it. Only one such consumer should read it.
class RamsesGateway : public Component, public uart::UARTComponent {
 public:
  void set_pins(int cs, int sck, int mosi, int miso, int gdo0, int gdo2) {
    this->cs_ = cs;
    this->sck_ = sck;
    this->mosi_ = mosi;
    this->miso_ = miso;
    this->gdo0_ = gdo0;
    this->gdo2_ = gdo2;
  }
  void set_uart_num(int num) { this->uart_ = static_cast<uart_port_t>(num); }
  void set_frequency(uint32_t hz) { this->frequency_ = hz; }
  void set_pa_power(uint8_t pa) { this->radio_.set_pa_power(pa); }
  void set_gateway_id(uint8_t cls, uint32_t id) {
    this->gateway_.cls = cls;
    this->gateway_.id = id;
    this->gateway_set_ = true;
  }
#ifdef USE_SENSOR
  void set_frames_received_sensor(sensor::Sensor *s) { this->frames_received_sensor_ = s; }
  void set_receive_errors_sensor(sensor::Sensor *s) { this->receive_errors_sensor_ = s; }
  void set_frames_sent_sensor(sensor::Sensor *s) { this->frames_sent_sensor_ = s; }
  void set_transmit_failures_sensor(sensor::Sensor *s) { this->transmit_failures_sensor_ = s; }
  void set_last_rssi_sensor(sensor::Sensor *s) { this->last_rssi_sensor_ = s; }
#endif

  void setup() override;
  void loop() override;
  void dump_config() override;
  float get_setup_priority() const override { return setup_priority::DATA; }
  // Before a reboot (OTA too): stop the radio task and leave the CC1101 in
  // IDLE. It keeps its power through an ESP reset, and would otherwise go on
  // transmitting if the reset came in the middle of a frame.
  void on_shutdown() override;
  bool teardown() override;
  void on_powerdown() override;

  // ---- Public API, also for other components built on this one ----
  // All callbacks run in the ESPHome main loop, never in the radio task.

  // Queue a frame for transmission. A source address of 18:000730 is replaced
  // by gateway_id(). Returns false if the line is invalid or the queue is full.
  bool send(const std::string &line);  // evofw3 text line
  bool send(const Message &msg);

  // Every received frame and every echo of our own transmissions (msg.echo);
  // msg.rssi is -dBm, 0 for echoes. Callable: void(const Message &).
  template<typename F> void add_on_frame_callback(F &&cb) { this->frame_callbacks_.add(std::forward<F>(cb)); }
  // The same, as evofw3 text lines (what the UART consumer receives).
  // Callable: void(const std::string &).
  template<typename F> void add_on_message_callback(F &&cb) { this->line_callbacks_.add(std::forward<F>(cb)); }
  // A queued frame that could not be transmitted (radio did not enter TX).
  // Callable: void(const Message &).
  template<typename F> void add_on_tx_failed_callback(F &&cb) { this->tx_failed_callbacks_.add(std::forward<F>(cb)); }

  const Address &gateway_id() const { return this->gateway_; }

  // One line from a host: "!" commands return their reply, frames are queued
  std::string process_line(const std::string &line);

  // ---- uart::UARTComponent: the line stream for serial_proxy / uart_tcp ----
  using uart::UARTComponent::write_array;
  void write_array(const uint8_t *data, size_t len) override;  // host -> gateway
  bool peek_byte(uint8_t *data) override;
  bool read_array(uint8_t *data, size_t len) override;  // gateway -> host
  size_t available() override { return this->host_rx_.size(); }
  // Lines are taken at once, so any amount fits. The base class returns
  // SIZE_MAX ("unknown"), and then paced_write_room() paces uart_tcp's writes
  // by baud rate (0 here): 1 byte per loop pass. serial_proxy only trims
  // writes longer than this.
  size_t available_for_write() override { return 1024; }
  uart::UARTFlushResult flush() override { return uart::UARTFlushResult::UART_FLUSH_RESULT_ASSUMED_SUCCESS; }
  void load_settings(bool dump_config) override {}  // baud rate etc. mean nothing here

 protected:
  void check_logger_conflict() override {}

  static void radio_task_entry_(void *arg);
  void radio_task_();
  void transmit_(Message &msg);
  void wait_radio_stopped_(uint32_t timeout_ms);
  void back_to_rx_();                                         // radio task: enter RX, reconfigure if that fails
  bool start_uart_();                                         // radio UART: configure pins and install the driver
  bool gdo_connected_(int gdo, int pin);                      // setup: does `pin` follow the CC1101's GDOx?
  void report_(const Message &msg, const std::string &line);  // callbacks and log
  void push_to_host_(const std::string &text);
  void drop_host_lines_(size_t keep);
#ifdef USE_SENSOR
  void publish_diagnostics_();
#endif

  // configuration
  int cs_{-1}, sck_{-1}, mosi_{-1}, miso_{-1}, gdo0_{-1}, gdo2_{-1};
  uart_port_t uart_{UART_NUM_1};
  uint32_t frequency_{868300000};
  Address gateway_{18, 730};
  bool gateway_set_{false};
  const char *gdo_problem_{nullptr};  // wiring check result, nullptr = GDO0 and GDO2 found

  // radio
  CC1101 radio_;
  Decoder decoder_;
  TaskHandle_t task_{nullptr};
  QueueHandle_t rx_queue_{nullptr};  // radio task -> loop (received + echoes)
  QueueHandle_t tx_queue_{nullptr};  // loop -> radio task
  uint32_t tx_ok_{0}, tx_failed_{0}, rx_ok_{0}, rx_errors_{0}, tx_dropped_{0};
  uint32_t rx_dropped_{0};    // received frames lost because rx_queue_ was full
  uint32_t echo_lost_{0};     // sent, but the echo did not fit in rx_queue_
  uint32_t radio_errors_{0};  // radio did not return to RX (after a reconfigure)
  uint32_t radio_errors_logged_{0};
  uint32_t uart_errors_{0};  // UART restart after a TX timeout failed
  uint32_t uart_errors_logged_{0};
  bool uart_down_{false};             // radio task only: UART restart failed, retrying
  std::atomic<bool> stop_{false};     // main loop -> radio task: shut down
  std::atomic<bool> stopped_{false};  // radio task -> main loop: radio idle, task gone
  uint8_t last_rssi_{0};              // -dBm of the last received frame, 0 = none yet

  // Frames already handed to the host, reported to callbacks and the log on
  // the next loop pass, after the consumer has had a chance to read them
  std::vector<std::pair<Message, std::string>> pending_;

  // host side of the UART interface
  std::deque<uint8_t> host_rx_;   // lines waiting to be read by the consumer
  std::string host_line_;         // partial command line from the consumer
  bool host_discard_{false};      // line too long: drop the rest up to its end
  bool host_mid_line_{false};     // the consumer has read part of the first line
  bool host_read_{false};         // the consumer read something since the last loop()
  uint32_t host_progress_ms_{0};  // last read, or when unread data started waiting

#ifdef USE_SENSOR
  sensor::Sensor *frames_received_sensor_{nullptr};
  sensor::Sensor *receive_errors_sensor_{nullptr};
  sensor::Sensor *frames_sent_sensor_{nullptr};
  sensor::Sensor *transmit_failures_sensor_{nullptr};
  sensor::Sensor *last_rssi_sensor_{nullptr};
#endif

  CallbackManager<void(const Message &)> frame_callbacks_;
  CallbackManager<void(const std::string &)> line_callbacks_;
  CallbackManager<void(const Message &)> tx_failed_callbacks_;
};

class MessageTrigger : public Trigger<std::string> {
 public:
  explicit MessageTrigger(RamsesGateway *parent) {
    parent->add_on_message_callback([this](const std::string &line) { this->trigger(line); });
  }
};

template<typename... Ts> class SendAction : public Action<Ts...> {
 public:
  explicit SendAction(RamsesGateway *parent) : parent_(parent) {}
  TEMPLATABLE_VALUE(std::string, command)

  void play(const Ts &...x) override { this->parent_->send(this->command_.value(x...)); }

 protected:
  RamsesGateway *parent_;
};

}  // namespace ramses_gateway
}  // namespace esphome
