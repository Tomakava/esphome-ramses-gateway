# ESPHome RAMSES II gateway

[![Tests](https://github.com/Tomakava/esphome-ramses-gateway/actions/workflows/tests.yml/badge.svg)](https://github.com/Tomakava/esphome-ramses-gateway/actions/workflows/tests.yml)
[![Examples](https://github.com/Tomakava/esphome-ramses-gateway/actions/workflows/examples.yml/badge.svg)](https://github.com/Tomakava/esphome-ramses-gateway/actions/workflows/examples.yml)
[![ESPHome external component](https://img.shields.io/badge/ESPHome-external%20component%20%E2%89%A5%202026.10-blue.svg)](https://esphome.io/components/external_components/)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)

An HGI80 / evofw3-compatible RAMSES II RF gateway as an ESPHome component, for a
CC1101 868 MHz module on any ESP32 variant (ESPHome 2026.10 or newer). Use it with
[ramses_cc](https://github.com/ramses-rf/ramses_cc), so Home Assistant can talk to
Honeywell evohome, Itho, Orcon, Nuaire, Zehnder and other RAMSES II devices.

It only passes frames through: decoding, device discovery and polling are left to
ramses_rf. That keeps the component small (about 1,400 lines instead of 5,600) and
leaves the rest of the ESP free for other ESPHome sensors.

## Features

- Receives all RAMSES II frames and reports them as evofw3 text lines with RSSI.
- Transmits commands from the host and echoes each one back, as ramses_rf expects.
- Replaces the host's placeholder gateway address `18:000730` with its own ID.
- The radio runs in its own FreeRTOS task. Both directions go through the ESP UART
  (CC1101 asynchronous serial mode), so timing does not depend on WiFi or ESPHome load.
- Towards ESPHome the gateway is itself a UART carrying the evofw3 line stream. ESPHome's
  own components connect it to the host: `serial_proxy` (Home Assistant, encrypted
  through the API) or `uart_tcp` (plain TCP).
- Configurable TX power and optional diagnostic sensors.
- `on_message` trigger and `ramses_gateway.send` action for automations, MQTT and
  buttons.

## Wiring

| CC1101 | ESP32 | Notes |
|---|---|---|
| VCC | 3V3 | |
| GND | GND | |
| CSN | any GPIO | `cs_pin` |
| SCK | any GPIO | `sck_pin` |
| MOSI (SI) | any GPIO | `mosi_pin` |
| MISO (SO) | any GPIO | `miso_pin` |
| GDO0 | any output GPIO | `gdo0_pin`: TX data into the radio |
| GDO2 | any input GPIO | `gdo2_pin`: RX data out of the radio |

The component uses SPI2 and one hardware UART (`uart_num`, default 1) directly. Both
are checked against the rest of the config: a `spi:` bus must use `interface: spi3` (where
the chip has it) or `interface: software`. The pins take no `inverted` or pull-up/down
modes. On ESP32-C3 and -S3 boards whose
USB goes through the chip's USB-serial, or ESP32 boards with a USB bridge on UART0, set
the logger to its usual UART and keep `uart_num: 1`.

At startup the component checks the wiring. Wrong SPI pins stop it with `No CC1101
found`. GDO0 and GDO2 swapped (in the wiring or in the pin numbers) also stop it, with a
`Wiring check` error, because the ESP would otherwise drive against the radio's GDO2
output. A GDO line that is not found on its pin gives a `Wiring check` warning: the
gateway still starts, but cannot send (GDO0) or receive (GDO2). The config summary
shows `Wiring check: GDO0 and GDO2 OK` when both are found. A pass covers only the
wiring: frequency and antenna are not tested.

## Examples

Complete configs in [`examples/`](examples/), ready to copy. Put `wifi_ssid`,
`wifi_password` and `api_encryption_key` in your `secrets.yaml` (OTA updates use the
same key), and check the pins against your board.

| File | Chip | Host connection | Status |
|---|---|---|---|
| [esp32-c3-devkitm.yaml](examples/esp32-c3-devkitm.yaml) | ESP32-C3 | serial proxy | tested on hardware |
| [esp32-c3-devkitm-tcp.yaml](examples/esp32-c3-devkitm-tcp.yaml) | ESP32-C3 | TCP (`uart_tcp`) | tested on hardware |
| [esp32-devkit.yaml](examples/esp32-devkit.yaml) | ESP32 | serial proxy | compiles in CI |
| [esp32-s3-devkitc.yaml](examples/esp32-s3-devkitc.yaml) | ESP32-S3 | serial proxy | tested on hardware with TCP ([#1](https://github.com/Tomakava/esphome-ramses-gateway/issues/1)) |
| [esp32-c6-devkitc.yaml](examples/esp32-c6-devkitc.yaml) | ESP32-C6 | serial proxy | compiles in CI |

CI compiles every example with ESPHome 2026.10.0 (the minimum) and the latest release.
If you run one of the untested ones on hardware, please open an issue so it can be
marked as tested.

## Configuration

The parts specific to this component; see [Examples](#examples) for complete configs.

```yaml
external_components:
  - source: github://Tomakava/esphome-ramses-gateway@v0.1.0
    components: [ramses_gateway]

esp32:
  board: esp32-c3-devkitm-1
  framework:
    type: esp-idf

ramses_gateway:
  id: ramses
  cs_pin: GPIO3
  sck_pin: GPIO6
  mosi_pin: GPIO7
  miso_pin: GPIO2
  gdo0_pin: GPIO5
  gdo2_pin: GPIO4
  # frequency: 868.3MHz       # tune per module, see the kHz offset in the RX log
  # output_power: 10          # dBm
  # gateway_id: "18:123456"   # default: derived from the MAC address
```

`@v0.1.0` pins a release, so a rebuild gives the same firmware. To update, change it
to the latest version on the [releases page](https://github.com/Tomakava/esphome-ramses-gateway/releases)
(watch the repository for releases to hear about them). Drop the `@...` to follow
`main`, the development version.

### Connecting the host

The gateway is a UART for exactly one consumer. Pick one of these:

**Home Assistant serial proxy** (encrypted through the ESPHome API, no open port). The
port appears in Home Assistant under the ESPHome device. ramses_cc must list ESPHome
serial proxy ports (`esphome-hass://...`), which current ramses_cc releases do not do
yet. Until then, use TCP.

```yaml
serial_proxy:
  - uart_id: ramses
    name: RAMSES gateway
    port_type: TTL
```

**TCP** with ESPHome's `uart_tcp` (one client, plain TCP; use `allowed_ips` and a trusted
network). In ramses_cc: `serial_port: socket://ramses-gateway.local:6638`. Works with
any ramses_cc / ramses_rf version and other tools that accept a `socket://` URL.

```yaml
uart_tcp:
  - uart_id: ramses
    role: server
    port: 6638
    allowed_ips: [192.168.1.10]   # your Home Assistant
```

**After the ESP restarts** (OTA update, power loss), ramses_cc does not reconnect by
itself over either connection: its entities stay unavailable until you reload the
integration. ramses_rf only reconnects when it has more than one port, so this is on
the ramses_cc / ramses_rf side, not the gateway's.

### Options

| Option | Default | Description |
|---|---|---|
| `cs_pin`, `sck_pin`, `mosi_pin`, `miso_pin` | required | SPI pins |
| `gdo0_pin` | required | ESP output to CC1101 GDO0 (TX data) |
| `gdo2_pin` | required | ESP input from CC1101 GDO2 (RX data) |
| `uart_num` | `1` | Hardware UART used for the radio data. Checked against the chip (ESP32-C3 has UART0 and UART1 only), the logger's `hardware_uart` and the ports ESPHome gives any `uart:` buses (in order from UART0, skipping the logger's) |
| `frequency` | `868.3MHz` | Carrier frequency. CC1101 modules' crystals vary. Each `RX` line in the debug log ends with the sender's offset in kHz: add it to `frequency` (for example `+34.9 kHz` at 868.325 MHz → `868.360MHz`), so that commands reach the devices. Accepted range 860–870 MHz. |
| `output_power` | about 10 dBm | TX power in dBm: `-30`, `-20`, `-15`, `-10`, `0`, `5`, `7`, `10` or `max` (about 11 dBm). All are within the EU limit for 868.0–868.6 MHz (14 dBm). |
| `gateway_id` | from MAC | Device ID used in place of `18:000730` |
| `on_message` | | Called with each received frame and each echo (`x` is the text line) |

### Diagnostic sensors

All optional, published every 60 seconds, shown under the device's Diagnostic section
in Home Assistant. Counters start at zero at boot.

```yaml
sensor:
  - platform: ramses_gateway
    frames_received:
      name: "RF frames received"
    receive_errors:
      name: "RF receive errors"
    frames_sent:
      name: "RF frames sent"
    transmit_failures:
      name: "RF transmit failures"
    last_rssi:
      name: "RF last RSSI"
```

| Sensor | Description |
|---|---|
| `frames_received` | Valid frames received |
| `receive_errors` | Frames dropped (bad Manchester code, checksum or length, or the queue to the main loop full). A rising count points to interference or a weak signal. |
| `frames_sent` | Frames transmitted |
| `transmit_failures` | Frames not sent (the radio did not enter TX, or the TX queue was full), or sent but their echo lost |
| `last_rssi` | Signal strength of the most recent received frame, in dBm |

### Action

```yaml
button:
  - platform: template
    name: "Fan boost"
    on_press:
      - ramses_gateway.send:
          command: " I --- 37:111111 32:153289 --:------ 22F1 003 000307"
```

The command is an evofw3 text line: `VERB SEQ ADDR0 ADDR1 ADDR2 CODE LEN PAYLOAD`.

## Building on this component

Other ESPHome components (device entities, decoders, pollers) can use the gateway as their
radio instead of driving a CC1101 themselves. They work alongside the UART consumer:
every frame and echo goes to every listener, and all senders share one TX queue.

```python
# your_component/__init__.py
import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components.ramses_gateway import CONF_RAMSES_GATEWAY_ID, RamsesGateway
from esphome.const import CONF_ID

DEPENDENCIES = ["ramses_gateway"]

my_ns = cg.esphome_ns.namespace("my_component")
MyComponent = my_ns.class_("MyComponent", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(MyComponent),
        cv.GenerateID(CONF_RAMSES_GATEWAY_ID): cv.use_id(RamsesGateway),
        # ...
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    gw = await cg.get_variable(config[CONF_RAMSES_GATEWAY_ID])
    cg.add(var.set_gateway(gw))
```

```cpp
#include "esphome/components/ramses_gateway/ramses_gateway.h"
using namespace esphome::ramses_gateway;

gw->add_on_frame_callback([this](const Message &msg) {
  if (msg.echo) return;                       // our own TX, confirmed sent
  if (msg.opcode == 0x31DA && msg.address(0) == Address{32, 153289}) { /* ... */ }
});
gw->add_on_tx_failed_callback([](const Message &msg) { /* retry or report */ });

const uint8_t payload[] = {0x00, 0x03, 0x07};
gw->send(Message::command(Verb::I, Address{18, 730}, Address{32, 153289}, 0x22F1, payload, 3));
```

| API | Description |
|---|---|
| `send(const Message &)` / `send(const std::string &)` | Queue a frame; `18:000730` as source becomes `gateway_id()`. Returns `false` if it is invalid or the queue is full. |
| `add_on_frame_callback(fn(const Message &))` | Every received frame (`rssi` in -dBm) and every echo (`echo == true`) |
| `add_on_message_callback(fn(const std::string &))` | The same, as evofw3 text lines |
| `add_on_tx_failed_callback(fn(const Message &))` | A queued frame the radio could not send (no echo follows) |
| `gateway_id()` | The gateway's own device ID |

All callbacks run in the ESPHome main loop. `Message` is plain data: verb, up to three
addresses, optional sequence number, opcode, payload (max 64 bytes) and RSSI.

## Line format

Received (RSSI in -dBm, `000` = echo of our own transmission):

```
052 RP --- 32:153289 18:123456 --:------ 10D0 006 004D5AAB0000
000 RQ --- 18:123456 32:153289 --:------ 10D0 001 00
```

`!V` returns the version line ramses_rf looks for (`# evofw3 0.7.1`). Other `!` commands
are answered as not supported. Unread lines are kept up to 4 KB, then the oldest are
dropped. Lines nobody reads for 2 s are dropped too, like a serial port that is not
open: serial_proxy reads only while a client is subscribed, and a client that connects
later should not get old frames as if they were live.

## Credits

- [wlcrs/esphome-ramses](https://github.com/wlcrs/esphome-ramses) (MIT): an earlier ESPHome
  RAMSES component. This project began as fixes to it and was then rewritten; the YAML
  pin option names are kept the same.
- [ramses_esp](https://github.com/IndaloTech/ramses_esp) by Peter Price and
  [evofw3](https://github.com/ghoti57/evofw3) by ghoti57: the CC1101 settings and the
  frame format.
- [ramses_rf / ramses_cc](https://github.com/ramses-rf): the host side.

## License

MIT, see [LICENSE](LICENSE).
