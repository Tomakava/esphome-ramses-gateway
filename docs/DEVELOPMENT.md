# Development notes

Background, findings and decisions behind `ramses_gateway`. The README covers usage.

## Design

```
CC1101 --GDO2--> ESP UART RX --> radio task: Decoder --> rx_queue --> main loop --> UART consumer
       <--GDO0-- ESP UART TX <-- radio task: transmit_() <-- tx_queue <-- send()   <-- (serial_proxy / uart_tcp)
```

- **Radio task** (FreeRTOS, priority 10) owns the CC1101 (SPI2), the radio UART and the
  decoder. It polls the UART without blocking and sleeps 1 ms between passes.
- **Main loop** (`RamsesGateway::loop`) turns frames into evofw3 text lines for the UART
  consumer and the callbacks. All callbacks run here, one pass after the line went to the
  consumer, so callbacks and logging never delay an echo.
- **Towards ESPHome** the gateway is itself a `uart::UARTComponent`, for one consumer:
  `serial_proxy` (HA, encrypted through the API) or `uart_tcp` (plain TCP). A UART has a
  single receive buffer, so two consumers would split the lines between them.
- **CC1101 in asynchronous serial mode** (`PKTCTRL0` 0x32) in both directions. The CC1101
  only modulates and demodulates. The ESP UART does all 8N1 framing at 38400 baud:
  RX = demodulated data on GDO2 (`IOCFG2` 0x0D), TX = UART TX drives GDO0 (`IOCFG0`
  0x2E, high-Z, so the CC1101 never drives that pin).

### Why a radio task, not the main loop

At 38400 baud a byte takes 0.26 ms: a typical frame is about 14 ms on air, the largest
(185 line bytes) about 48 ms. ESPHome's loop runs about every 16 ms and other
components can hold it for tens to hundreds of ms. With everything in `loop()`:

- **Missed replies (the main problem).** After a transmission the radio must be back in
  RX at once: replies start 10-15 ms after our frame ends. Waiting for the UART inside
  `loop()` stalls the loop 14-48 ms per frame; checking for TX done on a later pass
  returns to RX too late for the start of the reply (lost `RP` to our `RQ`).
- **Collisions.** The "not mid-frame and 50 ms quiet" check before transmitting is up to
  one loop pass out of date.
- **Echo deadline.** ramses_rf resends if the echo is not back within 50 ms; a slow pass
  of any other component causes duplicate sends.
- **Wrong RSSI.** In asynchronous mode the CC1101 has no per-frame RSSI, only a live
  value. The task reads it on the sync word while the sender is still on air; from the
  loop the frame has often ended and the reading is noise.
- **UART overflow.** The radio outputs noise continuously; the 1024-byte RX buffer lasts
  about 270 ms of loop stall (could be enlarged).
- **CPU.** Decoding about 3840 bytes/s of noise would run on the main loop.

Recalibration, counters and the decoding itself would be fine in the loop; transmit and
the switch back to RX are not.

### Why not ESPHome's `spi:` component

The CC1101 is driven through ESP-IDF `spi_master` directly:

- All CC1101 access (RSSI on sync, RX/TX switching, recalibration) happens in the radio
  task. ESPHome's `SPIDevice` is meant for the main loop; with another device on the same
  bus, nothing would serialize the two threads.
- Moving that access into the loop brings back the timing problems above.
- ESPHome's SPI API has changed between releases; one fewer version-sensitive dependency.

What `spi:` would bring: standard pin configuration and validation, and sharing the bus
with other devices (which is exactly the threading problem). No portability gain: the
radio UART and the task are ESP32-specific anyway. Hence SPI2 is reserved for this
component (README, Wiring): config validation rejects a `spi:` bus that ESPHome would
put on SPI2 (`interface_index` 0).

### Wiring check at startup

SPI wiring is checked by reading the CC1101 version (0x00/0xFF: no chip, setup fails).
The GDO lines are not on SPI, and a wrong one would otherwise fail silently: no frames
received (GDO2), or "sent" frames the radio never modulates (GDO0). So `setup()`, before
`configure()` and the UART, has the CC1101 drive each GDO high and low (`IOCFGx` 0x6F /
0x2F, the other GDO high-Z) and reads the ESP pin, with its weak pull set against the
expected level so an open line fails. Both ESP pins are inputs meanwhile.

- `gdo0_pin` follows GDO2 (swapped): setup fails. Otherwise the UART TX would drive
  against the GDO2 output for good. This is a positive reading, so a false alarm is
  unlikely; the ESP pins stay inputs.
- A GDO not found only sets a warning (log, `dump_config`, status flag): a false alarm
  there must not stop a gateway that works.

## RAMSES II on air

- 868.3 MHz, GFSK, 38.4 kbaud, deviation about 50 kHz.
- Each byte is sent 8N1. Frame: 20 × `0x55` preamble, sync `FF 00`, header `33 55 53`,
  data as Manchester-coded nibbles (high nibble first, one line byte per nibble),
  trailer `0x35`, training `0x55`.
- The receiver matches `00 33 55 53`. The UART realigns on the `FF 00` pattern.
- Data: header byte (verb, address mode, param flags), up to 3 addresses (3 bytes each:
  6-bit class, 18-bit id), optional param bytes, opcode, length, payload (max 64 here),
  checksum (all bytes sum to 0).

## Findings: TX problems in wlcrs/esphome-ramses

Transmitting did not work in any commit of wlcrs/esphome-ramses (checked against its
git history). Each item
below was fixed and tested on hardware.

| Problem | Effect | Fix |
|---|---|---|
| No UART start/stop bits added in the FIFO TX path | Receivers cannot decode the frame | Let the ESP UART do the framing (async serial mode) |
| `PATABLE` written with single writes | Each write lands in entry 0, so the trailing zeros leave power at 0x00. Readback showed `PATABLE[0]=0x00` | Burst-write the 8-byte table |
| SPI at 10 MHz | CC1101 burst access is specified up to 6.5 MHz; garbled bursts | 5 MHz |
| `spi_write_bytes` received `len` bytes into a 1-byte status variable | Stack overflow, crash ("Instruction access fault") after the first burst write | Receive buffer of `len` bytes |
| Full register rewrite plus log lines before RX was re-enabled after TX | About 40% of replies lost: devices answer 10–15 ms after our frame ends | Go straight back to RX (`SIDLE`, `SRX`), log afterwards. 31/31 replies |
| RSSI read after the trailer | Bimodal values (51 vs 85–102): sometimes the noise floor | Read RSSI when the sync word is detected. Stable 50–51 |
| Length above the maximum sent the RX state machine to ABORT | RX stalled until the next TX | Drop the frame and look for the next sync word |
| No echo of transmitted frames, no `18:000730` substitution, no `!V` | ramses_rf repeats its handshake and never learns the gateway ID | Echo with RSSI `000`; replace `18:000730` with the gateway ID; answer `!V` |

A `00 FF 00 00` prefix before the frame (copied from ramses_esp's FIFO path) made no
measurable difference and is not used.

## Host protocol (ramses_rf / ramses_cc)

- Lines are evofw3 text: `RSSI VERB SEQ ADDR0 ADDR1 ADDR2 CODE LEN PAYLOAD`, CR LF
  terminated. Echoes of our own frames carry RSSI `000`.
- **Handshake ("puzzle"):** on connect, ramses_rf sends
  `I --- 18:000730 63:262142 --:------ 7FFF 015 0010<ms timestamp, 12 hex><"v0.61.4" in hex>`
  and waits for the echo with the same payload. The echo's source is the gateway ID.
  Code `7FFF` is not used by devices; `63:262142` is a broadcast nobody acts on.
- **Timing:** ramses_rf resends the puzzle every **50 ms** (`_SIGNATURE_GAP_SECS`, up to
  40 tries) until the echo arrives. Normal commands wait up to 3 s for the echo and 3 s
  for the reply (`DEFAULT_ECHO_TIMEOUT`, `DEFAULT_RPLY_TIMEOUT`).
- The 79-byte puzzle frame takes about 21 ms on air. Echoes therefore reach the host
  only within 50 ms if nothing else waits: the radio task calls
  `App.wake_loop_threadsafe()` after queueing a frame or echo, and the loop wakes once
  more after delivering, so serial_proxy picks the lines up in the same pass. Callbacks
  (`on_message`) and the `RX`/`TX` log lines for a frame run on the pass after that. Without
  this, ESPHome's 16 ms loop ticks made ramses_rf send the puzzle 5 times over the
  serial proxy; with it, once.
- ramses_rf identifies the gateway with the puzzle by default
  (`SignaturePolicy.IMMEDIATE`); the evofw3 `!I` command is opt-in and not implemented.
- TX waits for 50 ms of quiet after any frame (`TX_GAP_MS`), including our own, so a
  reply to our request is not overrun.

## Home Assistant serial proxy

- ESPHome `serial_proxy` talks only through the abstract `uart::UARTComponent`
  interface, so any component implementing it can be exposed. Experimental in ESPHome.
- HA lists proxy ports in `usb.async_scan_serial_ports(hass)` as `esphome-hass://` URLs
  and registers a serialx URI handler for that scheme. ramses_rf opens ports with
  serialx, so the transport works unchanged.
- ramses_cc 0.61.5 lists ports with the older `usb.scan_serial_ports()` (local ports
  only) and its manual-entry check rejects `esphome-hass://`, so it does not support
  serial proxy ports yet. Until it does, connect over TCP (`socket://`).

## CC1101 notes

- Register values are those of evofw3 and ramses_esp (Peter Price), which are TI
  SmartRF values for 38.4 kbaud GFSK with a 270 kHz RX filter (`TEST2`/`TEST1`
  0x81/0x35 for filters below 325 kHz). ESPHome's `cc1101` component writes the reset
  values there (0x88/0x31) and uses a different IF, AGC target and FOC gating.
  `FREQ2..0` are computed from `frequency` (rounded).
- Module crystals vary. The frequency offset compensation corrects up to about
  ±67 kHz (`FOCCFG` limit BW/4) in RX, but not in TX, so a wrong `frequency` breaks
  sending first. The `RX` debug line ends with the sender's offset from `FREQEST`
  (read at the sync word, 26 MHz / 2^14 = 1.59 kHz steps; positive = sender above
  us). One test module showed +34.9 kHz at 868.325 MHz and 0.0 kHz at 868.360 MHz.
- `MCSM0` 0x18 recalibrates the synthesizer on every IDLE → RX/TX. When idle, the radio
  task also re-enters RX every 30 s to follow temperature drift. Like a transmission,
  this waits for 50 ms of quiet: no frame, no broken frame and no preamble
  (`0x55 0x55`, about 5 ms before a sync word). If the radio does not reach RX, it is
  reconfigured once; failures are counted and logged from the main loop.
- A TX that times out in `uart_wait_tx_done` leaves bytes in the UART TX buffer: the
  radio goes to IDLE and the UART driver is reinstalled before the next frame.
- The CC1101 keeps its power through an ESP reset. Before a reboot (OTA, API, restart
  button) `on_shutdown()` asks the radio task to stop; it finishes the frame it is
  sending, puts the radio in IDLE and deletes itself. `teardown()` waits for that on a
  safe reboot, `on_powerdown()` (up to 300 ms) on a forced one. Without it, a reset in
  the middle of a frame would leave the CC1101 transmitting whatever the floating GDO0
  pin reads until the new firmware resets it.
- A frame with no byte for 20 ms is dropped as a receive error. Its bytes come back to
  back; without this, a steady carrier or idle line after a sync word would keep the
  decoder in the frame, which blocks TX and recalibration.
- `available_for_write()` returns a fixed 1024: the base class otherwise paces writes
  by baud rate, and with none set `uart_tcp` would pass on one byte per loop pass.
- Status registers (`RSSI`, `MARCSTATE`, `TXBYTES`) need the burst bit when read.
- `output_power` maps dBm to `PATABLE` values for 868 MHz from the TI datasheet's
  optimum PA table; they agree with the measured table in ESPHome's `cc1101pa.h`
  (TI DN013): 0xC3 = 9.6 dBm (the evofw3 default), 0xC0 = 10.7 dBm ("max").
- EU limit for 868.0–868.6 MHz: 25 mW (14 dBm), 1% duty cycle.

## Testing

### Host tests

`tests/test_ramses_gateway.cpp` covers the code that does not need the ESP32:
`message.*` (Manchester code, addresses, header and checksum, text parsing and
formatting, on-air frame) and `decoder.*` (frames in a noisy byte stream, corrupted,
odd-length, truncated and oversized frames). Run it with `make -C tests` (any C++17
compiler; built with AddressSanitizer and UBSan). GitHub Actions runs it on every push
with g++ and clang++ in C++17 and C++20 (`.github/workflows/tests.yml`).

Add a test when changing the frame format or the text parser: a frame that is decoded
or parsed wrongly is passed to ramses_rf without any error.

### On the device

No automated tests run on the device; the hardware test is:

1. Boot log: `CC1101 version 0x14, PATABLE[0]=0xC3`, the gateway ID.
2. Received frames appear as `RX 0xx ... (+n.n kHz)` at DEBUG level. The offset of
   each device should be steady and within a few kHz of 0.
3. A template button with `ramses_gateway.send` and a request to a known device (for
   example `RQ --- 37:111111 <device> --:------ 10D0 001 00`) gets an `RP` reply.
4. ramses_cc connects: one `TX 000 ... 7FFF ...` line, then normal traffic.
5. Diagnostic sensors: receive errors stay low compared with frames received.

## Possible future work

- **ESPHome-native radio:** use ESPHome's `cc1101` component (it has GFSK, symbol rate,
  deviation, bandwidth, output power, and a non-packet mode with `begin_tx()` and
  `begin_rx()`) plus an ESPHome `uart:` on GDO0/GDO2. The component would shrink to the
  protocol and run on any ESPHome platform. Gaps: cc1101 has no RSSI getter (needs a
  small upstream PR); it has its own `loop()` and an ISR without locking, so TX/RX would
  move into the main loop, where RSSI sampled at sync can be up to 16 ms late. Its
  computed AGC/FOC/BS registers differ from evofw3's tuned values. Subclassing cc1101
  was rejected: it relies on internals that are not a stable API.
- `!I` (gateway ID query) for ramses_rf's `ID_COMMAND` policy.
