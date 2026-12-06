# ramses_gateway: notes for AI assistants

ESPHome external component: HGI80/evofw3-compatible RAMSES II RF gateway on a CC1101,
ESP32 only (ESP-IDF drivers). Read [README.md](README.md) for usage and
[docs/DEVELOPMENT.md](docs/DEVELOPMENT.md) for design, protocol, timing and the TX
problems found in wlcrs/esphome-ramses.

## Layout

- `components/ramses_gateway/`: `cc1101.*` (radio driver), `decoder.*` (frames from the
  UART byte stream), `message.*` (binary/text/on-air conversion), `ramses_gateway.*`
  (radio task, UART interface for serial_proxy/uart_tcp, API), `__init__.py` (config),
  `sensor.py` (diagnostic sensors).
- `tests/`: host tests for `message.*` and `decoder.*` (`make -C tests`), run by
  `.github/workflows/tests.yml`. Keep those two files free of ESPHome/ESP-IDF includes.
- `examples/`: complete device configs, compiled by `.github/workflows/examples.yml`
  (minimum ESPHome, latest, beta) with the source line swapped for the local component.
  Keep the `source: github://Tomakava/esphome-ramses-gateway` line format that the
  workflow's `sed` matches, and the README examples table in step.

## Rules

- **Lint like ESPHome:** `.pre-commit-config.yaml`, `.clang-format`, `.yamllint` and the
  ruff settings in `pyproject.toml` are ESPHome's own; CI runs them. Run
  `pre-commit run --all-files` (or `prek`) before committing.
- **ESPHome APIs change between releases.** Check version-sensitive calls against the
  headers of the minimum supported version (`require_esphome_version` in `__init__.py`)
  as well as the latest; a build tree (`.esphome/build/<device>/src/esphome/...`) has
  the exact headers of the installed version.
- **Timing matters:** ramses_rf resends a command if its echo is not back within 50 ms
  during the handshake. Don't add work (logging, blocking calls) between transmitting
  and delivering the echo; keep the `App.wake_loop_threadsafe()` calls.
- Keep the radio settings fixed by the protocol (data rate, deviation, bandwidth,
  modulation) out of the YAML options.
- ramses_cc (ramses-rf/ramses_cc) forbids autonomous AI contributions and AI signatures
  in commits: don't open PRs or push there.
