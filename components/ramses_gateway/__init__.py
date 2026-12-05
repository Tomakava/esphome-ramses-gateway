"""RAMSES II RF gateway (HGI80 / evofw3 compatible) for a CC1101 on ESP32.

Towards ESPHome the gateway is itself a UART carrying the evofw3 text
line stream: expose it with serial_proxy (Home Assistant) or uart_tcp.
"""

import re

from esphome import automation, pins
import esphome.codegen as cg
from esphome.components import uart
from esphome.components.esp32 import get_esp32_variant
from esphome.components.esp32.const import (
    VARIANT_ESP32,
    VARIANT_ESP32P4,
    VARIANT_ESP32S3,
)
import esphome.config_validation as cv
from esphome.const import (
    CONF_BAUD_RATE,
    CONF_FREQUENCY,
    CONF_HARDWARE_UART,
    CONF_ID,
    CONF_INVERTED,
    CONF_LOGGER,
    CONF_MODE,
    CONF_NUMBER,
    CONF_ON_MESSAGE,
    CONF_OPEN_DRAIN,
    CONF_PULLDOWN,
    CONF_PULLUP,
    CONF_TRIGGER_ID,
)
import esphome.final_validate as fv

CODEOWNERS = ["@Tomakava"]
DEPENDENCIES = ["esp32"]
AUTO_LOAD = ["uart"]

ramses_gateway_ns = cg.esphome_ns.namespace("ramses_gateway")
RamsesGateway = ramses_gateway_ns.class_(
    "RamsesGateway", cg.Component, uart.UARTComponent
)
MessageTrigger = ramses_gateway_ns.class_(
    "MessageTrigger", automation.Trigger.template(cg.std_string)
)
SendAction = ramses_gateway_ns.class_("SendAction", automation.Action)

CONF_RAMSES_GATEWAY_ID = "ramses_gateway_id"
CONF_CS_PIN = "cs_pin"
CONF_SCK_PIN = "sck_pin"
CONF_MOSI_PIN = "mosi_pin"
CONF_MISO_PIN = "miso_pin"
CONF_GDO0_PIN = "gdo0_pin"
CONF_GDO2_PIN = "gdo2_pin"
CONF_UART_NUM = "uart_num"
CONF_GATEWAY_ID = "gateway_id"
CONF_COMMAND = "command"
CONF_OUTPUT_POWER = "output_power"

# CC1101 PATABLE values for 868 MHz (TI CC1101 datasheet, optimum PA
# settings table). Output power in dBm; "max" is about +11 dBm.
PA_TABLE_868 = {
    -30: 0x03,
    -20: 0x0F,
    -15: 0x1E,
    -10: 0x27,
    0: 0x50,
    5: 0x81,
    7: 0xCB,
    10: 0xC2,
    "max": 0xC0,
}
PA_DEFAULT = 0xC3  # ~+10 dBm, the value evofw3 / ramses_esp use


def validate_output_power(value):
    if isinstance(value, str) and value.lower() == "max":
        return "max"
    if isinstance(value, str):
        value = value.lower().replace("dbm", "").strip()
    value = cv.int_(value)
    if value not in PA_TABLE_868:
        options = ", ".join(str(k) for k in PA_TABLE_868)
        raise cv.Invalid(f"output_power must be one of: {options} (dBm)")
    return value


def validate_device_id(value):
    value = cv.string_strict(value)
    m = re.fullmatch(r"(\d{2}):(\d{6})", value)
    if not m or int(m.group(1)) > 63 or int(m.group(2)) > 0x3FFFF:
        raise cv.Invalid(
            "Expected a RAMSES device ID like '18:123456' (class <= 63, id <= 262143)"
        )
    return value


def _plain_pin(value):
    # The SPI and UART drivers take the bare pin number and configure the pin
    # themselves: inversion and pull-up/down/open-drain modes would be ignored
    if value.get(CONF_INVERTED):
        raise cv.Invalid("inverted is not supported on this pin", [CONF_INVERTED])
    mode = value.get(CONF_MODE) or {}
    for key in (CONF_PULLUP, CONF_PULLDOWN, CONF_OPEN_DRAIN):
        if mode.get(key):
            raise cv.Invalid(
                f"pin mode {key} is not supported on this pin", [CONF_MODE]
            )
    return value


OUTPUT_PIN = cv.All(pins.internal_gpio_output_pin_schema, _plain_pin)
INPUT_PIN = cv.All(pins.internal_gpio_input_pin_schema, _plain_pin)


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(RamsesGateway),
            cv.Required(CONF_CS_PIN): OUTPUT_PIN,
            cv.Required(CONF_SCK_PIN): OUTPUT_PIN,
            cv.Required(CONF_MOSI_PIN): OUTPUT_PIN,
            cv.Required(CONF_MISO_PIN): INPUT_PIN,
            # GDO0: CC1101 TX data input, driven by the ESP UART TX
            cv.Required(CONF_GDO0_PIN): OUTPUT_PIN,
            # GDO2: CC1101 RX data output, read by the ESP UART RX
            cv.Required(CONF_GDO2_PIN): INPUT_PIN,
            cv.Optional(CONF_UART_NUM, default=1): cv.int_range(min=0, max=4),
            # RAMSES II uses 868.3 MHz; the range leaves room for crystal
            # offsets and catches typos the CC1101 could not tune to
            cv.Optional(CONF_FREQUENCY, default="868.3MHz"): cv.All(
                cv.frequency, cv.float_range(min=860e6, max=870e6)
            ),
            # Default: the evofw3 value (~+10 dBm)
            cv.Optional(CONF_OUTPUT_POWER): validate_output_power,
            # Default: 18:xxxxxx from the MAC address, like ramses_esp/evofw3
            cv.Optional(CONF_GATEWAY_ID): validate_device_id,
            cv.Optional(CONF_ON_MESSAGE): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(MessageTrigger)}
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    # UARTComponent::available_for_write() (overridden here) and uart_tcp
    # arrived in 2026.10.0
    cv.require_esphome_version(2026, 10, 0),
)


# Hardware UARTs per ESP32 variant (LP UARTs not counted)
UART_COUNT = {VARIANT_ESP32: 3, VARIANT_ESP32S3: 3, VARIANT_ESP32P4: 5}


def _final_validate(config):
    num = config[CONF_UART_NUM]
    variant = get_esp32_variant()
    count = UART_COUNT.get(variant, 2)
    if num >= count:
        raise cv.Invalid(
            f"{variant} has UART0 to UART{count - 1} only", path=[CONF_UART_NUM]
        )
    full = fv.full_config.get()
    logger = full.get(CONF_LOGGER)
    logger_num = None
    if logger and logger.get(CONF_BAUD_RATE, 0) != 0:
        m = re.fullmatch(r"UART(\d)", str(logger.get(CONF_HARDWARE_UART, "")))
        if m:
            logger_num = int(m.group(1))
    if logger_num == num:
        raise cv.Invalid(
            f"UART{num} is used by the logger: choose another uart_num, or set "
            "the logger's hardware_uart elsewhere or its baud_rate to 0",
            path=[CONF_UART_NUM],
        )

    # ESPHome's uart: buses take ports in order from UART0, skipping only the
    # logger's hardware UART (IDFUARTComponent::setup), and cannot be moved.
    taken = []
    nxt = 0
    for _ in full.get(uart.DOMAIN) or []:
        if nxt == logger_num:
            nxt += 1
        taken.append(nxt)
        nxt += 1
    if num in taken:
        free = [n for n in range(count) if n not in taken and n != logger_num]
        hint = f"set uart_num: {free[0]}" if free else "no hardware UART is left"
        raise cv.Invalid(
            f"UART{num} is taken by a uart: bus (ESPHome assigns those ports in "
            f"order: {', '.join(f'UART{n}' for n in taken)}); {hint}",
            path=[CONF_UART_NUM],
        )

    # The CC1101 uses SPI2 directly. ESPHome's spi: gives SPI2 (interface
    # index 0) to the first hardware bus; the radio would then fail at boot.
    for bus in full.get("spi") or []:
        if bus.get("interface_index") == 0:
            raise cv.Invalid(
                "ramses_gateway uses SPI2, which a spi: bus also takes: set "
                "'interface: spi3' (if the chip has it) or 'interface: software' "
                "on that bus"
            )
    # SPI Ethernet (W5500, DM9051, ...) without spi_id sets up its own bus,
    # on SPI2 except on the classic ESP32 (validation fills in "interface")
    eth = full.get("ethernet")
    if isinstance(eth, dict) and "spi_id" not in eth and eth.get("interface") == "spi2":
        raise cv.Invalid(
            "ramses_gateway uses SPI2, which ethernet: also takes: set "
            "'interface: spi3' on ethernet (if the chip has it)"
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(
        var.set_pins(
            config[CONF_CS_PIN][CONF_NUMBER],
            config[CONF_SCK_PIN][CONF_NUMBER],
            config[CONF_MOSI_PIN][CONF_NUMBER],
            config[CONF_MISO_PIN][CONF_NUMBER],
            config[CONF_GDO0_PIN][CONF_NUMBER],
            config[CONF_GDO2_PIN][CONF_NUMBER],
        )
    )
    cg.add(var.set_uart_num(config[CONF_UART_NUM]))
    cg.add(var.set_frequency(int(round(config[CONF_FREQUENCY]))))
    pa = PA_TABLE_868.get(config.get(CONF_OUTPUT_POWER), PA_DEFAULT)
    cg.add(var.set_pa_power(pa))
    if CONF_GATEWAY_ID in config:
        cls, dev = config[CONF_GATEWAY_ID].split(":")
        cg.add(var.set_gateway_id(int(cls), int(dev)))

    for conf in config.get(CONF_ON_MESSAGE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [(cg.std_string, "x")], conf)


@automation.register_action(
    "ramses_gateway.send",
    SendAction,
    cv.Schema(
        {
            cv.GenerateID(): cv.use_id(RamsesGateway),
            cv.Required(CONF_COMMAND): cv.templatable(cv.string),
        }
    ),
    synchronous=True,
)
async def send_to_code(config, action_id, template_arg, args):
    parent = await cg.get_variable(config[CONF_ID])
    var = cg.new_Pvariable(action_id, template_arg, parent)
    templ = await cg.templatable(config[CONF_COMMAND], args, cg.std_string)
    cg.add(var.set_command(templ))
    return var
