"""Diagnostic sensors of the RAMSES II gateway (published every 60 s)."""

import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_SIGNAL_STRENGTH,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    STATE_CLASS_TOTAL_INCREASING,
    UNIT_DECIBEL_MILLIWATT,
)

from . import CONF_RAMSES_GATEWAY_ID, RamsesGateway

DEPENDENCIES = ["ramses_gateway"]

CONF_FRAMES_RECEIVED = "frames_received"
CONF_RECEIVE_ERRORS = "receive_errors"
CONF_FRAMES_SENT = "frames_sent"
CONF_TRANSMIT_FAILURES = "transmit_failures"
CONF_LAST_RSSI = "last_rssi"


def _counter(icon):
    return sensor.sensor_schema(
        icon=icon,
        accuracy_decimals=0,
        state_class=STATE_CLASS_TOTAL_INCREASING,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )


CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_RAMSES_GATEWAY_ID): cv.use_id(RamsesGateway),
        # Valid frames received since boot
        cv.Optional(CONF_FRAMES_RECEIVED): _counter("mdi:radio-tower"),
        # Frames dropped: bad Manchester code, checksum or length, or the queue
        # to the main loop full
        cv.Optional(CONF_RECEIVE_ERRORS): _counter("mdi:alert-circle-outline"),
        # Frames transmitted (and echoed) since boot
        cv.Optional(CONF_FRAMES_SENT): _counter("mdi:send"),
        # Frames not sent (radio did not enter TX, TX queue full), or sent but
        # their echo lost (queue to the main loop full)
        cv.Optional(CONF_TRANSMIT_FAILURES): _counter("mdi:close-circle-outline"),
        # RSSI of the most recent received frame
        cv.Optional(CONF_LAST_RSSI): sensor.sensor_schema(
            unit_of_measurement=UNIT_DECIBEL_MILLIWATT,
            accuracy_decimals=0,
            device_class=DEVICE_CLASS_SIGNAL_STRENGTH,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_RAMSES_GATEWAY_ID])
    for key in (
        CONF_FRAMES_RECEIVED,
        CONF_RECEIVE_ERRORS,
        CONF_FRAMES_SENT,
        CONF_TRANSMIT_FAILURES,
        CONF_LAST_RSSI,
    ):
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(getattr(parent, f"set_{key}_sensor")(sens))
