"""Solarman external component for ESPHome.

Connects an ESP32 directly to a Solarman/IGEN WiFi data logger dongle over the
local network (TCP port 8899, no Solarman Cloud / Home Assistant involved) and
reads Modbus registers from the inverter using the proprietary "Solarman V5"
frame format.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import network
from esphome.const import CONF_ID, CONF_IP_ADDRESS, CONF_PORT

CODEOWNERS = ["@you"]
DEPENDENCIES = ["network"]
AUTO_LOAD = ["socket"]
MULTI_CONF = True

solarman_ns = cg.esphome_ns.namespace("solarman")
Solarman = solarman_ns.class_("Solarman", cg.PollingComponent)

CONF_SERIAL_NUMBER = "serial_number"
CONF_MODBUS_ADDRESS = "modbus_address"
CONF_MAX_REGISTER_GAP = "max_register_gap"
# Shared with sensor.py / text.py / number.py platforms hanging off this hub
CONF_SOLARMAN_ID = "solarman_id"

# ip_address / serial_number are optional here: they can instead (or also) be
# set at runtime from the ESP's own web server via the `text` and `number`
# platforms below, and are persisted to flash so they survive reboots without
# needing Home Assistant or a recompile.
CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(Solarman),
        cv.Optional(CONF_IP_ADDRESS, default=""): cv.string_strict,
        cv.Optional(CONF_SERIAL_NUMBER, default=0): cv.uint32_t,
        cv.Optional(CONF_PORT, default=8899): cv.port,
        cv.Optional(CONF_MODBUS_ADDRESS, default=1): cv.uint8_t,
        # Registers this close together are fetched in one request; the unused
        # ones in between are ignored.
        cv.Optional(CONF_MAX_REGISTER_GAP, default=16): cv.int_range(min=0, max=59),
    }
).extend(cv.polling_component_schema("30s"))


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    cg.add(var.set_ip_address(config[CONF_IP_ADDRESS]))
    cg.add(var.set_port(config[CONF_PORT]))
    cg.add(var.set_serial_number(config[CONF_SERIAL_NUMBER]))
    cg.add(var.set_modbus_address(config[CONF_MODBUS_ADDRESS]))
    cg.add(var.set_max_register_gap(config[CONF_MAX_REGISTER_GAP]))
