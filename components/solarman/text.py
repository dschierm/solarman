"""Exposes the logger's IP address and serial number as editable text fields
in ESPHome's own web server (web_server component), so both can be changed
from a browser on the local network without Home Assistant, and persist
across reboots.

Both are implemented as `text` entities (not `number`) deliberately: the
serial number is a full uint32 (up to ~4.29 billion) and ESPHome's `number`
entity stores its value as a 32-bit float, which cannot represent integers
that large exactly -- it would silently corrupt the serial number. Text
avoids that entirely.
"""

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import text
from esphome.const import CONF_TYPE

from . import CONF_SOLARMAN_ID, Solarman, solarman_ns

SolarmanIpText = solarman_ns.class_("SolarmanIpText", text.Text, cg.Component)
SolarmanSerialText = solarman_ns.class_("SolarmanSerialText", text.Text, cg.Component)

TYPE_IP_ADDRESS = "ip_address"
TYPE_SERIAL_NUMBER = "serial_number"

CONFIG_SCHEMA = cv.typed_schema(
    {
        TYPE_IP_ADDRESS: text.text_schema(SolarmanIpText, mode="TEXT").extend(
            {cv.GenerateID(CONF_SOLARMAN_ID): cv.use_id(Solarman)}
        ),
        TYPE_SERIAL_NUMBER: text.text_schema(SolarmanSerialText, mode="TEXT").extend(
            {cv.GenerateID(CONF_SOLARMAN_ID): cv.use_id(Solarman)}
        ),
    },
    key=CONF_TYPE,
)


async def to_code(config):
    if config[CONF_TYPE] == TYPE_IP_ADDRESS:
        var = await text.new_text(config, min_length=0, max_length=15, pattern=r"^[0-9.]*$")
    else:
        var = await text.new_text(config, min_length=0, max_length=10, pattern=r"^[0-9]*$")

    await cg.register_component(var, config)
    hub = await cg.get_variable(config[CONF_SOLARMAN_ID])
    cg.add(var.set_parent(hub))
