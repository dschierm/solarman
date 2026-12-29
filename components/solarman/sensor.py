import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import sensor

from . import CONF_SOLARMAN_ID, Solarman, solarman_ns

CONF_REGISTER = "register"
CONF_REGISTER_COUNT = "register_count"
CONF_FUNCTION_CODE = "function_code"
CONF_SIGNED = "signed"
CONF_WORD_ORDER = "word_order"
CONF_SCALE = "scale"
CONF_OFFSET = "offset"

SolarmanSensor = solarman_ns.class_("SolarmanSensor", sensor.Sensor)

CONFIG_SCHEMA = sensor.sensor_schema(SolarmanSensor).extend(
    {
        cv.GenerateID(CONF_SOLARMAN_ID): cv.use_id(Solarman),
        cv.Required(CONF_REGISTER): cv.uint16_t,
        cv.Optional(CONF_REGISTER_COUNT, default=1): cv.one_of(1, 2, int=True),
        # Modbus function code: 0x03 = Read Holding Registers, 0x04 = Read Input Registers
        cv.Optional(CONF_FUNCTION_CODE, default=4): cv.one_of(3, 4, int=True),
        # Which half of a 32-bit value (register_count: 2) comes in the first register
        cv.Optional(CONF_WORD_ORDER, default="high_first"): cv.one_of(
            "high_first", "low_first", lower=True
        ),
        cv.Optional(CONF_SIGNED, default=False): cv.boolean,
        cv.Optional(CONF_SCALE, default=1.0): cv.float_,
        cv.Optional(CONF_OFFSET, default=0.0): cv.float_,
    }
)


async def to_code(config):
    var = await sensor.new_sensor(config)
    hub = await cg.get_variable(config[CONF_SOLARMAN_ID])

    cg.add(var.set_register(config[CONF_REGISTER]))
    cg.add(var.set_register_count(config[CONF_REGISTER_COUNT]))
    cg.add(var.set_function_code(config[CONF_FUNCTION_CODE]))
    cg.add(var.set_low_word_first(config[CONF_WORD_ORDER] == "low_first"))
    cg.add(var.set_signed(config[CONF_SIGNED]))
    cg.add(var.set_scale(config[CONF_SCALE]))
    cg.add(var.set_offset(config[CONF_OFFSET]))
    cg.add(hub.register_sensor(var))
