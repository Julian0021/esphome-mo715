import esphome.codegen as cg
from esphome.components import binary_sensor
import esphome.config_validation as cv
from esphome.const import DEVICE_CLASS_RUNNING, ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_MO715_ID, Mo715Cover

CONF_MOTOR_OPEN = "motor_open"
CONF_MOTOR_CLOSE = "motor_close"
CONF_LIMIT_OPEN = "limit_open"
CONF_LIMIT_CLOSED = "limit_closed"

_limit = binary_sensor.binary_sensor_schema(entity_category=ENTITY_CATEGORY_DIAGNOSTIC)
_motor = binary_sensor.binary_sensor_schema(
    device_class=DEVICE_CLASS_RUNNING, entity_category=ENTITY_CATEGORY_DIAGNOSTIC
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MO715_ID): cv.use_id(Mo715Cover),
        cv.Optional(CONF_MOTOR_OPEN): _motor,
        cv.Optional(CONF_MOTOR_CLOSE): _motor,
        cv.Optional(CONF_LIMIT_OPEN): _limit,
        cv.Optional(CONF_LIMIT_CLOSED): _limit,
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MO715_ID])
    for key, setter in (
        (CONF_MOTOR_OPEN, "set_motor_open_sensor"),
        (CONF_MOTOR_CLOSE, "set_motor_close_sensor"),
        (CONF_LIMIT_OPEN, "set_limit_open_sensor"),
        (CONF_LIMIT_CLOSED, "set_limit_closed_sensor"),
    ):
        if key in config:
            bs = await binary_sensor.new_binary_sensor(config[key])
            cg.add(getattr(parent, setter)(bs))
