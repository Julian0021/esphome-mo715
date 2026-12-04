import esphome.codegen as cg
from esphome.components import sensor
import esphome.config_validation as cv
from esphome.const import (
    DEVICE_CLASS_CURRENT,
    DEVICE_CLASS_DURATION,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_AMPERE,
    UNIT_SECOND,
)

from . import CONF_MO715_ID, Mo715Cover

CONF_CURRENT_OPEN = "current_open"
CONF_CURRENT_CLOSE = "current_close"
CONF_LAST_RUN_TIME = "last_run_time"
CONF_TRAVEL_TIME_OPEN = "travel_time_open"
CONF_TRAVEL_TIME_CLOSE = "travel_time_close"

_current = sensor.sensor_schema(
    unit_of_measurement=UNIT_AMPERE,
    accuracy_decimals=2,
    device_class=DEVICE_CLASS_CURRENT,
    state_class=STATE_CLASS_MEASUREMENT,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

_duration = sensor.sensor_schema(
    unit_of_measurement=UNIT_SECOND,
    accuracy_decimals=1,
    device_class=DEVICE_CLASS_DURATION,
    entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MO715_ID): cv.use_id(Mo715Cover),
        cv.Optional(CONF_CURRENT_OPEN): _current,
        cv.Optional(CONF_CURRENT_CLOSE): _current,
        cv.Optional(CONF_LAST_RUN_TIME): _duration,
        cv.Optional(CONF_TRAVEL_TIME_OPEN): _duration,
        cv.Optional(CONF_TRAVEL_TIME_CLOSE): _duration,
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MO715_ID])
    for key, setter in (
        (CONF_CURRENT_OPEN, "set_current_open_sensor"),
        (CONF_CURRENT_CLOSE, "set_current_close_sensor"),
        (CONF_LAST_RUN_TIME, "set_last_run_time_sensor"),
        (CONF_TRAVEL_TIME_OPEN, "set_travel_time_open_sensor"),
        (CONF_TRAVEL_TIME_CLOSE, "set_travel_time_close_sensor"),
    ):
        if key in config:
            sens = await sensor.new_sensor(config[key])
            cg.add(getattr(parent, setter)(sens))
