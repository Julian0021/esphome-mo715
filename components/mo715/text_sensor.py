import esphome.codegen as cg
from esphome.components import text_sensor
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_MO715_ID, Mo715Cover

CONF_CALIBRATION = "calibration"
CONF_FAULT = "fault"

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MO715_ID): cv.use_id(Mo715Cover),
        cv.Required(CONF_CALIBRATION): text_sensor.text_sensor_schema(
            icon="mdi:timer-cog-outline", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        cv.Optional(CONF_FAULT): text_sensor.text_sensor_schema(
            icon="mdi:alert-outline", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MO715_ID])
    sens = await text_sensor.new_text_sensor(config[CONF_CALIBRATION])
    cg.add(parent.set_calibration_sensor(sens))
    if CONF_FAULT in config:
        sens = await text_sensor.new_text_sensor(config[CONF_FAULT])
        cg.add(parent.set_fault_sensor(sens))
