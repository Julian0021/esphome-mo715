import esphome.codegen as cg
from esphome.components import button
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_MO715_ID, Mo715Cover, mo715_ns

CONF_CALIBRATION = "calibration"

Mo715CalibrationButton = mo715_ns.class_("Mo715CalibrationButton", button.Button)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MO715_ID): cv.use_id(Mo715Cover),
        cv.Required(CONF_CALIBRATION): button.button_schema(
            Mo715CalibrationButton,
            icon="mdi:timer-cog-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MO715_ID])
    btn = await button.new_button(config[CONF_CALIBRATION])
    cg.add(btn.set_parent(parent))
