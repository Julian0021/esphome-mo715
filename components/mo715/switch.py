import esphome.codegen as cg
from esphome.components import switch
import esphome.config_validation as cv
from esphome.const import ENTITY_CATEGORY_DIAGNOSTIC

from . import CONF_MO715_ID, Mo715Cover, mo715_ns

CONF_LOCK = "lock"
CONF_FAULT_DETECTION = "fault_detection"

Mo715Lock = mo715_ns.class_("Mo715Lock", switch.Switch)
Mo715FaultDetection = mo715_ns.class_("Mo715FaultDetection", switch.Switch)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(CONF_MO715_ID): cv.use_id(Mo715Cover),
        cv.Required(CONF_LOCK): switch.switch_schema(
            Mo715Lock, icon="mdi:lock", default_restore_mode="RESTORE_DEFAULT_OFF"
        ),
        cv.Optional(CONF_FAULT_DETECTION): switch.switch_schema(
            Mo715FaultDetection,
            icon="mdi:shield-alert-outline",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            default_restore_mode="RESTORE_DEFAULT_ON",
        ),
    }
)


async def to_code(config):
    parent = await cg.get_variable(config[CONF_MO715_ID])
    sw = await switch.new_switch(config[CONF_LOCK])
    cg.add(sw.set_parent(parent))
    cg.add(parent.set_lock_switch(sw))
    if CONF_FAULT_DETECTION in config:
        sw = await switch.new_switch(config[CONF_FAULT_DETECTION])
        cg.add(sw.set_parent(parent))
        cg.add(parent.set_fault_detection_switch(sw))
