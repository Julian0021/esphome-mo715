import esphome.codegen as cg
from esphome.components import cover, esp32
import esphome.config_validation as cv

from . import Mo715Cover

AUTO_LOAD = ["sensor", "binary_sensor", "switch", "button", "text_sensor"]

CONF_PULSE_DURATION = "pulse_duration"
CONF_RELAY_RELEASE_TIME = "relay_release_time"
CONF_RESTART_DELAY = "restart_delay"
CONF_START_TIMEOUT = "start_timeout"
CONF_MV_PER_AMPERE = "mv_per_ampere"
CONF_MOTOR_THRESHOLD = "motor_threshold"
CONF_MAX_CURRENT = "max_current"
CONF_TRAVEL_TIME_OPEN = "travel_time_open"
CONF_TRAVEL_TIME_CLOSE = "travel_time_close"

CONFIG_SCHEMA = (
    cover.cover_schema(Mo715Cover)
    .extend(
        {
            cv.Optional(
                CONF_PULSE_DURATION, default="220ms"
            ): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50), max=cv.TimePeriod(milliseconds=500)),
            ),
            cv.Optional(CONF_RELAY_RELEASE_TIME, default="50ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=50)),
            ),
            cv.Optional(CONF_RESTART_DELAY, default="600ms"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(milliseconds=600)),
            ),
            cv.Optional(CONF_START_TIMEOUT, default="6s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_MV_PER_AMPERE, default=49.9): cv.positive_float,
            cv.Optional(CONF_MOTOR_THRESHOLD, default=0.8): cv.positive_float,
            cv.Optional(CONF_MAX_CURRENT, default=2.0): cv.positive_float,
            cv.Optional(CONF_TRAVEL_TIME_OPEN, default="30s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=2)),
            ),
            cv.Optional(CONF_TRAVEL_TIME_CLOSE, default="30s"): cv.All(
                cv.positive_time_period_milliseconds,
                cv.Range(min=cv.TimePeriod(seconds=2)),
            ),
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
)


def _final_validate(config):
    if esp32.get_esp32_variant() != esp32.VARIANT_ESP32C3:
        raise cv.Invalid("mo715 is hardwired to the ESP32-C3 of the MO715-HAT")
    if config[CONF_MAX_CURRENT] <= config[CONF_MOTOR_THRESHOLD]:
        raise cv.Invalid("max_current must be above motor_threshold", [CONF_MAX_CURRENT])
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    esp32.include_builtin_idf_component("esp_adc")
    esp32.include_builtin_idf_component("esp_driver_rmt")

    var = await cover.new_cover(config)
    await cg.register_component(var, config)

    cg.add(var.set_pulse_duration(config[CONF_PULSE_DURATION]))
    cg.add(var.set_relay_release_time(config[CONF_RELAY_RELEASE_TIME]))
    cg.add(var.set_restart_delay(config[CONF_RESTART_DELAY]))
    cg.add(var.set_start_timeout(config[CONF_START_TIMEOUT]))
    cg.add(var.set_mv_per_ampere(config[CONF_MV_PER_AMPERE]))
    cg.add(var.set_motor_threshold(config[CONF_MOTOR_THRESHOLD]))
    cg.add(var.set_max_current(config[CONF_MAX_CURRENT]))
    cg.add(var.set_travel_time_open(config[CONF_TRAVEL_TIME_OPEN]))
    cg.add(var.set_travel_time_close(config[CONF_TRAVEL_TIME_CLOSE]))
