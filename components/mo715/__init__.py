"""MO715-HAT: relay pulses via RMT, motor current measurement via ADC DMA, door position."""

import esphome.codegen as cg

CODEOWNERS = []
DEPENDENCIES = ["esp32"]

CONF_MO715_ID = "mo715_id"

mo715_ns = cg.esphome_ns.namespace("mo715")
Mo715Cover = mo715_ns.class_("Mo715Cover", cg.Component)
