"""Fail-closed Gazebo 11 physics adaptation for the physical AG95 model."""

import math
import xml.etree.ElementTree as ET


class PhysicsCompatibilityError(ValueError):
    """The rendered world is not the frozen 4 ms source contract."""


def _finite_text(element, name):
    try:
        value = float(element.text)
    except (AttributeError, TypeError, ValueError):
        raise PhysicsCompatibilityError("INVALID_{}".format(name))
    if not math.isfinite(value):
        raise PhysicsCompatibilityError("NONFINITE_{}".format(name))
    return value


def stabilize_noetic_ag95_world(source):
    """Convert exactly one known 4 ms ODE world to the stable 1 ms rate.

    The Ground model, controllers, constraints, M4/M5 parameters and scene
    geometry are untouched.  Unexpected/already-modified world contracts are
    rejected instead of silently receiving a compatibility transform.
    """
    try:
        root = ET.fromstring(source)
    except (ET.ParseError, TypeError, ValueError) as error:
        raise PhysicsCompatibilityError(
            "INVALID_WORLD_XML:{}".format(error))
    if root.tag != "sdf":
        raise PhysicsCompatibilityError("WORLD_ROOT_NOT_SDF")
    worlds = root.findall("world")
    if len(worlds) != 1:
        raise PhysicsCompatibilityError("WORLD_COUNT_{}".format(len(worlds)))
    physics = worlds[0].findall("physics")
    if len(physics) != 1:
        raise PhysicsCompatibilityError(
            "PHYSICS_COUNT_{}".format(len(physics)))
    block = physics[0]
    if block.get("type") != "ode":
        raise PhysicsCompatibilityError("PHYSICS_NOT_ODE")
    steps = block.findall("max_step_size")
    rates = block.findall("real_time_update_rate")
    if len(steps) != 1 or len(rates) != 1:
        raise PhysicsCompatibilityError("AMBIGUOUS_PHYSICS_RATE")
    source_step = _finite_text(steps[0], "MAX_STEP_SIZE")
    source_rate = _finite_text(rates[0], "REAL_TIME_UPDATE_RATE")
    if abs(source_step - 0.004) > 1e-12 or abs(source_rate - 250.0) > 1e-9:
        raise PhysicsCompatibilityError(
            "UNEXPECTED_PHYSICS_RATE:{:.12g}:{:.12g}".format(
                source_step, source_rate))
    steps[0].text = "0.001"
    rates[0].text = "1000"
    output = ET.tostring(root, encoding="utf-8", xml_declaration=True)
    audit = {
        "reason": "AG95_NOETIC_GAZEBO11_STABILITY",
        "source_max_step_size": source_step,
        "effective_max_step_size": 0.001,
        "source_real_time_update_rate": source_rate,
        "effective_real_time_update_rate": 1000.0,
        "changed_fields": [
            "world/physics/max_step_size",
            "world/physics/real_time_update_rate",
        ],
    }
    return output, audit
