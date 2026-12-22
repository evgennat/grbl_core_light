"""Ядро управления станком: PiBot FluidNC ESP32 V4.96 Pro (и legacy grbl-Mega-5X) → DM542.

Импорт из основной программы (например, с компьютерным зрением):

    from grbl_core import GrblCore

    cnc = GrblCore()
    cnc.connect()
    cnc.apply_machine()
    cnc.home()                    # если есть концевики / StallGuard
    cnc.move_to({"X": 10, "Z": 5})
"""

from grbl_core.core import GrblCore, GrblError
from grbl_core.fluidnc import generate_fluidnc_yaml, save_fluidnc_yaml
from grbl_core.limits import AxisLimitRecord, LimitDiscoveryResult, LimitsStore
from grbl_core.profile import (
    DIGITAL_OUTPUT_PINS,
    DM542_MAX_STEP_HZ,
    DM542_MIN_PULSE_US,
    DM542_RECOMMENDED_PULSE_US,
    MEGA_PINS,
    PIBOT_V496_PRO_BUS,
    PIBOT_V496_PRO_PINS,
    Axis,
    ballscrew_steps_per_mm,
    default_axes,
    describe_current,
    describe_microstep,
    rotary_steps_per_deg,
    step_frequency_hz,
)
from grbl_core.selftest import AxisTestResult, SelfTestReport

__all__ = [
    "GrblCore",
    "GrblError",
    "Axis",
    "AxisLimitRecord",
    "LimitDiscoveryResult",
    "LimitsStore",
    "AxisTestResult",
    "SelfTestReport",
    "generate_fluidnc_yaml",
    "save_fluidnc_yaml",
    "default_axes",
    "ballscrew_steps_per_mm",
    "rotary_steps_per_deg",
    "step_frequency_hz",
    "describe_microstep",
    "describe_current",
    "PIBOT_V496_PRO_BUS",
    "PIBOT_V496_PRO_PINS",
    "MEGA_PINS",
    "DIGITAL_OUTPUT_PINS",
    "DM542_MAX_STEP_HZ",
    "DM542_MIN_PULSE_US",
    "DM542_RECOMMENDED_PULSE_US",
]
