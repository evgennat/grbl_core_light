"""Генератор config.yaml для FluidNC на плате PiBot V4.96 Pro.

Берёт все числа из machine_config.py / живых осей GrblCore, чтобы
конфигурация Python-ядра и прошивки ESP32 не расходились.
Без внешних зависимостей (PyYAML не требуется).
"""

from __future__ import annotations

from pathlib import Path

from grbl_core.profile import PIBOT_V496_PRO_BUS, PIBOT_V496_PRO_PINS, Axis


def _pin_with_logic(pin: str, invert: bool) -> str:
    if pin == "NO_PIN" or ":" in pin:
        return pin
    return f"{pin}:low" if invert else pin


def generate_fluidnc_yaml(
    axes: dict[str, Axis],
    *,
    name: str = "PiBot-V4.96-Pro-CV-CNC",
    board: str = "PiBot V4.96 Pro",
    pulse_us: int = 10,
    soft_limits: bool = False,
    hard_limits: bool = False,
    enable_homing: bool = True,
    wiring: str = "common_cathode",
    default_travel: float = 200.0,
) -> str:
    """Собрать валидный config.yaml для FluidNC 3.x на PiBot V4.96 Pro."""
    i2so = PIBOT_V496_PRO_BUS["i2so"]
    spi = PIBOT_V496_PRO_BUS["spi"]
    sd = PIBOT_V496_PRO_BUS["sdcard"]
    probe_pin = PIBOT_V496_PRO_BUS["probe_pin"]
    dout = PIBOT_V496_PRO_BUS["digital_outputs"]
    min_pulse = max(2, int(pulse_us))
    disable_suffix = "" if wiring == "common_cathode" else ":low"

    lines = [
        f"# Автосгенерированный шаблон FluidNC для {board}",
        "# ВНИМАНИЕ: перед подачей питания проверьте перемычки логического уровня",
        "# (3.3V / 5V) и распиновку I2SO/GPIO на вашей ревизии платы PiBot V4.96 Pro!",
        "# Для DM542 (общий катод): PUL- и DIR- на GND, PUL+ и DIR+ на сигналы,",
        "# клеммы ENA+/ENA- оставить пустыми (или проверить полярность disable_pin).",
        "",
        f'board: "{board}"',
        f'name: "{name}"',
        "",
        "stepping:",
        "  engine: I2S_STATIC",
        "  idle_ms: 255",
        f"  pulse_us: {min_pulse}",
        "  dir_delay_us: 5",
        "  disable_delay_us: 0",
        "",
        "i2so:",
        f"  bck_pin: {i2so['bck_pin']}",
        f"  data_pin: {i2so['data_pin']}",
        f"  ws_pin: {i2so['ws_pin']}",
        "",
        "spi:",
        f"  miso_pin: {spi['miso_pin']}",
        f"  mosi_pin: {spi['mosi_pin']}",
        f"  sck_pin: {spi['sck_pin']}",
        "",
        "sdcard:",
        f"  cs_pin: {sd['cs_pin']}",
        "",
        "axes:",
        "  shared_stepper_disable_pin: NO_PIN",
    ]

    for axis_name, axis in axes.items():
        pin_map = PIBOT_V496_PRO_PINS.get(axis_name)
        if pin_map is None:
            continue
        travel = axis.max_travel - axis.min_pos if axis.has_limits() else default_travel
        pos_dir = axis.homing_dir > 0
        cycle = axis.homing_cycle if enable_homing else 0
        limit_neg = pin_map["limit_neg"]
        limit_pos = pin_map["limit_pos"]
        dir_pin = _pin_with_logic(pin_map["dir"], axis.invert)
        disable_pin = _pin_with_logic(pin_map["enable"], bool(disable_suffix))
        axis_soft = soft_limits and axis.has_limits()
        mpos = axis.max_travel if pos_dir and axis.has_limits() else axis.min_pos
        note = " # ВНИМАНИЕ: вертикальная хрупкая ось (вакуумный захват)" if axis.fragile else ""

        lines.extend(
            [
                "",
                f"  {axis_name.lower()}:{note}",
                f"    steps_per_mm: {axis.steps_per_unit:.4f}",
                f"    max_rate_mm_per_min: {axis.max_feed:.1f}",
                f"    acceleration_mm_per_sec2: {axis.accel:.1f}",
                f"    max_travel_mm: {travel:.3f}",
                f"    soft_limits: {'true' if axis_soft else 'false'}",
                "    homing:",
                f"      cycle: {cycle}",
                "      allow_single_axis: true",
                f"      positive_direction: {'true' if pos_dir else 'false'}",
                f"      mpos_mm: {mpos:.3f}",
                f"      feed_mm_per_min: {axis.homing_feed:.1f}",
                f"      seek_mm_per_min: {axis.homing_seek_feed:.1f}",
                "      settle_ms: 500",
                "      seek_scaler: 1.100",
                "      feed_scaler: 1.100",
                "    motor0:",
                f"      limit_neg_pin: {limit_neg + ':low' if limit_neg != 'NO_PIN' else 'NO_PIN'}",
                f"      limit_pos_pin: {limit_pos + ':low' if limit_pos != 'NO_PIN' else 'NO_PIN'}",
                "      limit_all_pin: NO_PIN",
                f"      hard_limits: {'true' if hard_limits else 'false'}",
                f"      pulloff_mm: {axis.pulloff_mm:.3f}",
                "      standard_stepper:",
                f"        step_pin: {pin_map['step']}",
                f"        direction_pin: {dir_pin}",
                f"        disable_pin: {disable_pin}",
            ]
        )

    lines.extend(
        [
            "",
            "probe:",
            f"  pin: {probe_pin}:low",
            "  check_mode_start: true",
            "  hard_stop: false",
            "",
            "user_outputs:",
            f"  digital0_pin: {dout[0]}",
            f"  digital1_pin: {dout[1]}",
            "",
            "control:",
            "  safety_door_pin: NO_PIN",
            "  reset_pin: NO_PIN",
            "  feed_hold_pin: NO_PIN",
            "  cycle_start_pin: NO_PIN",
            "",
            "start:",
            f"  must_home: {'true' if (soft_limits and enable_homing) else 'false'}",
            "  deactivate_parking: false",
            "  check_limits: true",
            "",
        ]
    )
    return "\n".join(lines)


def save_fluidnc_yaml(path: str | Path, axes: dict[str, Axis], **kwargs) -> Path:
    target = Path(path)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(generate_fluidnc_yaml(axes, **kwargs), encoding="utf-8")
    return target
