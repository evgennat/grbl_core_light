# -*- coding: utf-8 -*-
"""Все числа станка в одном месте (ветка Pibot / FluidNC).

Правится только этот файл. Ядро, генератор config.yaml для FluidNC,
тестовая программа, GUI и основная программа с компьютерным зрением
читают его сами.

Число в файле — значение по умолчанию. Его можно перекрыть переменной
окружения с тем же смыслом, не трогая код. Пример в терминале Pi:

    export CNC_PORT=/dev/ttyUSB0
    export CNC_CONTROLLER=fluidnc
    export CNC_X_PITCH=10
    export CNC_A_GEAR=90

Имена переменных написаны справа в комментарии каждой строки.
Пустая переменная окружения не считается: останется число из файла.

Проверка, что получилось:

    python3 -m grbl_core.machine_config
"""

from __future__ import annotations

import os

# --- контроллер и связь -------------------------------------------------
# CONTROLLER: "fluidnc" (PiBot FluidNC ESP32 GRBL CNC V4.96 Pro) или
#             "grbl"    (legacy Arduino Mega + grbl-Mega-5X).

CONTROLLER = "fluidnc"         # CNC_CONTROLLER
BOARD = "V49PBV496PRO"         # CNC_BOARD (считано с платы по $Config/Dump: PiBot V4.96 Pro)
PORT = "/dev/ttyUSB0"          # CNC_PORT (Pi: /dev/ttyUSB0; Windows тест: COM7; Mega: /dev/ttyACM0)
BAUD = 115200                  # CNC_BAUD
POLL_INTERVAL = 0.08           # CNC_POLL_S, секунды между запросами `?` (~12 Гц)
RESET_SETTLE_S = 1.5           # CNC_RESET_SETTLE_S, пауза после открытия порта (ESP32 быстрее Mega)

# --- драйверы DM542 (внешние) -------------------------------------------
# Ток и микрошаг ставятся DIP-переключателями на корпусе драйвера.
# В плату эти амперы не пишутся — здесь они для согласованности кода и сборщика.
# Пиковые амперы DM542: 1.00  1.46  1.91  2.37  2.84  3.31  3.76  4.20
CURRENT_A = 2.37               # CNC_CURRENT_A
MICROSTEP = 8                  # CNC_MICROSTEP, если у оси свой — см. ось
MOTOR_FULL_STEPS = 200         # CNC_MOTOR_STEPS, 200 = двигатель 1.8°
# Схема подключения DM542: сигналы на плюс (PUL+, DIR+), минусы общие на GND (общий катод).
WIRING = "common_cathode"      # CNC_WIRING, "common_cathode" или "common_anode"
PULSE_US = 10                  # CNC_PULSE_US, для FluidNC пишется в i2so.min_pulse_us (или $0 в GRBL)

# True, пока нет концевиков: homing при старте не требуется, мягкие лимиты по умолчанию выкл.
# После калибровки пределов (discover_limits / teach_limit) мягкие лимиты можно включить.
BENCH_MODE = True              # CNC_BENCH, 1/0

# --- вертикальная хрупкая ось и сохранение пределов ---------------------
# На вертикальной оси Y закреплён хрупкий вакуумный захват:
# все автотесты, GUI-осторожный режим и поиск пределов ограничивают её скорость и ход.
VERTICAL_AXIS = "Y"            # CNC_VERTICAL_AXIS
LIMITS_FILE = "machine_limits.json"  # CNC_LIMITS_FILE, файл сохранения найденных пределов
SAFE_HOME_ORDER = ("Y", "Z", "X", "A")  # вертикальная Y отходит первой!

# --- оси ----------------------------------------------------------------
# kind: "linear" (винт, мм) или "rotary" (стол, градусы).
# pitch_mm          — шаг винта, мм на оборот. У стола не используется.
# gear_ratio        — оборотов мотора на один оборот винта или стола.
# step              — на сколько сдвинуть за один jog_step.
# feed              — рабочая подача jog, мм/мин или градус/мин.
# max_feed          — потолок подачи.
# accel             — разгон, мм/с² или градус/с².
# continuous_window — длина одного куска при удержании.
# max_travel        — мягкая граница в плюс (0 = неизвестна / не ограничивать).
# min_pos           — мягкая граница в минус.
# invert            — инверсия направления оси (в YAML `:low`, в GRBL бит `$3`).
# fragile           — хрупкая ось (пониженная скорость/ход в тестах и автопоиске).
# safe_margin       — отступ от границ при автоматических перемещениях, мм/град.
# test_distance     — безопасное смещение оси в автотесте.
# test_feed         — подача оси в автотесте (для Y — замедленная!).
# homing_dir        — направление поиска дома: -1 (к min) или +1 (к max).
# homing_cycle      — порядок homing в FluidNC (1 = первый, 0 = выключен).
# homing_seek_feed  — быстрый поиск концевика, мм/мин или град/мин.
# homing_feed       — точный доезд до концевика, мм/мин или град/мин.
# pulloff_mm        — отход от концевика после срабатывания, мм/град.

AXES = {
    "X": {
        "kind": "linear",
        "pitch_mm": 5.0,             # CNC_X_PITCH
        "gear_ratio": 1.0,           # CNC_X_GEAR
        "microstep": 8,              # CNC_X_MICROSTEP
        "motor_full_steps": 200,     # CNC_X_MOTOR_STEPS
        "step": 1.0,                 # CNC_X_STEP
        "feed": 1200.0,              # CNC_X_FEED
        "max_feed": 3000.0,          # CNC_X_MAX_FEED
        "accel": 200.0,              # CNC_X_ACCEL
        "continuous_window": 25.0,   # CNC_X_WINDOW
        "max_travel": 0.0,           # CNC_X_MAX_TRAVEL
        "min_pos": 0.0,              # CNC_X_MIN_POS
        "invert": False,             # CNC_X_INVERT
        "fragile": False,            # CNC_X_FRAGILE
        "safe_margin": 1.0,          # CNC_X_SAFE_MARGIN
        "test_distance": 5.0,        # CNC_X_TEST_DIST
        "test_feed": 600.0,          # CNC_X_TEST_FEED
        "homing_dir": -1,            # CNC_X_HOMING_DIR (концевик TL-W5MC1 в минус)
        "homing_cycle": 1,           # CNC_X_HOMING_CYCLE (1-м, т.к. на Y пока нет датчика)
        "homing_seek_feed": 1000.0,  # CNC_X_HOMING_SEEK
        "homing_feed": 200.0,        # CNC_X_HOMING_FEED
        "pulloff_mm": 8.0,           # CNC_X_PULLOFF (запас отпускания для TL-W5MC1 5мм)
    },
    "Y": {
        "kind": "linear",            # ВЕРТИКАЛЬНАЯ ОСЬ С ХРУПКИМ ВАКУУМНЫМ ЗАХВАТОМ!
        "pitch_mm": 5.0,             # CNC_Y_PITCH
        "gear_ratio": 1.0,           # CNC_Y_GEAR
        "microstep": 8,              # CNC_Y_MICROSTEP
        "motor_full_steps": 200,     # CNC_Y_MOTOR_STEPS
        "step": 1.0,                 # CNC_Y_STEP
        "feed": 1200.0,              # CNC_Y_FEED
        "max_feed": 3000.0,          # CNC_Y_MAX_FEED
        "accel": 120.0,              # CNC_Y_ACCEL (мягче разгон для хрупкого захвата)
        "continuous_window": 25.0,   # CNC_Y_WINDOW
        "max_travel": 0.0,           # CNC_Y_MAX_TRAVEL
        "min_pos": 0.0,              # CNC_Y_MIN_POS
        "invert": False,             # CNC_Y_INVERT
        "fragile": True,             # CNC_Y_FRAGILE (вакуумный захват!)
        "safe_margin": 3.0,          # CNC_Y_SAFE_MARGIN (увеличенный запас безопасности)
        "test_distance": 2.0,        # CNC_Y_TEST_DIST (маленький осторожный ход)
        "test_feed": 180.0,          # CNC_Y_TEST_FEED (медленная безопасная подача)
        "homing_dir": +1,            # CNC_Y_HOMING_DIR (+1 = вверх от стола/оснастки)
        "homing_cycle": 0,           # CNC_Y_HOMING_CYCLE (0 = ВЫКЛ, пока на Y нет концевика!)
        "homing_seek_feed": 300.0,   # CNC_Y_HOMING_SEEK (осторожно)
        "homing_feed": 80.0,         # CNC_Y_HOMING_FEED (очень осторожно)
        "pulloff_mm": 8.0,           # CNC_Y_PULLOFF (запас отпускания для TL-W5MC1 5мм)
    },
    "Z": {
        "kind": "linear",
        "pitch_mm": 5.0,             # CNC_Z_PITCH
        "gear_ratio": 1.0,           # CNC_Z_GEAR
        "microstep": 8,              # CNC_Z_MICROSTEP
        "motor_full_steps": 200,     # CNC_Z_MOTOR_STEPS
        "step": 0.5,                 # CNC_Z_STEP
        "feed": 600.0,               # CNC_Z_FEED
        "max_feed": 1500.0,          # CNC_Z_MAX_FEED
        "accel": 80.0,               # CNC_Z_ACCEL
        "continuous_window": 10.0,   # CNC_Z_WINDOW
        "max_travel": 0.0,           # CNC_Z_MAX_TRAVEL
        "min_pos": 0.0,              # CNC_Z_MIN_POS
        "invert": False,             # CNC_Z_INVERT
        "fragile": False,            # CNC_Z_FRAGILE
        "safe_margin": 1.0,          # CNC_Z_SAFE_MARGIN
        "test_distance": 3.0,        # CNC_Z_TEST_DIST
        "test_feed": 300.0,          # CNC_Z_TEST_FEED
        "homing_dir": +1,            # CNC_Z_HOMING_DIR (концевик TL-W5MC1 в плюс!)
        "homing_cycle": 2,           # CNC_Z_HOMING_CYCLE
        "homing_seek_feed": 800.0,   # CNC_Z_HOMING_SEEK
        "homing_feed": 150.0,        # CNC_Z_HOMING_FEED
        "pulloff_mm": 8.0,           # CNC_Z_PULLOFF (запас отпускания для TL-W5MC1 5мм)
    },
    "A": {
        "kind": "rotary",            # поворотный стол, градусы
        "pitch_mm": 0.0,
        "gear_ratio": 1.0,           # CNC_A_GEAR
        "microstep": 8,              # CNC_A_MICROSTEP
        "motor_full_steps": 200,     # CNC_A_MOTOR_STEPS
        "step": 1.0,                 # CNC_A_STEP
        "feed": 900.0,               # CNC_A_FEED
        "max_feed": 2000.0,          # CNC_A_MAX_FEED
        "accel": 100.0,              # CNC_A_ACCEL
        "continuous_window": 20.0,   # CNC_A_WINDOW
        "max_travel": 0.0,           # CNC_A_MAX_TRAVEL
        "min_pos": 0.0,              # CNC_A_MIN_POS
        "invert": False,             # CNC_A_INVERT
        "fragile": False,            # CNC_A_FRAGILE
        "safe_margin": 0.0,          # CNC_A_SAFE_MARGIN
        "test_distance": 5.0,        # CNC_A_TEST_DIST
        "test_feed": 600.0,          # CNC_A_TEST_FEED
        "homing_dir": -1,            # CNC_A_HOMING_DIR
        "homing_cycle": 0,           # CNC_A_HOMING_CYCLE (0 = поворотный стол без концевика по умолчанию)
        "homing_seek_feed": 600.0,   # CNC_A_HOMING_SEEK
        "homing_feed": 150.0,        # CNC_A_HOMING_FEED
        "pulloff_mm": 2.0,           # CNC_A_PULLOFF
    },
}

_AXIS_ENV = {
    "pitch_mm": "PITCH",
    "gear_ratio": "GEAR",
    "microstep": "MICROSTEP",
    "motor_full_steps": "MOTOR_STEPS",
    "step": "STEP",
    "feed": "FEED",
    "max_feed": "MAX_FEED",
    "accel": "ACCEL",
    "continuous_window": "WINDOW",
    "max_travel": "MAX_TRAVEL",
    "min_pos": "MIN_POS",
    "invert": "INVERT",
    "fragile": "FRAGILE",
    "safe_margin": "SAFE_MARGIN",
    "test_distance": "TEST_DIST",
    "test_feed": "TEST_FEED",
    "homing_dir": "HOMING_DIR",
    "homing_cycle": "HOMING_CYCLE",
    "homing_seek_feed": "HOMING_SEEK",
    "homing_feed": "HOMING_FEED",
    "pulloff_mm": "PULLOFF",
}

# --- помпа --------------------------------------------------------------
# digital      — немедленный выход M64/M65 Pn (user_outputs.digital0_pin = gpio.26, реле JQC-3FF).
# digital_sync — синхронизированный выход M62/M63 Pn (предпочтителен в FluidNC).
# relay        — если на плате оставлен заводской config.yaml (gpio.26 в секции Relay T0: M3 S1 / M5).
# coolant      — команды M8/M9.
# axis         — помпа как шаговый драйвер, буква оси в PUMP_AXIS.

PUMP_MODE = "digital"          # CNC_PUMP_MODE
PUMP_INDEX = 0                 # CNC_PUMP_INDEX
PUMP_AXIS = "B"                # CNC_PUMP_AXIS


def _raw(name: str):
    value = os.environ.get(name)
    if value is None or value.strip() == "":
        return None
    return value.strip()


def _as_bool(text: str) -> bool:
    return text.lower() in ("1", "true", "yes", "on", "да")


def _cast(value: str, sample):
    if isinstance(sample, bool):
        return _as_bool(value)
    if isinstance(sample, int) and not isinstance(sample, bool):
        return int(float(value.replace(",", ".")))
    if isinstance(sample, float):
        return float(value.replace(",", "."))
    return value


def _apply_env() -> None:
    """Подменяет константы модуля, если в окружении задано то же имя."""
    global CONTROLLER, BOARD, PORT, BAUD, POLL_INTERVAL, RESET_SETTLE_S
    global CURRENT_A, MICROSTEP, MOTOR_FULL_STEPS, WIRING, PULSE_US, BENCH_MODE
    global VERTICAL_AXIS, LIMITS_FILE, PUMP_MODE, PUMP_INDEX, PUMP_AXIS
    pairs = (
        ("CNC_CONTROLLER", "CONTROLLER"),
        ("CNC_BOARD", "BOARD"),
        ("CNC_PORT", "PORT"),
        ("CNC_BAUD", "BAUD"),
        ("CNC_POLL_S", "POLL_INTERVAL"),
        ("CNC_RESET_SETTLE_S", "RESET_SETTLE_S"),
        ("CNC_CURRENT_A", "CURRENT_A"),
        ("CNC_MICROSTEP", "MICROSTEP"),
        ("CNC_MOTOR_STEPS", "MOTOR_FULL_STEPS"),
        ("CNC_WIRING", "WIRING"),
        ("CNC_PULSE_US", "PULSE_US"),
        ("CNC_BENCH", "BENCH_MODE"),
        ("CNC_VERTICAL_AXIS", "VERTICAL_AXIS"),
        ("CNC_LIMITS_FILE", "LIMITS_FILE"),
        ("CNC_PUMP_MODE", "PUMP_MODE"),
        ("CNC_PUMP_INDEX", "PUMP_INDEX"),
        ("CNC_PUMP_AXIS", "PUMP_AXIS"),
    )
    for env_name, attr in pairs:
        raw = _raw(env_name)
        if raw is None:
            continue
        globals()[attr] = _cast(raw, globals()[attr])

    for axis, row in AXES.items():
        for field, suffix in _AXIS_ENV.items():
            raw = _raw(f"CNC_{axis}_{suffix}")
            if raw is None:
                continue
            row[field] = _cast(raw, row[field])


_apply_env()


def direction_mask() -> int:
    """Маска $3 (для совместимости с grbl-Mega-5X). Бит 0=X, 1=Y, 2=Z, 3=A, 4=B, 5=C."""
    bits = {"X": 1, "Y": 2, "Z": 4, "A": 8, "B": 16, "C": 32}
    mask = 0
    for name, row in AXES.items():
        if row.get("invert"):
            mask |= bits[name]
    return mask


def steps_per_unit(name: str) -> float:
    """Импульсов на мм (винт) или на градус (стол). Считается из чисел выше."""
    row = AXES[name]
    micro = int(row.get("microstep", MICROSTEP))
    full = int(row.get("motor_full_steps", MOTOR_FULL_STEPS))
    gear = float(row["gear_ratio"])
    if row["kind"] == "rotary":
        return full * micro * gear / 360.0
    pitch = float(row["pitch_mm"])
    if pitch <= 0:
        raise ValueError(f"у оси {name} шаг винта pitch_mm должен быть > 0")
    return full * micro * gear / pitch


def report() -> str:
    lines = [
        f"контроллер {CONTROLLER} ({BOARD})",
        f"порт {PORT}  {BAUD} бод  (пауза запуска {RESET_SETTLE_S} с)",
        f"подключение {WIRING} (минусы на GND, сигналы на PUL+/DIR+)",
        f"импульс STEP {PULSE_US} мкс, режим стенда (без обязательного homing): {BENCH_MODE}",
        f"вертикальная хрупкая ось: {VERTICAL_AXIS} (осторожный режим)",
        f"файл сохранения пределов: {LIMITS_FILE}",
        f"ток на DIP DM542 (в плату не пишется): {CURRENT_A} А пик",
        f"помпа {PUMP_MODE}, индекс {PUMP_INDEX}, ось {PUMP_AXIS}",
        f"инверсия направлений $3 = {direction_mask()}",
        "",
    ]
    for name, row in AXES.items():
        unit = "град" if row["kind"] == "rotary" else "мм"
        flag = " [ХРУПКАЯ]" if row.get("fragile") else ""
        lines.append(
            f"{name}{flag}  {steps_per_unit(name):.4f} имп/{unit}  "
            f"шаг jog {row['step']} {unit}  "
            f"подача {row['feed']}  потолок {row['max_feed']}  "
            f"тест {row['test_distance']} {unit}@{row['test_feed']}  "
            f"пределы [{row['min_pos']}..{row['max_travel']}]"
        )
    return "\n".join(lines)


if __name__ == "__main__":
    print(report())
    try:
        from grbl_core.profile import describe_current, describe_microstep
    except ImportError:
        from profile import describe_current, describe_microstep
    print()
    print(describe_current(float(CURRENT_A)))
    print("микрошаг по умолчанию:", describe_microstep(int(MICROSTEP)))
