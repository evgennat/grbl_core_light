#!/usr/bin/env python3
"""Минимальный пример встраивания GrblCore в программу с компьютерным зрением.

Показывает целевую парадигму:
  камера/CV → вычисление координат цели → cnc.move_to() / cnc.move_rel() → помпа
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from grbl_core import GrblCore


def main() -> None:
    with GrblCore(simulate=True) as cnc:
        # В симуляторе задаём рабочее поле для демонстрации мягких границ
        cnc.sim.limits = {"X": (0.0, 200.0), "Y": (0.0, 120.0), "Z": (0.0, 150.0)}
        cnc.set_axis_limits("X", 0.0, 200.0, save=False)
        cnc.set_axis_limits("Y", 0.0, 120.0, save=False)
        cnc.set_axis_limits("Z", 0.0, 150.0, save=False)

        cnc.apply_machine()
        cnc.home()

        # 1. Быстрый снимок для CV-пайплайна (JSON-совместимый словарь)
        snap = cnc.get_snapshot()
        print("Старт:", snap["state"], "позиция:", snap["mpos"])

        # 2. Переезд к цели, обнаруженной камерой (с проверкой пределов ДО отправки!)
        cnc.move_to({"X": 45.0, "Z": 30.0}, feed=1200)

        # 3. Осторожное опускание хрупкой вертикальной оси Y к детали
        cnc.move_to({"Y": 20.0}, feed=240)
        cnc.set_pump(True)  # включить вакуумный захват

        # 4. Подъём и визуальная коррекция по смещению от камеры
        cnc.move_to({"Y": 80.0}, feed=240)
        cnc.move_rel({"X": 1.5, "Z": -0.8}, feed=600)

        cnc.set_pump(False)
        print("Финиш:", cnc.get_position())


if __name__ == "__main__":
    main()
