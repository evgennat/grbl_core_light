#!/usr/bin/env python3
"""Безопасная тестовая программа для прогона по всем осям (PiBot FluidNC V4.96 Pro).

Особая осторожность с вертикальной осью Y: на конце закреплён хрупкий
вакуумный захват! По умолчанию Y пропускается; чтобы включить её осторожный
прогон (малый шаг, медленная подача, сначала вверх), передайте --include-y
или подтвердите интерактивно.

Примеры:
  python3 examples/axis_selftest.py --simulate --include-y
  python3 examples/axis_selftest.py --port /dev/ttyUSB0
  python3 examples/axis_selftest.py --port /dev/ttyUSB0 --include-y --test-pump
  python3 examples/axis_selftest.py --simulate --export-yaml config/pibot_v496_pro_fluidnc.yaml
  python3 examples/axis_selftest.py --simulate --discover-limits --method probe
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from grbl_core import GrblCore
from grbl_core.machine_config import BAUD, CONTROLLER, PORT, VERTICAL_AXIS


def _confirm_fragile(axis: str) -> bool:
    try:
        answer = input(
            f"Ось {axis} помечена как ХРУПКАЯ (вакуумный захват). "
            "Убедитесь, что под захватом свободно. Запустить осторожный тест? [y/N]: "
        ).strip().lower()
        return answer in ("y", "yes", "д", "да")
    except (EOFError, KeyboardInterrupt):
        return False


def main() -> int:
    parser = argparse.ArgumentParser(description="Безопасный самотест всех осей PiBot FluidNC")
    parser.add_argument("--port", default=PORT, help=f"USB-порт (по умолчанию {PORT})")
    parser.add_argument("--baud", type=int, default=BAUD)
    parser.add_argument("--controller", default=CONTROLLER, choices=("fluidnc", "grbl"))
    parser.add_argument("--simulate", action="store_true", help="запуск на встроенном симуляторе")
    parser.add_argument("--axes", default="", help="список осей через запятую, например X,Z,A")
    parser.add_argument(
        "--include-y",
        "--include-fragile",
        dest="include_fragile",
        action="store_true",
        help=f"включить осторожный тест вертикальной хрупкой оси ({VERTICAL_AXIS})",
    )
    parser.add_argument("--ask-fragile", action="store_true", help="интерактивно спросить про ось Y")
    parser.add_argument("--home", action="store_true", help="выполнить homing ($H) перед тестом")
    parser.add_argument("--discover-limits", action="store_true", help="попробовать найти пределы осей")
    parser.add_argument("--method", default="switches", choices=("switches", "probe"))
    parser.add_argument("--test-pump", action="store_true", help="краткий тест помпы ВКЛ/ВЫКЛ")
    parser.add_argument("--json", dest="as_json", action="store_true", help="вывести отчёт в JSON")
    parser.add_argument("--export-yaml", default="", help="сохранить config.yaml FluidNC по указанному пути")
    args = parser.parse_args()

    cnc = GrblCore(
        port=args.port,
        baud=args.baud,
        controller=args.controller,
        simulate=args.simulate,
    )
    if args.export_yaml:
        cnc.export_fluidnc_yaml(args.export_yaml)
        if not args.as_json:
            print(f"YAML FluidNC сохранён: {args.export_yaml}")

    if not args.as_json:
        cnc.on_log = lambda m: print(f"  [log] {m}")
    cnc.on_alarm = lambda m: print(f"  [ALARM] {m}", file=sys.stderr)

    axes = [a.strip().upper() for a in args.axes.split(",") if a.strip()] or None
    include_fragile = args.include_fragile
    if not include_fragile and args.ask_fragile and not args.as_json:
        include_fragile = _confirm_fragile(VERTICAL_AXIS)

    with cnc:
        if args.simulate:
            # В симуляторе задаём учебные границы для проверки защит и поиска
            cnc.sim.limits = {"X": (0.0, 200.0), "Y": (0.0, 120.0), "Z": (0.0, 150.0)}
            cnc.sim.probe_limits = dict(cnc.sim.limits)
            cnc.sim.pos = {"X": 50.0, "Y": 60.0, "Z": 40.0, "A": 0.0}

        cnc.apply_machine()

        if args.home:
            if not args.as_json:
                print("Выполняю homing ($H)...")
            cnc.home()

        if args.discover_limits:
            target_axes = axes or [name for name in cnc.axes if name != "A"]
            if not args.as_json:
                print(f"Поиск пределов ({args.method}) для: {', '.join(target_axes)}")
            for name in target_axes:
                allow = include_fragile or not cnc.axis(name).fragile
                if not allow:
                    if not args.as_json:
                        print(f"  [SKIP] {name}: автопоиск пределов пропущен (хрупкая ось)")
                    continue
                res = cnc.discover_limits([name], method=args.method, allow_fragile=include_fragile)[0]
                if not args.as_json:
                    print(f"  [{name}] {res.message}")

        report = cnc.run_selftest(
            axes=axes,
            include_fragile=include_fragile,
            test_pump=args.test_pump,
            on_progress=None if args.as_json else print,
        )

    if args.as_json:
        print(json.dumps(report.to_dict(), ensure_ascii=False, indent=2))
    else:
        print()
        print(report.format_text())
    return 0 if report.overall_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
