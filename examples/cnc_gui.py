#!/usr/bin/env python3
"""Небольшая GUI-панель управления станком (Tkinter, без внешних зависимостей).

Тонкий клиент поверх GrblCore — та же парадигма, что и у основной программы
с компьютерным зрением: GUI не знает про serial-протокол и лишь читает
get_snapshot() и вызывает методы GrblCore.

Показывает:
- статус подключения и прошивки (FluidNC / PiBot V4.96 Pro / GRBL),
- состояние станка (Idle, Jog, Hold, Alarm, Disconnected) и концевики (Pn:),
- координаты MPos, WPos и известные пределы по всем осям,
- стрелки для движения осями (режимы «Шаг» и «Удержание»),
- защитный режим для хрупкой вертикальной оси Y (вакуумный захват),
- кнопки: СТОП, Разблокировать, Помпа, Homing, Обнулить, MIN/MAX, Самотест.

Запуск:
  python3 examples/cnc_gui.py --simulate
  python3 examples/cnc_gui.py --port /dev/ttyUSB0
"""

from __future__ import annotations

import argparse
import queue
import sys
import threading
import tkinter as tk
from pathlib import Path
from tkinter import messagebox, scrolledtext, ttk

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from grbl_core import GrblCore, GrblError
from grbl_core.machine_config import BAUD, BOARD, CONTROLLER, PORT, VERTICAL_AXIS

STATE_COLORS = {
    "Idle": ("#1b5e20", "#c8e6c9"),
    "Jog": ("#0d47a1", "#bbdefb"),
    "Run": ("#0d47a1", "#bbdefb"),
    "Home": ("#4a148c", "#e1bee7"),
    "Hold": ("#e65100", "#ffe0b2"),
    "Alarm": ("#b71c1c", "#ffcdd2"),
    "Disconnected": ("#424242", "#e0e0e0"),
}


def _state_style(state: str) -> tuple[str, str]:
    base = state.split(":", 1)[0]
    return STATE_COLORS.get(base, ("#37474f", "#eceff1"))


class CncGuiApp:
    def __init__(
        self,
        root: tk.Tk,
        *,
        port: str = PORT,
        baud: int = BAUD,
        controller: str = CONTROLLER,
        simulate: bool = False,
        auto_connect: bool = False,
    ):
        self.root = root
        self.root.title(f"Пульт {BOARD} (FluidNC) — GrblCore")
        self.root.geometry("980x680")
        self.root.minsize(940, 650)
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)

        self.cnc: GrblCore | None = None
        self._log_queue: queue.Queue[str] = queue.Queue()
        self._stop_event = threading.Event()
        self._closed = False
        self._busy = False

        self.var_port = tk.StringVar(value=port)
        self.var_baud = tk.StringVar(value=str(baud))
        self.var_controller = tk.StringVar(value=controller)
        self.var_simulate = tk.BooleanVar(value=simulate)
        self.var_mode = tk.StringVar(value="step")  # "step" | "hold"
        self.var_step = tk.DoubleVar(value=1.0)
        self.var_feed = tk.DoubleVar(value=600.0)
        self.var_safe_y = tk.BooleanVar(value=True)
        self.var_state = tk.StringVar(value="Disconnected")
        self.var_fw = tk.StringVar(value="не подключено")
        self.var_pins = tk.StringVar(value="—")
        self.var_flags = tk.StringVar(value="Home: нет | Пределы: нет")
        self.var_teach_axis = tk.StringVar(value="X")

        self._coord_vars: dict[str, dict[str, tk.StringVar]] = {}

        self._build_ui()
        self._bind_shortcuts()
        self._poll_ui()

        if auto_connect:
            self.root.after(100, self.connect_toggle)

    # --- UI construction --------------------------------------------------

    def _build_ui(self) -> None:
        pad = {"padx": 6, "pady": 4}

        # 1. Подключение
        conn = ttk.LabelFrame(self.root, text="Подключение")
        conn.pack(fill="x", **pad)
        ttk.Label(conn, text="Порт:").grid(row=0, column=0, padx=4, pady=4, sticky="w")
        try:
            import serial.tools.list_ports as _lp
            detected_ports = [p.device for p in _lp.comports()]
        except Exception:
            detected_ports = []
        port_values = list(dict.fromkeys([self.var_port.get(), *detected_ports]))
        self.cmb_port = ttk.Combobox(conn, textvariable=self.var_port, values=port_values, width=16)
        self.cmb_port.grid(row=0, column=1, padx=4, pady=4)
        ttk.Label(conn, text="Бод:").grid(row=0, column=2, padx=4, pady=4)
        ttk.Entry(conn, textvariable=self.var_baud, width=8).grid(row=0, column=3, padx=4, pady=4)
        ttk.Combobox(conn, textvariable=self.var_controller, values=("fluidnc", "grbl"), width=9, state="readonly").grid(row=0, column=4, padx=4, pady=4)
        ttk.Checkbutton(conn, text="Симулятор", variable=self.var_simulate).grid(row=0, column=5, padx=6, pady=4)
        self.btn_connect = ttk.Button(conn, text="Подключить", command=self.connect_toggle, width=14)
        self.btn_connect.grid(row=0, column=6, padx=6, pady=4)

        # 2. Состояние
        st_frame = ttk.LabelFrame(self.root, text="Состояние контроллера")
        st_frame.pack(fill="x", **pad)
        self.lbl_state = tk.Label(
            st_frame,
            textvariable=self.var_state,
            font=("Segoe UI", 14, "bold"),
            width=14,
            relief="groove",
            bd=2,
            bg="#e0e0e0",
            fg="#424242",
        )
        self.lbl_state.grid(row=0, column=0, rowspan=2, padx=8, pady=6, sticky="ns")
        ttk.Label(st_frame, text="Прошивка:").grid(row=0, column=1, sticky="w", padx=4)
        ttk.Label(st_frame, textvariable=self.var_fw).grid(row=0, column=2, sticky="w", padx=4)
        ttk.Label(st_frame, text="Концевики (Pn):").grid(row=0, column=3, sticky="w", padx=12)
        ttk.Label(st_frame, textvariable=self.var_pins, font=("Consolas", 10, "bold")).grid(row=0, column=4, sticky="w", padx=4)
        ttk.Label(st_frame, textvariable=self.var_flags).grid(row=1, column=1, columnspan=4, sticky="w", padx=4, pady=2)

        # 3. Координаты
        coord = ttk.LabelFrame(self.root, text="Координаты и пределы осей")
        coord.pack(fill="x", **pad)
        headers = ("Ось", "MPos", "WPos", "Пределы [min..max]", "Пометка", "")
        for col, title in enumerate(headers):
            ttk.Label(coord, text=title, font=("Segoe UI", 9, "bold")).grid(row=0, column=col, padx=8, pady=3, sticky="w")

        for idx, name in enumerate(("X", "Y", "Z", "A"), start=1):
            is_fragile = name == VERTICAL_AXIS
            vars_map = {
                "mpos": tk.StringVar(value="0.000"),
                "wpos": tk.StringVar(value="0.000"),
                "limits": tk.StringVar(value="не заданы"),
            }
            self._coord_vars[name] = vars_map
            fg = "#b45309" if is_fragile else "#111827"
            tk.Label(coord, text=name, font=("Consolas", 13, "bold"), fg=fg).grid(row=idx, column=0, padx=8, pady=2, sticky="w")
            tk.Label(coord, textvariable=vars_map["mpos"], font=("Consolas", 13), width=10, anchor="e").grid(row=idx, column=1, padx=8, pady=2)
            tk.Label(coord, textvariable=vars_map["wpos"], font=("Consolas", 11), width=10, anchor="e", fg="#455a64").grid(row=idx, column=2, padx=8, pady=2)
            ttk.Label(coord, textvariable=vars_map["limits"], width=22).grid(row=idx, column=3, padx=8, pady=2, sticky="w")
            note = "⚠ ХРУПКАЯ (захват)" if is_fragile else ""
            tk.Label(coord, text=note, fg="#c62828", font=("Segoe UI", 9, "bold")).grid(row=idx, column=4, padx=6, pady=2, sticky="w")
            ttk.Button(coord, text="0", width=3, command=lambda n=name: self._do_async(lambda: self._require_cnc().set_zero([n]), f"Обнулена ось {n}")).grid(row=idx, column=5, padx=6, pady=2)

        # 4. Движение (стрелки) + режимы
        mid = ttk.Frame(self.root)
        mid.pack(fill="x", **pad)

        arrows = ttk.LabelFrame(mid, text="Стрелки управления осями")
        arrows.pack(side="left", fill="both", expand=True, padx=(0, 6))

        # X (← / →) и Z (↑ / ↓)
        xz = ttk.Frame(arrows)
        xz.grid(row=0, column=0, padx=6, pady=6)
        ttk.Label(xz, text="X / Z", font=("Segoe UI", 9, "bold")).grid(row=0, column=0, columnspan=3, pady=(0, 4))
        self._make_arrow_btn(xz, "▲\nZ+", "Z", +1).grid(row=1, column=1, padx=2, pady=2)
        self._make_arrow_btn(xz, "◄\nX-", "X", -1).grid(row=2, column=0, padx=2, pady=2)
        self._make_arrow_btn(xz, "►\nX+", "X", +1).grid(row=2, column=2, padx=2, pady=2)
        self._make_arrow_btn(xz, "▼\nZ-", "Z", -1).grid(row=3, column=1, padx=2, pady=2)

        # Y (вертикальная, ХРУПКАЯ)
        y_box = tk.LabelFrame(arrows, text=f"⚠ {VERTICAL_AXIS} (захват)", fg="#c62828", font=("Segoe UI", 9, "bold"))
        y_box.grid(row=0, column=1, padx=6, pady=6, sticky="ns")
        self._make_arrow_btn(y_box, f"▲\n{VERTICAL_AXIS}+ (вверх)", VERTICAL_AXIS, +1, bg="#fff8e1").pack(padx=6, pady=4)
        self._make_arrow_btn(y_box, f"▼\n{VERTICAL_AXIS}- (вниз)", VERTICAL_AXIS, -1, bg="#fff3e0").pack(padx=6, pady=4)
        ttk.Checkbutton(y_box, text="Осторожно Y (≤2 мм, ≤240)", variable=self.var_safe_y).pack(padx=6, pady=4)

        # A (поворотный стол)
        a_box = ttk.Frame(arrows)
        a_box.grid(row=0, column=2, padx=6, pady=6)
        ttk.Label(a_box, text="A (град)", font=("Segoe UI", 9, "bold")).pack(pady=(0, 4))
        self._make_arrow_btn(a_box, "↺\nA-", "A", -1).pack(pady=4)
        self._make_arrow_btn(a_box, "↻\nA+", "A", +1).pack(pady=4)

        # Параметры движения и быстрые действия
        opts = ttk.LabelFrame(mid, text="Параметры и действия")
        opts.pack(side="right", fill="y")

        ttk.Radiobutton(opts, text="Шаг (клик)", variable=self.var_mode, value="step").grid(row=0, column=0, padx=6, pady=2, sticky="w")
        ttk.Radiobutton(opts, text="Удержание", variable=self.var_mode, value="hold").grid(row=0, column=1, padx=6, pady=2, sticky="w")

        ttk.Label(opts, text="Шаг:").grid(row=1, column=0, padx=6, pady=2, sticky="w")
        ttk.Combobox(opts, textvariable=self.var_step, values=(0.1, 0.5, 1.0, 2.0, 5.0, 10.0), width=8).grid(row=1, column=1, padx=6, pady=2)
        ttk.Label(opts, text="Подача:").grid(row=2, column=0, padx=6, pady=2, sticky="w")
        ttk.Combobox(opts, textvariable=self.var_feed, values=(120.0, 240.0, 600.0, 1200.0, 2400.0), width=8).grid(row=2, column=1, padx=6, pady=2)

        btn_stop = tk.Button(
            opts,
            text="СТОП (Пробел)",
            bg="#d32f2f",
            fg="white",
            font=("Segoe UI", 11, "bold"),
            command=self.emergency_stop,
            height=2,
        )
        btn_stop.grid(row=3, column=0, columnspan=2, sticky="ew", padx=6, pady=6)

        ttk.Button(opts, text="Разблокировать ($X)", command=lambda: self._do_async(lambda: self._require_cnc().unlock(), "Разблокировано ($X)")).grid(row=4, column=0, columnspan=2, sticky="ew", padx=6, pady=2)
        self.btn_pump = ttk.Button(opts, text="Помпа: ВЫКЛ", command=self.toggle_pump)
        self.btn_pump.grid(row=5, column=0, columnspan=2, sticky="ew", padx=6, pady=2)
        ttk.Button(opts, text="Homing ($H)", command=self.do_home).grid(row=6, column=0, columnspan=2, sticky="ew", padx=6, pady=2)
        ttk.Button(opts, text="Обнулить все WPos", command=lambda: self._do_async(lambda: self._require_cnc().set_zero(), "WPos обнулён")).grid(row=7, column=0, columnspan=2, sticky="ew", padx=6, pady=2)

        # 5. Пределы и самотест
        cal = ttk.LabelFrame(self.root, text="Калибровка пределов и диагностика")
        cal.pack(fill="x", **pad)
        ttk.Label(cal, text="Ось:").pack(side="left", padx=4)
        ttk.Combobox(cal, textvariable=self.var_teach_axis, values=("X", "Y", "Z", "A"), width=4, state="readonly").pack(side="left", padx=4)
        ttk.Button(cal, text="Запомнить MIN", command=lambda: self._teach("min")).pack(side="left", padx=4)
        ttk.Button(cal, text="Запомнить MAX", command=lambda: self._teach("max")).pack(side="left", padx=4)
        ttk.Button(cal, text="Автопоиск пределов", command=self.do_discover_limits).pack(side="left", padx=8)
        ttk.Button(cal, text="Самотест всех осей", command=self.do_selftest).pack(side="right", padx=6, pady=4)

        # 6. Лог
        log_frame = ttk.LabelFrame(self.root, text="Журнал")
        log_frame.pack(fill="both", expand=True, **pad)
        self.txt_log = scrolledtext.ScrolledText(log_frame, height=8, state="disabled", font=("Consolas", 9))
        self.txt_log.pack(fill="both", expand=True, padx=4, pady=4)

    def _make_arrow_btn(self, parent: tk.Widget, text: str, axis: str, direction: int, bg: str | None = None) -> tk.Button:
        btn = tk.Button(parent, text=text, width=10, height=2, font=("Segoe UI", 9, "bold"), bg=bg)
        btn.bind("<ButtonPress-1>", lambda _e, a=axis, d=direction: self._on_arrow_press(a, d))
        btn.bind("<ButtonRelease-1>", lambda _e, a=axis: self._on_arrow_release(a))
        btn.bind("<Leave>", lambda _e, a=axis: self._on_arrow_release(a) if self.var_mode.get() == "hold" else None)
        return btn

    def _bind_shortcuts(self) -> None:
        self.root.bind("<space>", lambda _e: self.emergency_stop() if not isinstance(self.root.focus_get(), (tk.Entry, ttk.Entry)) else None)

    # --- actions ----------------------------------------------------------

    def _log(self, msg: str) -> None:
        self._log_queue.put(str(msg))

    def _require_cnc(self) -> GrblCore:
        if self.cnc is None or not self.cnc.is_connected:
            raise GrblError("Сначала подключитесь к контроллеру")
        return self.cnc

    def _safe_params_for(self, axis: str) -> tuple[float, float]:
        step = float(self.var_step.get())
        feed = float(self.var_feed.get())
        if axis == VERTICAL_AXIS and self.var_safe_y.get():
            step = min(step, 2.0)
            feed = min(feed, 240.0)
        return max(0.01, step), max(10.0, feed)

    def _on_arrow_press(self, axis: str, direction: int) -> None:
        if self.cnc is None or not self.cnc.is_connected:
            self._log("Не подключено.")
            return
        step, feed = self._safe_params_for(axis)
        try:
            self.cnc.set_feed(axis, min(feed, self.cnc.axis(axis).max_feed))
            if self.var_mode.get() == "hold":
                self.cnc.hold(axis, direction)
            else:
                self._do_async(
                    lambda: self._require_cnc().jog_step(axis, direction, distance=step, feed=feed),
                    f"Шаг {axis}{'+' if direction > 0 else '-'}{step:g} @ {feed:g}",
                )
        except Exception as exc:
            self._log(f"Ошибка {axis}: {exc}")

    def _on_arrow_release(self, axis: str) -> None:
        if self.cnc is not None and self.cnc.is_connected and self.var_mode.get() == "hold":
            try:
                self.cnc.release(axis)
            except Exception as exc:
                self._log(f"Ошибка release({axis}): {exc}")

    def emergency_stop(self) -> None:
        self._stop_event.set()
        if self.cnc is not None and self.cnc.is_connected:
            try:
                self.cnc.release_all()
            except Exception:
                pass
        self._log("СТОП!")

    def connect_toggle(self) -> None:
        if self.cnc is not None and self.cnc.is_connected:
            self._disconnect()
            return
        try:
            baud = int(self.var_baud.get())
        except ValueError:
            messagebox.showerror("Ошибка", "Некорректная скорость (бод)")
            return
        cnc = GrblCore(
            port=self.var_port.get().strip(),
            baud=baud,
            controller=self.var_controller.get(),
            simulate=bool(self.var_simulate.get()),
        )
        cnc.on_log = self._log
        cnc.on_alarm = lambda m: self._log(f"ALARM: {m}")
        try:
            cnc.connect()
            if cnc.simulate:
                cnc.sim.limits = {"X": (0.0, 200.0), "Y": (0.0, 120.0), "Z": (0.0, 150.0)}
                cnc.sim.probe_limits = dict(cnc.sim.limits)
                cnc.sim.pos = {"X": 50.0, "Y": 60.0, "Z": 40.0, "A": 0.0}
            cnc.apply_machine()
            self.cnc = cnc
            self.btn_connect.config(text="Отключить")
            self._log(f"Подключено ({cnc.firmware_info or cnc.firmware_kind})")
        except Exception as exc:
            self._log(f"Ошибка подключения: {exc}")
            messagebox.showerror("Ошибка подключения", str(exc))

    def _disconnect(self) -> None:
        self._stop_event.set()
        cnc = self.cnc
        self.cnc = None
        if cnc is not None:
            try:
                cnc.close()
            except Exception:
                pass
        self.btn_connect.config(text="Подключить")
        self._log("Отключено.")

    def toggle_pump(self) -> None:
        self._do_async(lambda: self._require_cnc().set_pump(not self._require_cnc().pump_is_on))

    def do_home(self) -> None:
        self._stop_event.clear()
        self._do_async(lambda: self._require_cnc().home(), "Homing завершён")

    def _teach(self, bound: str) -> None:
        axis = self.var_teach_axis.get()
        def _task():
            res = self._require_cnc().teach_limit(axis, bound)
            self._log(f"Предел {axis} {bound.upper()} запомнен: {res}")
        self._do_async(_task)

    def do_discover_limits(self) -> None:
        axis = self.var_teach_axis.get()
        is_fragile = axis == VERTICAL_AXIS
        if is_fragile:
            ok = messagebox.askyesno(
                "Осторожно: хрупкая ось",
                f"На оси {axis} закреплён хрупкий вакуумный захват.\n"
                "Вы уверены, что хотите запустить автопоиск пределов?",
            )
            if not ok:
                return
        self._stop_event.clear()

        def _task():
            res = self._require_cnc().discover_limits(
                [axis],
                method="switches",
                allow_fragile=is_fragile,
                stop_event=self._stop_event,
            )[0]
            self._log(f"Поиск пределов [{axis}]: {res.message}")

        self._do_async(_task)

    def do_selftest(self) -> None:
        include_y = False
        if not self._busy:
            include_y = messagebox.askyesno(
                "Тест вертикальной оси Y",
                f"Включить осторожный тест оси {VERTICAL_AXIS} (вакуумный захват)?\n"
                "Если нажать «Нет», будут проверены только X, Z, A.",
            )
        self._stop_event.clear()

        def _task():
            report = self._require_cnc().run_selftest(
                include_fragile=include_y,
                stop_event=self._stop_event,
                on_progress=self._log,
            )
            self._log(report.format_text())

        self._do_async(_task)

    def _do_async(self, fn, done_msg: str | None = None) -> None:
        def _runner():
            self._busy = True
            try:
                fn()
                if done_msg:
                    self._log(done_msg)
            except Exception as exc:
                self._log(f"Ошибка: {exc}")
            finally:
                self._busy = False

        threading.Thread(target=_runner, daemon=True).start()

    # --- UI refresh -------------------------------------------------------

    def _poll_ui(self) -> None:
        if self._closed:
            return
        while True:
            try:
                msg = self._log_queue.get_nowait()
            except queue.Empty:
                break
            self.txt_log.config(state="normal")
            self.txt_log.insert("end", msg + "\n")
            self.txt_log.see("end")
            self.txt_log.config(state="disabled")

        if self.cnc is not None and self.cnc.is_connected:
            snap = self.cnc.get_snapshot()
            state = snap["state"]
            self.var_state.set(state)
            fg, bg = _state_style(state)
            self.lbl_state.config(fg=fg, bg=bg)
            fw = snap["firmware_info"] or snap["firmware_kind"]
            if snap["simulate"]:
                fw = f"[SIM] {fw}"
            self.var_fw.set(fw)
            self.var_pins.set(snap["pins"] or "—")
            self.var_flags.set(
                f"Home: {'да' if snap['is_homed'] else 'нет'} | "
                f"Позиция известна: {'да' if snap['position_known'] else 'нет'} | "
                f"Пределы: {'да' if snap['limits_known'] else 'не все'}"
            )
            self.btn_pump.config(text=f"Помпа: {'ВКЛ' if snap['pump_is_on'] else 'ВЫКЛ'}")
            for name, vars_map in self._coord_vars.items():
                mpos = snap["mpos"].get(name)
                wpos = snap["wpos"].get(name)
                vars_map["mpos"].set(f"{mpos:8.3f}" if mpos is not None else "   —   ")
                vars_map["wpos"].set(f"{wpos:8.3f}" if wpos is not None else "   —   ")
                ax = snap["axes"].get(name, {})
                if ax.get("has_limits"):
                    vars_map["limits"].set(f"[{ax['min_pos']:.1f} .. {ax['max_travel']:.1f}] {ax['unit']}")
                else:
                    vars_map["limits"].set("не заданы")
        else:
            self.var_state.set("Disconnected")
            fg, bg = _state_style("Disconnected")
            self.lbl_state.config(fg=fg, bg=bg)

        self.root.after(80, self._poll_ui)

    def on_close(self) -> None:
        self._closed = True
        self._disconnect()
        self.root.destroy()


def main() -> int:
    parser = argparse.ArgumentParser(description="GUI-панель управления станком PiBot FluidNC")
    parser.add_argument("--port", default=PORT)
    parser.add_argument("--baud", type=int, default=BAUD)
    parser.add_argument("--controller", default=CONTROLLER, choices=("fluidnc", "grbl"))
    parser.add_argument("--simulate", action="store_true")
    parser.add_argument("--auto-connect", action="store_true")
    parser.add_argument("--smoke-test", action="store_true", help="проверить создание GUI в headless/авто режиме и выйти")
    args = parser.parse_args()

    root = tk.Tk()
    if args.smoke_test:
        root.withdraw()
    app = CncGuiApp(
        root,
        port=args.port,
        baud=args.baud,
        controller=args.controller,
        simulate=args.simulate or args.smoke_test,
        auto_connect=args.auto_connect,
    )
    if args.smoke_test:
        app.connect_toggle()
        root.update()
        app._poll_ui()
        snap = app.cnc.get_snapshot() if app.cnc else {}
        print("GUI smoke-test OK:", snap.get("state"), snap.get("firmware_kind"))
        app.on_close()
        return 0
    root.mainloop()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
