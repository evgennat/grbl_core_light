"""Публичное ядро управления станком (PiBot FluidNC V4.96 Pro / GRBL + DM542).

Его импортирует и тестовая программа, и GUI, и основная программа под
управлением компьютерным зрением.

Потоки:
  grbl-reader     — читает ответы контроллера (FluidNC / grbl-Mega-5X)
  grbl-status     — шлёт `?` (положение и пины Pn:, не блокирует движение)
  grbl-callbacks  — ваши on_status / on_alarm, чтобы не встать в deadlock
  grbl-jog        — пока клавиша зажата, подкладывает короткие $J и сразу
                    обрывает их байтом 0x85, когда клавишу отпустили
"""

from __future__ import annotations

import math
import re
import threading
import time
from pathlib import Path

from grbl_core.fluidnc import generate_fluidnc_yaml, save_fluidnc_yaml
from grbl_core.limits import (
    AxisLimitRecord,
    LimitDiscoveryResult,
    LimitsStore,
    discover_axis_limits,
)
from grbl_core.link import GrblLink, Reply, SimSerial, Status
from grbl_core.profile import (
    AXIS_ORDER,
    DM542_MAX_STEP_HZ,
    DM542_RECOMMENDED_PULSE_US,
    Axis,
    default_axes,
    exceeds_dm542,
    grbl_axis_index,
    step_frequency_hz,
)
from grbl_core.selftest import SelfTestReport, run_selftest

_COMMENT = re.compile(r"\([^)]*\)|;.*$")


class GrblError(RuntimeError):
    pass


class GrblCore:
    def __init__(
        self,
        port: str | None = None,
        baud: int | None = None,
        simulate: bool = False,
        axes: list[Axis] | None = None,
        poll_interval: float | None = None,
        controller: str | None = None,
        limits_file: str | Path | None = None,
        auto_load_limits: bool | None = None,
    ):
        from grbl_core.machine_config import (
            BAUD,
            BENCH_MODE,
            BOARD,
            CONTROLLER,
            LIMITS_FILE,
            POLL_INTERVAL,
            PORT,
            PUMP_AXIS,
            PUMP_INDEX,
            PUMP_MODE,
            RESET_SETTLE_S,
        )

        self.controller = (CONTROLLER if controller is None else controller).lower()
        self.board = BOARD
        self.port = PORT if port is None else port
        self.baud = BAUD if baud is None else baud
        self.simulate = simulate
        self.axes = {axis.name: axis for axis in (axes or default_axes())}
        self.poll_interval = POLL_INTERVAL if poll_interval is None else poll_interval
        self.reset_settle_s = RESET_SETTLE_S
        self.bench_mode_enabled = bool(BENCH_MODE)
        self.pump_mode = PUMP_MODE
        self.pump_index = PUMP_INDEX
        self.pump_axis = PUMP_AXIS
        self.pump_is_on = False
        self.on_log = None
        self.on_status = None
        self.on_alarm = None
        self.sim: SimSerial | None = None

        self.firmware_kind: str = self.controller
        self.firmware_info: str = ""
        self.is_homed: bool = False
        self.position_known: bool = False
        self.last_alarm: str = ""
        self.limits_file = Path(LIMITS_FILE if limits_file is None else limits_file)
        self._limits_store = LimitsStore(self.limits_file)
        self.limit_records: dict[str, AxisLimitRecord] = {}
        self._partial_limits: dict[str, dict[str, float]] = {}

        self._axes_lock = threading.RLock()
        self._held_lock = threading.Lock()
        self._held: dict[str, int] = {}
        self._jog_generation = 0
        self._held_event = threading.Event()
        self._stop = threading.Event()
        self._abort = threading.Event()
        self._alarm_active = False
        self._unlock_time = 0.0
        self._link: GrblLink | None = None
        self._jog_thread: threading.Thread | None = None

        should_load = (not simulate) if auto_load_limits is None else bool(auto_load_limits)
        if should_load and self.limits_file.exists():
            try:
                self.load_limits()
            except Exception as exc:
                self._log(f"не удалось загрузить пределы из {self.limits_file}: {exc}")

    # --- свойства состояния -----------------------------------------------

    @property
    def is_connected(self) -> bool:
        return self._link is not None

    @property
    def limits_known(self) -> bool:
        with self._axes_lock:
            return all(axis.has_limits() for axis in self.axes.values())

    # --- соединение -------------------------------------------------------

    def connect(self) -> None:
        if self._link is not None:
            raise GrblError("уже подключено")
        names = [name for name in AXIS_ORDER if name in self.axes]
        if self.simulate:
            self.sim = SimSerial(names, mode=self.controller)
            transport = self.sim
        else:
            transport = _open_transport(self.port, self.baud)
        link = GrblLink(transport, names)
        link.poll_interval = self.poll_interval
        link.on_status = self._relay_status
        link.on_alarm = self._relay_alarm
        link.on_info = self._relay_info
        self._link = link
        if not self.simulate:
            time.sleep(self.reset_settle_s)
        link.start()
        try:
            self._probe_firmware(link)
            reply = link.command("$X", timeout=2.0)
            if not reply.ok:
                raise GrblError(reply.text or "нет ответа на $X")
            self._alarm_active = False
            self.last_alarm = ""
            # Первичный запрос статуса сразу после подключения
            link.status_query()
        except Exception:
            self.close()
            raise
        self._stop.clear()
        self._abort.clear()
        self._jog_thread = threading.Thread(target=self._jog_loop, name="grbl-jog", daemon=True)
        self._jog_thread.start()

    def _probe_firmware(self, link: GrblLink) -> None:
        try:
            reply = link.command("$I", timeout=1.5)
            joined = " | ".join(reply.lines)
            if "fluidnc" in joined.lower():
                link.firmware_kind = "fluidnc"
                if not link.firmware_info:
                    link.firmware_info = reply.lines[0] if reply.lines else "FluidNC"
            elif link.firmware_kind == "unknown" and reply.ok:
                link.firmware_kind = self.controller
        except Exception:
            pass
        if link.firmware_kind != "unknown":
            self.firmware_kind = link.firmware_kind
        if link.firmware_info:
            self.firmware_info = link.firmware_info

    def close(self) -> None:
        self._stop.set()
        self._abort.set()
        self._held_event.set()
        link = self._link
        if link is not None:
            try:
                link.jog_cancel()
            except Exception:
                pass
        thread = self._jog_thread
        if thread is not None and thread is not threading.current_thread():
            thread.join(timeout=1.5)
        if link is not None:
            link.close()
        self._link = None
        self._jog_thread = None

    def __enter__(self) -> "GrblCore":
        self.connect()
        return self

    def __exit__(self, *_) -> None:
        self.close()

    # --- живые параметры --------------------------------------------------

    def axis(self, name: str) -> Axis:
        try:
            return self.axes[name.upper()]
        except KeyError as exc:
            raise GrblError(f"нет оси {name}") from exc

    def set_step(self, name: str, step: float) -> float:
        if step <= 0:
            raise ValueError("шаг должен быть > 0")
        with self._axes_lock:
            self.axis(name).step = float(step)
            return self.axis(name).step

    def set_feed(self, name: str, feed: float) -> float:
        if feed <= 0:
            raise ValueError("подача должна быть > 0")
        with self._axes_lock:
            axis = self.axis(name)
            if feed > axis.max_feed:
                raise ValueError(
                    f"подача {feed} выше max_feed {axis.max_feed}. "
                    "Сначала поднимите max_feed, если драйвер и механика тянут."
                )
            axis.feed = float(feed)
        self._retarget()
        return feed

    def set_max_feed(self, name: str, feed: float, to_grbl: bool = False) -> float:
        if feed <= 0:
            raise ValueError("подача должна быть > 0")
        with self._axes_lock:
            axis = self.axis(name)
            axis.max_feed = float(feed)
            if axis.feed > axis.max_feed:
                axis.feed = axis.max_feed
        if to_grbl:
            self.push_axis(name)
        self._retarget()
        return feed

    def scale_steps(self, factor: float) -> None:
        if factor <= 0:
            raise ValueError("множитель должен быть > 0")
        with self._axes_lock:
            for axis in self.axes.values():
                axis.step = max(0.001, axis.step * factor)

    def scale_feeds(self, factor: float) -> None:
        if factor <= 0:
            raise ValueError("множитель должен быть > 0")
        with self._axes_lock:
            for axis in self.axes.values():
                axis.feed = min(axis.max_feed, max(1.0, axis.feed * factor))
        self._retarget()

    def configure(self, name: str, to_grbl: bool = False, **fields) -> Axis:
        allowed = {
            "step",
            "feed",
            "max_feed",
            "accel",
            "continuous_window",
            "max_travel",
            "min_pos",
            "steps_per_unit",
            "unit",
            "fragile",
            "safe_margin",
            "test_distance",
            "test_feed",
            "homing_dir",
            "homing_cycle",
            "homing_seek_feed",
            "homing_feed",
            "pulloff_mm",
            "invert",
        }
        unknown = set(fields) - allowed
        if unknown:
            raise ValueError(f"неизвестные поля: {', '.join(sorted(unknown))}")
        with self._axes_lock:
            axis = self.axis(name)
            for key, value in fields.items():
                setattr(axis, key, value)
            axis._check()
            if axis.feed > axis.max_feed:
                axis.feed = axis.max_feed
        if to_grbl:
            self.push_axis(name)
        if {"feed", "max_feed", "continuous_window", "max_travel", "min_pos", "safe_margin"} & set(fields):
            self._retarget()
        return axis

    def set_steps_per_unit(self, name: str, steps: float, to_grbl: bool = True) -> None:
        if steps <= 0:
            raise ValueError("steps/unit должен быть > 0")
        with self._axes_lock:
            self.axis(name).steps_per_unit = float(steps)
        if to_grbl and self._link is not None:
            self.push_axis(name)

    # --- команды движения -------------------------------------------------

    def jog_step(self, name: str, direction: int = 1, *, distance: float | None = None, feed: float | None = None) -> Reply:
        """Один шаг текущим `axis.step` и `axis.feed`. Не зависит от G90/G91."""
        self._require()
        name = name.upper()
        with self._held_lock:
            if self._held:
                raise GrblError("сначала отпустите непрерывный ход")
        with self._axes_lock:
            axis = self.axis(name)
            step = axis.step if distance is None else abs(float(distance))
            delta = step * (1 if direction > 0 else -1)
            eff_feed = axis.clamped_feed(feed)
            if not self.bench_mode_enabled and axis.has_limits():
                status = self.get_status()
                cur = status.mpos.get(name, 0.0) if status else 0.0
                self.check_bounds({name: cur + delta})
        reply = self._link.command(f"$J=G91 {name}{delta:.4f} F{eff_feed:.1f}", timeout=2.0)
        if not reply.ok:
            raise GrblError(reply.text)
        return reply

    def hold(self, name: str, direction: int) -> None:
        """Зажать ось. direction: +1 или -1. Повтор того же знака игнорируется."""
        self._require()
        self._mutate_held(name, direction)

    def release(self, name: str) -> None:
        self._require()
        self._mutate_held(name, 0)

    def release_all(self) -> None:
        """Мгновенный стоп ручного хода (0x85), не soft-reset."""
        if self._link is None:
            return
        with self._held_lock:
            self._held.clear()
            self._jog_generation += 1
        self._link.jog_cancel()
        self._held_event.set()

    def stop(self) -> None:
        self.release_all()

    def reset(self) -> None:
        """Мягкий сброс контроллера (ctrl-x). Движение обрывается."""
        self._abort.set()
        self.is_homed = False
        self.position_known = False
        with self._held_lock:
            self._held.clear()
            self._jog_generation += 1
        self._held_event.set()
        if self._link is not None:
            self._link.soft_reset()

    def command(self, line: str, timeout: float = 5.0) -> str:
        self._require()
        reply = self._link.command(line, timeout=timeout)
        if not reply.ok:
            raise GrblError(reply.text)
        return reply.text

    def command_reply(self, line: str, timeout: float = 5.0) -> Reply:
        """Выполнить команду и вернуть полный Reply вместе с многострочным ответом."""
        self._require()
        reply = self._link.command(line, timeout=timeout)
        if not reply.ok:
            raise GrblError(reply.text)
        return reply

    def wait_idle(self, timeout: float = 30.0) -> Status:
        """Ждать перехода контроллера в Idle (только свежий статус после старта ожидания)."""
        link = self._require()
        started = time.time()
        deadline = started + timeout
        last_query = 0.0
        while time.time() < deadline:
            if self._stop.is_set() or self._abort.is_set():
                self.release_all()
                raise GrblError("операция прервана")
            if self._alarm_active:
                raise GrblError(self.last_alarm or "ALARM")
            now = time.time()
            if now - last_query >= 0.04:
                link.status_query()
                last_query = now
            status = self.get_status()
            if status is not None and status.t >= started:
                if status.state.startswith("Alarm"):
                    self._alarm_active = True
                    raise GrblError(self.last_alarm or status.state)
                if status.state == "Idle":
                    return status
            time.sleep(0.015)
        raise GrblError(f"таймаут ожидания Idle ({timeout:.1f} с)")

    def check_bounds(self, targets: dict[str, float]) -> None:
        """Проверить абсолютные машинные координаты по калиброванным границам."""
        with self._axes_lock:
            for name, pos in targets.items():
                axis = self.axis(name)
                bounds = axis.safe_bounds()
                if bounds is None:
                    continue
                lo, hi = bounds
                if pos < lo - 1e-4 or pos > hi + 1e-4:
                    raise GrblError(
                        f"Выход за пределы оси {axis.name}: {pos:.3f} {axis.unit} "
                        f"вне [{lo:.3f} .. {hi:.3f}]"
                    )

    def move_to(
        self,
        targets: dict[str, float],
        *,
        feed: float | None = None,
        wait: bool = True,
        timeout: float = 30.0,
        use_machine_coords: bool = True,
    ) -> Status | None:
        """Переместить указанные оси в абсолютные координаты (удобно для CV-цикла).

        Проверяет калиброванные мягкие границы ДО отправки команды.
        """
        self._require()
        if not targets:
            return self.get_status()
        with self._held_lock:
            if self._held:
                raise GrblError("нельзя выполнить move_to, пока зажат jog")
        norm = {k.upper(): float(v) for k, v in targets.items()}
        # Для любой оси, у которой уже заданы пределы, всегда проверяем границы ДО отправки!
        if use_machine_coords:
            check = {name: val for name, val in norm.items() if self.axis(name).has_limits()}
            if check:
                self.check_bounds(check)

        with self._axes_lock:
            feeds = []
            parts = []
            for name, val in norm.items():
                axis = self.axis(name)
                feeds.append(axis.clamped_feed(feed))
                parts.append(f"{name}{val:.4f}")
        eff_feed = min(feeds)
        prefix = "G53 G90 G1" if use_machine_coords else "G90 G1"
        self._abort.clear()
        self.command(f"{prefix} {' '.join(parts)} F{eff_feed:.1f}", timeout=timeout)
        if wait:
            return self.wait_idle(timeout=timeout)
        return None

    def move_rel(
        self,
        deltas: dict[str, float],
        *,
        feed: float | None = None,
        wait: bool = True,
        timeout: float = 30.0,
    ) -> Status | None:
        """Относительное перемещение (удобно для коррекций из компьютерного зрения)."""
        self._require()
        if not deltas:
            return self.get_status()
        with self._held_lock:
            if self._held:
                raise GrblError("нельзя выполнить move_rel, пока зажат jog")
        norm = {k.upper(): float(v) for k, v in deltas.items()}
        status = self.get_status()
        if status is not None:
            targets = {name: status.mpos.get(name, 0.0) + d for name, d in norm.items() if self.axis(name).has_limits()}
            if targets:
                self.check_bounds(targets)
        with self._axes_lock:
            feeds = [self.axis(name).clamped_feed(feed) for name in norm]
            parts = [f"{name}{val:.4f}" for name, val in norm.items()]
        eff_feed = min(feeds)
        self._abort.clear()
        self.command(f"G91 G1 {' '.join(parts)} F{eff_feed:.1f}", timeout=timeout)
        if wait:
            return self.wait_idle(timeout=timeout)
        return None

    def run_program(self, gcode: str, timeout_per_line: float = 120.0) -> int:
        """Потоковая отправка программы. Ждёт `ok` на каждую строку."""
        self._require()
        with self._held_lock:
            if self._held:
                raise GrblError("нельзя слать программу, пока зажат jog")
        self._abort.clear()
        sent = 0
        for raw in gcode.splitlines():
            if self._stop.is_set() or self._abort.is_set():
                break
            line = _COMMENT.sub("", raw).strip()
            if not line:
                continue
            reply = self._link.command(line, timeout=timeout_per_line)
            if not reply.ok:
                raise GrblError(f"{line}: {reply.text}")
            sent += 1
        return sent

    def abort_program(self) -> None:
        self._abort.set()
        if self._link is not None:
            self._link.feed_hold()

    def resume(self) -> None:
        self._require()
        self._link.cycle_start()

    def unlock(self) -> None:
        self._alarm_active = False
        self.last_alarm = ""
        self._unlock_time = time.time()
        self.command("$X")
        if self._link is not None:
            self._link.status_query()

    # --- положение, homing и пределы --------------------------------------

    def home(self, timeout: float = 120.0) -> None:
        """Полный цикл homing ($H). На FluidNC порядок задаётся homing.cycle в YAML."""
        self._require()
        self._abort.clear()
        self.command("$H", timeout=timeout)
        self._alarm_active = False
        self.last_alarm = ""
        self.is_homed = True
        self.position_known = True

    def home_axis(self, axis_name: str, timeout: float = 120.0) -> None:
        """Homing одной оси ($H=X для FluidNC, $HX для GRBL)."""
        self._require()
        name = axis_name.upper()
        self.axis(name)
        self._abort.clear()
        cmd = f"$H={name}" if self.firmware_kind == "fluidnc" else f"$H{name}"
        self.command(cmd, timeout=timeout)
        self._alarm_active = False
        self.last_alarm = ""
        self.position_known = True

    def set_zero(self, axes: list[str] | None = None) -> None:
        """Задать текущий рабочий ноль (WPos = 0) через G10 L20 P1."""
        self._require()
        names = [a.upper() for a in (axes if axes is not None else list(self.axes.keys()))]
        words = " ".join(f"{name}0" for name in names)
        self.command(f"G10 L20 P1 {words}", timeout=3.0)
        self.position_known = True
        self._link.status_query()

    def set_axis_limits(
        self,
        axis_name: str,
        min_pos: float,
        max_travel: float,
        *,
        source: str = "manual",
        save: bool = True,
    ) -> AxisLimitRecord:
        name = axis_name.upper()
        if max_travel <= min_pos:
            raise ValueError(f"max_travel ({max_travel}) должен быть > min_pos ({min_pos})")
        with self._axes_lock:
            axis = self.axis(name)
            axis.min_pos = float(min_pos)
            axis.max_travel = float(max_travel)
        from grbl_core.limits import _now_iso

        rec = AxisLimitRecord(
            axis=name,
            min_pos=float(min_pos),
            max_travel=float(max_travel),
            source=source,
            updated_at=_now_iso(),
        )
        self.limit_records[name] = rec
        if save:
            self.save_limits()
        self._retarget()
        return rec

    def teach_limit(
        self,
        axis_name: str,
        bound: str,
        value: float | None = None,
        *,
        save: bool = True,
    ) -> AxisLimitRecord | float:
        """Запомнить текущую (или переданную) позицию как 'min' или 'max' оси."""
        name = axis_name.upper()
        self.axis(name)
        b = bound.lower()
        if b not in ("min", "max"):
            raise ValueError("bound должен быть 'min' или 'max'")
        if value is None:
            status = self.refresh_status() if self._link is not None else None
            if status is None:
                raise GrblError("нет позиции для фиксации границы")
            pos = float(status.mpos.get(name, 0.0))
        else:
            pos = float(value)

        entry = self._partial_limits.setdefault(name, {})
        if name in self.limit_records:
            entry.setdefault("min", self.limit_records[name].min_pos)
            entry.setdefault("max", self.limit_records[name].max_travel)
        entry[b] = pos
        if "min" in entry and "max" in entry and entry["max"] > entry["min"]:
            return self.set_axis_limits(name, entry["min"], entry["max"], source="manual", save=save)
        return pos

    def discover_limits(
        self,
        axes: list[str] | None = None,
        *,
        method: str = "switches",
        search_step: float = 2.0,
        max_distance: float | None = None,
        feed: float | None = None,
        allow_fragile: bool = False,
        stop_event: threading.Event | None = None,
        save: bool = True,
    ) -> list[LimitDiscoveryResult]:
        """Автоматически найти границы [min_pos, max_travel] по концевикам или probe."""
        self._require()
        names = [a.upper() for a in (axes if axes is not None else list(self.axes.keys()))]
        results = []
        for name in names:
            if stop_event is not None and stop_event.is_set():
                break
            res = discover_axis_limits(
                self,
                name,
                method=method,
                search_step=search_step,
                max_distance=max_distance,
                feed=feed,
                allow_fragile=allow_fragile,
                stop_event=stop_event,
                save=save,
            )
            results.append(res)
        return results

    def save_limits(self, path: str | Path | None = None) -> Path:
        store = self._limits_store if path is None else LimitsStore(path)
        return store.save(self.limit_records, board=self.board, firmware=self.firmware_info or self.firmware_kind)

    def load_limits(self, path: str | Path | None = None) -> dict[str, AxisLimitRecord]:
        store = self._limits_store if path is None else LimitsStore(path)
        loaded = store.load()
        with self._axes_lock:
            for name, rec in loaded.items():
                if name in self.axes and rec.max_travel > rec.min_pos:
                    self.axes[name].min_pos = rec.min_pos
                    self.axes[name].max_travel = rec.max_travel
                    self.limit_records[name] = rec
        return dict(self.limit_records)

    def enable_soft_limits(self, enabled: bool) -> None:
        self.bench_mode_enabled = not bool(enabled)
        if self._link is not None and self.firmware_kind != "fluidnc":
            self.set_grbl(20, 1 if enabled else 0)
        self._log(
            f"программные пределы ядра: {'ВКЛ' if enabled else 'ВЫКЛ'}"
            + (" (в FluidNC также задаются в config.yaml)" if self.firmware_kind == "fluidnc" else "")
        )

    def get_last_probe(self) -> tuple[dict[str, float] | None, bool]:
        if self._link is None:
            return None, False
        return self._link.last_probe, self._link.last_probe_ok

    # --- самотест и экспорт YAML ------------------------------------------

    def run_selftest(self, **kwargs) -> SelfTestReport:
        """Безопасный прогон по всем осям (вертикальная Y — с осторожностью!)."""
        return run_selftest(self, **kwargs)

    def export_fluidnc_yaml(self, path: str | Path | None = None, **kwargs) -> str:
        from grbl_core.machine_config import BOARD, PULSE_US, WIRING

        kwargs.setdefault("board", BOARD)
        kwargs.setdefault("pulse_us", PULSE_US)
        kwargs.setdefault("wiring", WIRING)
        with self._axes_lock:
            axes_copy = dict(self.axes)
        yaml_text = generate_fluidnc_yaml(axes_copy, **kwargs)
        if path is not None:
            save_fluidnc_yaml(path, axes_copy, **kwargs)
        return yaml_text

    def query_fluidnc_config(self) -> list[str]:
        reply = self.command_reply("$Config/Dump", timeout=5.0)
        return list(reply.lines)

    # --- помпа ------------------------------------------------------------

    def set_pump(self, on: bool) -> None:
        self._require()
        self.pump_is_on = bool(on)
        if self.pump_mode == "axis":
            if on:
                self.hold(self.pump_axis, +1)
            else:
                self.release(self.pump_axis)
            return
        if self.pump_mode == "coolant":
            self.command("M8" if on else "M9")
            return
        if self.pump_mode == "relay":
            # Заводской config.yaml на V49PBV496PRO держит gpio.26 (реле JQC-3FF) как Relay T0
            self.command("M3 S1" if on else "M5")
            return
        if self.pump_mode == "digital_sync":
            self.command(f"M62 P{self.pump_index}" if on else f"M63 P{self.pump_index}")
            return
        # immediate digital output
        self.command(f"M64 P{self.pump_index}" if on else f"M65 P{self.pump_index}")

    # --- настройки FluidNC / GRBL / DM542 ---------------------------------

    def set_grbl(self, number: int, value) -> None:
        self._require()
        if isinstance(value, float):
            text = f"{value:.4f}".rstrip("0").rstrip(".")
        else:
            text = str(value)
        reply = self._link.command(f"${int(number)}={text}", timeout=3.0)
        if not reply.ok:
            raise GrblError(reply.text)

    def refresh_settings(self) -> dict:
        self._require()
        reply = self._link.command("$$", timeout=3.0)
        if not reply.ok:
            raise GrblError(reply.text)
        return dict(self._link.settings)

    def push_axis(self, name: str) -> None:
        """Записать steps/unit, max rate, accel и travel в EEPROM (для legacy GRBL)."""
        self._require()
        with self._axes_lock:
            axis = self.axis(name)
            index = grbl_axis_index(axis.name)
            steps = axis.steps_per_unit
            max_feed = axis.max_feed
            accel = axis.accel
            travel = axis.max_travel
        if steps > 0:
            self._warn_rate(axis.name, steps, max_feed)
        if self.firmware_kind == "fluidnc" and not self.simulate:
            self._log(
                f"{axis.name}: на FluidNC кинематика задаётся в config.yaml "
                "(используйте export_fluidnc_yaml() для генерации)"
            )
            return
        if steps > 0:
            self.set_grbl(100 + index, steps)
        self.set_grbl(110 + index, max_feed)
        if accel > 0:
            self.set_grbl(120 + index, accel)
        if travel > 0:
            self.set_grbl(130 + index, travel)

    def apply_dm542_timing(self) -> None:
        """$0 = 10 мкс (GRBL) или проверка импульса для FluidNC."""
        if self.firmware_kind == "fluidnc" and not self.simulate:
            self._log(f"FluidNC: длительность импульса задаётся в YAML (stepping.pulse_us: {DM542_RECOMMENDED_PULSE_US})")
            return
        self.set_grbl(0, DM542_RECOMMENDED_PULSE_US)

    def bench_mode(self) -> None:
        """Выключить обязательный homing и мягкие лимиты. Для стола без датчиков."""
        self.bench_mode_enabled = True
        if self.firmware_kind != "fluidnc" or self.simulate:
            self.set_grbl(20, 0)
            self.set_grbl(21, 0)
            self.set_grbl(22, 0)
        self.unlock()

    def apply_machine(self) -> None:
        """Применить параметры machine_config.py к контроллеру.

        На legacy grbl-Mega-5X записывает $0, $2=0, $3, $4=0, $20..$22 и $100..$130.
        На PiBot FluidNC основные параметры хранятся в config.yaml на ESP32:
        ядро проверяет связь, выставляет режим отчёта статуса и выводит подсказку.
        """
        from grbl_core.machine_config import BENCH_MODE, PULSE_US, direction_mask

        self.bench_mode_enabled = bool(BENCH_MODE)
        if self.firmware_kind == "fluidnc" and not self.simulate:
            try:
                self.set_grbl(10, 1)  # просим MPos+WCO в статусе
            except Exception:
                pass
            if BENCH_MODE:
                self.unlock()
            self._log(
                f"FluidNC ({self.board}): параметры осей задаются в config.yaml. "
                "Для выгрузки актуального файла вызовите cnc.export_fluidnc_yaml('config.yaml')."
            )
            return

        if BENCH_MODE:
            self.bench_mode()
        self.set_grbl(0, PULSE_US)
        # Схема "общий катод" (минусы на GND, сигналы на плюс PUL+/DIR+):
        # $2=0 (Active High импульсы шагов: 0V -> 5V)
        # $4=0 (Active Low включение драйверов)
        self.set_grbl(2, 0)
        self.set_grbl(3, direction_mask())
        self.set_grbl(4, 0)
        for name in list(self.axes):
            self.push_axis(name)

    def driver_warnings(self) -> list[str]:
        notes = []
        with self._axes_lock:
            snapshot = [(a.name, a.steps_per_unit, a.max_feed, a.unit) for a in self.axes.values()]
        for name, steps, feed, unit in snapshot:
            if steps <= 0:
                continue
            hz = step_frequency_hz(steps, feed)
            if hz > DM542_MAX_STEP_HZ:
                notes.append(
                    f"{name}: {hz:.0f} Гц при max_feed {feed} {unit}/мин "
                    f"> {DM542_MAX_STEP_HZ} Гц (потолок DM542)"
                )
        return notes

    def get_status(self) -> Status | None:
        if self._link is None:
            return None
        return self._link.get_status()

    def get_position(self) -> dict[str, float]:
        status = self.get_status()
        return dict(status.mpos) if status is not None else {name: 0.0 for name in self.axes}

    def get_snapshot(self) -> dict:
        """Потокобезопасный снимок состояния станка для GUI и компьютерного зрения."""
        status = self.get_status()
        with self._axes_lock:
            axes_info = {
                name: {
                    "unit": axis.unit,
                    "step": axis.step,
                    "feed": axis.feed,
                    "max_feed": axis.max_feed,
                    "min_pos": axis.min_pos,
                    "max_travel": axis.max_travel,
                    "has_limits": axis.has_limits(),
                    "fragile": axis.fragile,
                    "safe_margin": axis.safe_margin,
                }
                for name, axis in self.axes.items()
            }
        return {
            "connected": self.is_connected,
            "simulate": self.simulate,
            "board": self.board,
            "firmware_kind": self.firmware_kind,
            "firmware_info": self.firmware_info,
            "state": status.state if status is not None else "Disconnected",
            "mpos": dict(status.mpos) if status is not None else {},
            "wpos": dict(status.wpos) if status is not None else {},
            "pins": status.pins if status is not None else "",
            "feed": status.feed if status is not None else 0.0,
            "pump_is_on": self.pump_is_on,
            "is_homed": self.is_homed,
            "position_known": self.position_known,
            "limits_known": self.limits_known,
            "bench_mode": self.bench_mode_enabled,
            "alarm": self.last_alarm,
            "axes": axes_info,
        }

    def refresh_status(self, timeout: float = 0.6) -> Status:
        self._require()
        started = time.time()
        self._link.status_query()
        deadline = started + timeout
        while time.time() < deadline:
            status = self.get_status()
            if status is not None and status.t >= started:
                return status
            time.sleep(0.01)
        raise GrblError("нет статусного ответа")

    # --- внутренности jog -------------------------------------------------

    def _require(self) -> GrblLink:
        if self._link is None:
            raise GrblError("нет соединения, сначала connect()")
        return self._link

    def _epoch(self) -> int:
        with self._held_lock:
            return self._jog_generation

    def _snapshot(self) -> tuple[dict[str, int], int]:
        with self._held_lock:
            return dict(self._held), self._jog_generation

    def _mutate_held(self, name: str, direction: int) -> None:
        name = name.upper()
        new = 0 if direction == 0 else (1 if direction > 0 else -1)
        with self._held_lock:
            old = self._held.get(name, 0)
            if old == new:
                return
            if name not in self.axes and new != 0:
                raise GrblError(f"нет оси {name}")
            if new == 0:
                self._held.pop(name, None)
            else:
                self._held[name] = new
            self._jog_generation += 1
        self._held_event.set()

    def _retarget(self) -> None:
        """Скорость/окно изменились в полёте — оборвать текущий $J и собрать новый."""
        with self._held_lock:
            moving = bool(self._held)
            if moving:
                self._jog_generation += 1
        if moving and self._link is not None:
            self._link.jog_cancel()
            self._held_event.set()

    def _plan(self, held: dict[str, int], distance: float | None = None) -> tuple[str | None, float]:
        with self._axes_lock:
            specs = {axis.name: axis for axis in self.axes.values()}
        status = self.get_status()
        words: list[tuple[str, float]] = []
        feeds: list[float] = []
        for name in AXIS_ORDER:
            direction = held.get(name)
            axis = specs.get(name)
            if not direction or axis is None:
                continue
            room = axis.continuous_window if distance is None else distance
            if not self.bench_mode_enabled and axis.has_limits() and status is not None:
                pos = status.mpos.get(name, 0.0)
                margin = max(0.05, axis.safe_margin)
                if direction > 0:
                    room = min(room, max(0.0, axis.max_travel - pos - margin))
                else:
                    room = min(room, max(0.0, pos - axis.min_pos - margin))
            if room < 1e-4:
                continue
            words.append((name, room * direction))
            feeds.append(axis.clamped_feed())
        if not words or not feeds:
            return None, 0.0
        feed = min(feeds)
        path = math.sqrt(sum(d * d for _, d in words))
        duration = path / feed * 60.0 if feed else 0.0
        body = " ".join(f"{name}{d:.4f}" for name, d in words)
        return f"$J=G91 {body} F{feed:.1f}", duration

    def _jog_loop(self) -> None:
        latched: dict[str, int] = {}
        sent_gen: int | None = None
        cancel_in_progress = False
        cancel_time = 0.0
        last_send_time = 0.0
        last_duration = 0.0

        while not self._stop.is_set():
            self._held_event.wait(0.02)
            if self._stop.is_set():
                break
            self._held_event.clear()

            try:
                held, gen = self._snapshot()
                link = self._link
                if link is None:
                    break
                link.polling = True
                status = link.get_status()
                state = status.state if status is not None else None

                if self._alarm_active or (
                    state is not None and state.startswith("Alarm") and status.t >= self._unlock_time
                ):
                    if not self._alarm_active:
                        self._alarm_active = True
                    if latched or cancel_in_progress:
                        latched = {}
                        sent_gen = None
                        cancel_in_progress = False
                    continue

                if cancel_in_progress:
                    if state == "Idle":
                        cancel_in_progress = False
                    elif state is not None and state.startswith("Hold"):
                        if time.time() - cancel_time >= 0.5:
                            link.status_query()
                            cancel_time = time.time()
                        continue
                    elif time.time() - cancel_time >= 1.5:
                        link.status_query()
                        cancel_time = time.time()
                        continue
                    else:
                        continue

                # 2. Все оси отпущены — отменяем только свой непрерывный ход (latched),
                #    чтобы не обрывать одиночные $J= от jog_step(), selftest и discover_limits!
                #    Явный stop() / release_all() по-прежнему шлёт 0x85 безусловно.
                if not held:
                    if latched:
                        link.jog_cancel()
                        link.status_query()
                        cancel_in_progress = True
                        cancel_time = time.time()
                        latched = {}
                        sent_gen = None
                    continue

                if held != latched or gen != sent_gen:
                    if state == "Jog":
                        link.jog_cancel()
                        link.status_query()
                        cancel_in_progress = True
                        cancel_time = time.time()
                        latched = {}
                        sent_gen = None
                        continue

                    if state is not None and state.startswith("Hold"):
                        link.status_query()
                        continue

                    if state is None and latched:
                        link.status_query()
                        continue

                    command, duration = self._plan(held)
                    if not command:
                        continue
                    self._log(command)
                    reply = link.command(command, timeout=1.0)
                    if reply.ok:
                        latched = dict(held)
                        sent_gen = gen
                        last_send_time = time.time()
                        last_duration = duration
                        link.status_query()
                    else:
                        self._log(f"jog отклонён: {reply.text}")
                        link.jog_cancel()
                        link.status_query()
                        cancel_in_progress = True
                        cancel_time = time.time()
                        latched = {}
                        sent_gen = None
                    continue

                if state == "Idle" and status is not None and status.t >= last_send_time:
                    command, duration = self._plan(held)
                    if not command:
                        continue
                    self._log(command)
                    reply = link.command(command, timeout=1.0)
                    if reply.ok:
                        last_send_time = time.time()
                        last_duration = duration
                        link.status_query()
                    continue

                if state == "Jog" and last_duration > 0.1:
                    elapsed = time.time() - last_send_time
                    if elapsed >= last_duration * 0.7:
                        command, duration = self._plan(held)
                        if command:
                            self._log(command)
                            reply = link.command(command, timeout=1.0)
                            if reply.ok:
                                last_send_time = time.time()
                                last_duration = duration

            except Exception as exc:
                latched = {}
                sent_gen = None
                cancel_in_progress = False
                self._log(f"jog: {exc}")

    def _warn_rate(self, name: str, steps: float, feed: float) -> None:
        if exceeds_dm542(steps, feed):
            hz = step_frequency_hz(steps, feed)
            self._log(
                f"{name}: {hz:.0f} Гц выше {DM542_MAX_STEP_HZ} Гц. "
                "Уменьшите микрошаг на DIP или max_feed."
            )

    def _log(self, message: str) -> None:
        if self.on_log is not None:
            self.on_log(message)

    def _relay_status(self, status: Status) -> None:
        if self.on_status is not None:
            self.on_status(status)

    def _relay_alarm(self, message: str) -> None:
        self._alarm_active = True
        self.last_alarm = message
        self._log(message)
        if self.on_alarm is not None:
            self.on_alarm(message)

    def _relay_info(self, message: str) -> None:
        self._log(message)


def _open_transport(port: str, baud: int):
    import serial

    try:
        return serial.Serial(port, baud, timeout=0.1, write_timeout=1)
    except serial.SerialException as exc:
        raise GrblError(
            f"не открылся {port}: {exc}. "
            "Проверьте USB-кабель и что пользователь в группе dialout."
        ) from exc
