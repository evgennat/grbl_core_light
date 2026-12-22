"""Безопасный автотест прогона по всем осям (с защитой хрупкой оси Y).

Вызывается и из CLI (`examples/axis_selftest.py`), и из GUI, и из основной
программы с компьютерным зрением при старте/диагностике станка.
"""

from __future__ import annotations

import threading
import time
from dataclasses import asdict, dataclass
from typing import TYPE_CHECKING, Callable

if TYPE_CHECKING:
    from grbl_core.core import GrblCore


@dataclass
class AxisTestResult:
    axis: str
    status: str  # "PASS" | "FAIL" | "SKIP"
    fragile: bool
    unit: str
    start_pos: float | None = None
    peak_pos: float | None = None
    end_pos: float | None = None
    commanded_delta: float = 0.0
    measured_delta: float | None = None
    return_error: float | None = None
    feed: float = 0.0
    duration_s: float = 0.0
    message: str = ""


@dataclass
class SelfTestReport:
    firmware: str
    board: str
    overall_ok: bool
    results: list[AxisTestResult]
    pump_status: str = "SKIP"
    notes: list[str] = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.notes is None:
            self.notes = []

    def to_dict(self) -> dict:
        return {
            "firmware": self.firmware,
            "board": self.board,
            "overall_ok": self.overall_ok,
            "pump_status": self.pump_status,
            "notes": list(self.notes),
            "results": [asdict(r) for r in self.results],
        }

    def format_text(self) -> str:
        lines = [
            f"=== Отчёт самотеста ({self.board} / {self.firmware}) ===",
        ]
        for r in self.results:
            tag = " [ХРУПКАЯ]" if r.fragile else ""
            if r.status == "SKIP":
                lines.append(f"  [{r.status}] {r.axis}{tag}: {r.message}")
            else:
                delta_str = f"{r.measured_delta:+.3f}" if r.measured_delta is not None else "?"
                ret_str = f"{r.return_error:.3f}" if r.return_error is not None else "?"
                lines.append(
                    f"  [{r.status}] {r.axis}{tag}: ход {r.commanded_delta:+.2f} {r.unit} "
                    f"@ {r.feed:.0f} {r.unit}/мин | факт {delta_str} | "
                    f"возврат err={ret_str} | {r.duration_s:.2f} с — {r.message}"
                )
        lines.append(f"  [ПОМПА] {self.pump_status}")
        for note in self.notes:
            lines.append(f"  ! {note}")
        verdict = "УСПЕШНО" if self.overall_ok else "ЕСТЬ ОШИБКИ"
        lines.append(f"Итог: {verdict}")
        return "\n".join(lines)


def _choose_direction_and_distance(axis, pos: float, requested_dist: float) -> tuple[float, float]:
    """Выбрать безопасный знак и дистанцию с учётом границ и хрупкости оси."""
    dist = abs(requested_dist)
    # Для вертикальной хрупкой оси Y всегда сначала двигаемся вверх (+1)!
    direction = 1.0 if (axis.fragile or axis.homing_dir < 0) else -1.0
    bounds = axis.safe_bounds()
    if bounds is not None:
        lo, hi = bounds
        room_pos = hi - pos
        room_neg = pos - lo
        if direction > 0 and room_pos < dist:
            if room_neg >= dist:
                direction = -1.0
            elif room_pos >= room_neg:
                dist = max(0.0, room_pos)
            else:
                direction = -1.0
                dist = max(0.0, room_neg)
        elif direction < 0 and room_neg < dist:
            if room_pos >= dist:
                direction = 1.0
            elif room_neg >= room_pos:
                dist = max(0.0, room_neg)
            else:
                direction = 1.0
                dist = max(0.0, room_pos)
    return direction, dist


def run_selftest(
    cnc: "GrblCore",
    *,
    axes: list[str] | None = None,
    include_fragile: bool = False,
    fragile_distance_cap: float = 3.0,
    fragile_feed_cap: float = 240.0,
    tolerance: float = 0.25,
    pause_s: float = 0.3,
    test_pump: bool = False,
    pump_pulse_s: float = 0.25,
    stop_event: threading.Event | None = None,
    on_progress: Callable[[str], None] | None = None,
) -> SelfTestReport:
    """Безопасно прогнать все оси туда-обратно и проверить отклик контроллера."""
    from grbl_core.machine_config import BOARD

    def log(msg: str) -> None:
        if on_progress is not None:
            on_progress(msg)

    selected = [a.upper() for a in (axes if axes is not None else list(cnc.axes.keys()))]
    # Обычные оси сначала, хрупкую вертикальную ось Y — последней!
    ordered = sorted(selected, key=lambda n: (1 if cnc.axis(n).fragile else 0, selected.index(n)))

    snap = cnc.get_snapshot()
    firmware = snap.get("firmware_info") or snap.get("firmware_kind") or "unknown"
    results: list[AxisTestResult] = []
    notes: list[str] = []

    if snap.get("state", "").startswith("Alarm"):
        notes.append("Контроллер в состоянии Alarm перед началом теста.")

    for name in ordered:
        axis = cnc.axis(name)
        if stop_event is not None and stop_event.is_set():
            results.append(
                AxisTestResult(name, "SKIP", axis.fragile, axis.unit, message="отменено пользователем")
            )
            continue

        if axis.fragile and not include_fragile:
            msg = (
                "пропущена (хрупкий вакуумный захват). "
                "Передайте include_fragile=True / --include-y для осторожного теста."
            )
            log(f"[SKIP] {name}: {msg}")
            results.append(AxisTestResult(name, "SKIP", True, axis.unit, message=msg))
            continue

        dist = axis.test_distance
        feed = axis.test_feed
        if axis.fragile:
            dist = min(dist, fragile_distance_cap)
            feed = min(feed, fragile_feed_cap)
        feed = axis.clamped_feed(feed)

        t0 = time.time()
        try:
            st0 = cnc.refresh_status()
            if st0.state.startswith("Alarm"):
                raise RuntimeError(f"контроллер в состоянии {st0.state}")
            if name in st0.pins:
                notes.append(f"{name}: активен пин концевика (Pn:{st0.pins}) перед стартом")

            start_pos = st0.mpos.get(name, 0.0)
            direction, safe_dist = _choose_direction_and_distance(axis, start_pos, dist)
            if safe_dist < 0.05:
                results.append(
                    AxisTestResult(
                        name,
                        "SKIP",
                        axis.fragile,
                        axis.unit,
                        start_pos=start_pos,
                        message="нет свободного хода внутри границ",
                    )
                )
                continue

            delta = direction * safe_dist
            log(f"[TEST] {name}: {'осторожный ' if axis.fragile else ''}ход {delta:+.2f} {axis.unit} @ {feed:.0f}...")
            move_timeout = max(5.0, safe_dist / max(feed, 1.0) * 60.0 + 4.0)

            cnc.command(f"$J=G91 {name}{delta:.4f} F{feed:.1f}", timeout=3.0)
            st1 = cnc.wait_idle(timeout=move_timeout)
            peak_pos = st1.mpos.get(name, start_pos)
            measured = peak_pos - start_pos

            if stop_event is not None and stop_event.is_set():
                cnc.release_all()
                results.append(
                    AxisTestResult(
                        name,
                        "FAIL",
                        axis.fragile,
                        axis.unit,
                        start_pos=start_pos,
                        peak_pos=peak_pos,
                        commanded_delta=delta,
                        measured_delta=measured,
                        feed=feed,
                        duration_s=time.time() - t0,
                        message="прервано пользователем после первого шага",
                    )
                )
                continue

            time.sleep(pause_s)
            cnc.command(f"$J=G91 {name}{-delta:.4f} F{feed:.1f}", timeout=3.0)
            st2 = cnc.wait_idle(timeout=move_timeout)
            end_pos = st2.mpos.get(name, peak_pos)
            ret_err = abs(end_pos - start_pos)
            move_err = abs(measured - delta)

            if move_err <= tolerance and ret_err <= tolerance:
                status = "PASS"
                msg = "ок"
            else:
                status = "FAIL"
                msg = f"расхождение (откл. хода {move_err:.3f}, возврата {ret_err:.3f} > {tolerance})"

            res = AxisTestResult(
                axis=name,
                status=status,
                fragile=axis.fragile,
                unit=axis.unit,
                start_pos=start_pos,
                peak_pos=peak_pos,
                end_pos=end_pos,
                commanded_delta=delta,
                measured_delta=measured,
                return_error=ret_err,
                feed=feed,
                duration_s=time.time() - t0,
                message=msg,
            )
            log(f"[{status}] {name}: {msg}")
            results.append(res)
        except Exception as exc:
            try:
                cnc.release_all()
            except Exception:
                pass
            res = AxisTestResult(
                axis=name,
                status="FAIL",
                fragile=axis.fragile,
                unit=axis.unit,
                commanded_delta=dist,
                feed=feed,
                duration_s=time.time() - t0,
                message=str(exc),
            )
            log(f"[FAIL] {name}: {exc}")
            results.append(res)
            if "ALARM" in str(exc).upper():
                notes.append(f"Тест остановлен на оси {name} из-за ALARM.")
                break

    pump_status = "SKIP"
    if test_pump and (stop_event is None or not stop_event.is_set()):
        try:
            log("[TEST] Помпа: короткий импульс ВКЛ/ВЫКЛ...")
            cnc.set_pump(True)
            time.sleep(pump_pulse_s)
            cnc.set_pump(False)
            pump_status = "PASS"
        except Exception as exc:
            pump_status = f"FAIL ({exc})"

    overall_ok = all(r.status in ("PASS", "SKIP") for r in results) and not pump_status.startswith("FAIL")
    return SelfTestReport(
        firmware=firmware,
        board=BOARD,
        overall_ok=overall_ok,
        results=results,
        pump_status=pump_status,
        notes=notes,
    )
