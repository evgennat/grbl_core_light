"""Определение положения, поиск и сохранение пределов осей.

Парадигма безопасности:
- Если на станке есть концевики или StallGuard (FluidNC) — `home_all()` / `$H`
  находит реальный машинный ноль.
- `discover_axis_limits()` умеет находить границы [min_pos, max_travel] по
  концевикам (Pn: / ALARM) или через probe (G38.3).
- Если датчиков нет — оператор или модуль компьютерного зрения может
  зафиксировать границы через `teach_limit(axis, "min"|"max")`.
- Для хрупкой вертикальной оси Y автоматический слепой поиск границ
  запрещён без явного `allow_fragile=True` и всегда идёт на пониженной скорости.
- Найденные пределы сохраняются в JSON (`machine_limits.json`). После
  перезагрузки без датчиков пределы остаются известными, но `position_known`
  честно остаётся `False`, пока не выполнен homing или `set_zero()`.
"""

from __future__ import annotations

import json
import threading
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from grbl_core.core import GrblCore


@dataclass
class AxisLimitRecord:
    axis: str
    min_pos: float
    max_travel: float
    source: str = "manual"
    updated_at: str = ""

    @property
    def span(self) -> float:
        return self.max_travel - self.min_pos


@dataclass
class LimitDiscoveryResult:
    axis: str
    min_pos: float | None
    max_travel: float | None
    min_triggered: bool
    max_triggered: bool
    method: str
    message: str

    @property
    def complete(self) -> bool:
        return self.min_pos is not None and self.max_travel is not None and self.max_travel > self.min_pos


def _now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat(timespec="seconds")


class LimitsStore:
    """Чтение и запись калиброванных границ осей в JSON."""

    def __init__(self, path: str | Path):
        self.path = Path(path)

    def save(self, records: dict[str, AxisLimitRecord], *, board: str = "", firmware: str = "") -> Path:
        payload = {
            "version": 1,
            "board": board,
            "firmware": firmware,
            "updated_at": _now_iso(),
            "axes": {name: asdict(rec) for name, rec in sorted(records.items())},
        }
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self.path.write_text(json.dumps(payload, ensure_ascii=False, indent=2), encoding="utf-8")
        return self.path

    def load(self) -> dict[str, AxisLimitRecord]:
        if not self.path.exists():
            return {}
        data = json.loads(self.path.read_text(encoding="utf-8"))
        out: dict[str, AxisLimitRecord] = {}
        for name, row in data.get("axes", {}).items():
            key = name.upper()
            out[key] = AxisLimitRecord(
                axis=key,
                min_pos=float(row["min_pos"]),
                max_travel=float(row["max_travel"]),
                source=str(row.get("source", "file")),
                updated_at=str(row.get("updated_at", "")),
            )
        return out


def _seek_bound_by_switches(
    cnc: "GrblCore",
    axis_name: str,
    direction: int,
    *,
    search_step: float,
    max_distance: float,
    feed: float,
    pulloff: float,
    stop_event: threading.Event | None,
) -> tuple[float | None, bool, str]:
    """Осторожный пошаговый поиск концевика в направлении direction (-1 или +1)."""
    axis = cnc.axis(axis_name)
    start_status = cnc.refresh_status()
    start_pos = start_status.mpos.get(axis_name, 0.0)
    traveled = 0.0
    sign = 1.0 if direction > 0 else -1.0

    # Если уже стоим на концевике — отходим до отпускания (или pulloff)
    if axis_name in start_status.pins:
        try:
            cnc.command(f"$J=G91 {axis_name}{-sign * pulloff:.4f} F{feed:.1f}", timeout=5.0)
            st_after = cnc.wait_idle(timeout=10.0)
            if axis_name in st_after.pins:
                # Тот же самый единственный концевик ещё активен — нельзя путать его с противоположным краем!
                return None, False, f"пин {axis_name} всё ещё активен после отхода (увеличьте pulloff или проверьте второй концевик)"
        except Exception:
            pass

    hit_pos: float | None = None
    triggered = False
    note = f"достигнут предел поиска {max_distance:.2f} {axis.unit} без срабатывания концевика"

    while traveled < max_distance - 1e-6:
        if stop_event is not None and stop_event.is_set():
            cnc.release_all()
            return None, False, "поиск остановлен пользователем"
        chunk = min(search_step, max_distance - traveled)
        try:
            cnc.command(f"$J=G91 {axis_name}{sign * chunk:.4f} F{feed:.1f}", timeout=5.0)
            status = cnc.wait_idle(timeout=max(5.0, chunk / max(feed, 1.0) * 60.0 + 3.0))
        except Exception as exc:
            msg = str(exc)
            if "ALARM:1" in msg or "ALARM:2" in msg or "Alarm" in msg:
                # Авария по концевику — снимаем позицию, разблокируем и отходим
                st = cnc.get_status()
                hit_pos = st.mpos.get(axis_name, start_pos + sign * traveled) if st else start_pos + sign * traveled
                triggered = True
                note = f"сработал концевик ({msg})"
                try:
                    cnc.unlock()
                except Exception:
                    pass
                break
            return None, False, f"ошибка при поиске: {msg}"

        traveled += chunk
        cur_pos = status.mpos.get(axis_name, start_pos + sign * traveled)
        if axis_name in status.pins:
            hit_pos = cur_pos
            triggered = True
            note = f"сработал пин концевика Pn:{status.pins}"
            break

    if triggered and hit_pos is not None and pulloff > 0:
        try:
            cnc.command(f"$J=G91 {axis_name}{-sign * pulloff:.4f} F{feed:.1f}", timeout=5.0)
            cnc.wait_idle(timeout=10.0)
        except Exception:
            pass
    return hit_pos, triggered, note


def _seek_bound_by_probe(
    cnc: "GrblCore",
    axis_name: str,
    direction: int,
    *,
    max_distance: float,
    feed: float,
    pulloff: float,
    stop_event: threading.Event | None,
) -> tuple[float | None, bool, str]:
    """Поиск границы через G38.3 (без ошибки, если контакт не достигнут)."""
    if stop_event is not None and stop_event.is_set():
        return None, False, "поиск остановлен пользователем"
    axis = cnc.axis(axis_name)
    sign = 1.0 if direction > 0 else -1.0
    target_rel = sign * max_distance
    timeout = max(10.0, max_distance / max(feed, 1.0) * 60.0 + 5.0)
    cnc.command(f"G91 G38.3 {axis_name}{target_rel:.4f} F{feed:.1f}", timeout=timeout)
    status = cnc.wait_idle(timeout=timeout)
    probe_pos, probe_ok = cnc.get_last_probe()
    if probe_ok and probe_pos is not None and axis_name in probe_pos:
        hit_pos = probe_pos[axis_name]
        if pulloff > 0:
            cnc.command(f"$J=G91 {axis_name}{-sign * pulloff:.4f} F{feed:.1f}", timeout=5.0)
            cnc.wait_idle(timeout=10.0)
        return hit_pos, True, "сработал probe (G38.3)"
    cur_pos = status.mpos.get(axis_name, 0.0)
    return cur_pos, False, f"probe не сработал в пределах {max_distance:.2f} {axis.unit}"


def discover_axis_limits(
    cnc: "GrblCore",
    axis_name: str,
    *,
    method: str = "switches",
    search_step: float = 2.0,
    max_distance: float | None = None,
    feed: float | None = None,
    pulloff: float | None = None,
    allow_fragile: bool = False,
    stop_event: threading.Event | None = None,
    save: bool = True,
) -> LimitDiscoveryResult:
    """Найти границы [min_pos, max_travel] для одной оси."""
    name = axis_name.upper()
    axis = cnc.axis(name)
    if axis.fragile and not allow_fragile:
        raise ValueError(
            f"Ось {name} помечена как ХРУПКАЯ (вакуумный захват). "
            "Автопоиск границ требует явного allow_fragile=True "
            "или ручной фиксации через teach_limit()."
        )

    eff_feed = feed if feed is not None else (axis.test_feed if axis.fragile else axis.homing_feed)
    eff_feed = axis.clamped_feed(eff_feed)
    eff_step = min(search_step, 1.0) if axis.fragile else max(0.2, search_step)
    eff_pulloff = axis.pulloff_mm if pulloff is None else max(0.0, pulloff)
    if max_distance is None:
        eff_max = 30.0 if axis.fragile else 300.0
    else:
        eff_max = min(float(max_distance), 40.0) if axis.fragile else float(max_distance)

    if method not in ("switches", "probe"):
        raise ValueError(f"неизвестный метод поиска пределов: {method!r} (ожидалось 'switches' или 'probe')")

    seeker = _seek_bound_by_switches if method == "switches" else _seek_bound_by_probe
    kwargs = dict(max_distance=eff_max, feed=eff_feed, pulloff=eff_pulloff, stop_event=stop_event)
    if method == "switches":
        kwargs["search_step"] = eff_step

    start_pos = cnc.refresh_status().mpos.get(name, 0.0)

    # Для хрупкой вертикальной оси сначала проверяем безопасное направление (+1, вверх)!
    order = (+1, -1) if axis.fragile else (-1, +1)
    results: dict[int, tuple[float | None, bool, str]] = {}
    for direction in order:
        pos, trig, note = seeker(cnc, name, direction, **kwargs)
        results[direction] = (pos, trig, note)
        if stop_event is not None and stop_event.is_set():
            break

    min_pos, min_trig, min_note = results.get(-1, (None, False, "не выполнялся"))
    max_pos, max_trig, max_note = results.get(+1, (None, False, "не выполнялся"))

    # По возможности возвращаем ось в безопасное исходное положение
    try:
        if stop_event is None or not stop_event.is_set():
            cur = cnc.refresh_status().mpos.get(name, start_pos)
            back = start_pos - cur
            if abs(back) > 1e-3:
                cnc.command(f"$J=G91 {name}{back:.4f} F{eff_feed:.1f}", timeout=10.0)
                cnc.wait_idle(timeout=max(10.0, abs(back) / max(eff_feed, 1.0) * 60.0 + 3.0))
    except Exception:
        pass

    msg = f"MIN: {min_note}; MAX: {max_note}"
    if min_pos is not None and max_pos is not None and max_pos > min_pos and min_trig and max_trig:
        cnc.set_axis_limits(name, min_pos, max_pos, source=method, save=save)
        return LimitDiscoveryResult(name, min_pos, max_pos, min_trig, max_trig, method, msg)
    if min_pos is not None and max_pos is not None and max_pos > min_pos and (min_trig or max_trig):
        # Частичное срабатывание: сообщаем, но не перезаписываем без подтверждения, если не оба
        return LimitDiscoveryResult(name, min_pos, max_pos, min_trig, max_trig, method, f"частично — {msg}")
    return LimitDiscoveryResult(name, min_pos, max_pos, min_trig, max_trig, method, f"не найдено — {msg}")
