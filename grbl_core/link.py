"""Поток чтения serial, поток статуса и отправка строк (FluidNC и GRBL).

Realtime-байты (?, !, 0x85, ctrl-x) контроллер вырезает из потока сразу,
поэтому их можно писать, не дожидаясь `ok`.
"""

from __future__ import annotations

import queue
import re
import threading
import time
from dataclasses import dataclass

_STATUS_AXES = ("X", "Y", "Z", "A", "B", "C")
_WORD = re.compile(r"([A-Za-z])\s*([-+]?\d*\.?\d+)")
_PRB = re.compile(r"\[PRB:([^:\]]+):([01])\]", re.I)


@dataclass
class Reply:
    ok: bool
    text: str
    lines: tuple[str, ...] = ()


@dataclass
class Status:
    state: str
    mpos: dict[str, float]
    wpos: dict[str, float]
    feed: float
    spindle: float
    raw: str
    t: float
    pins: str = ""
    wco: dict[str, float] | None = None


def _numbers(text: str) -> list[float]:
    out = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        try:
            out.append(float(part))
        except ValueError:
            pass
    return out


def _map_axes(nums: list[float], names: list[str]) -> dict[str, float]:
    return {names[i]: nums[i] for i in range(min(len(nums), len(names)))}


def parse_status(line: str, axis_names: list[str]) -> Status | None:
    if not (line.startswith("<") and line.endswith(">")):
        return None
    parts = line[1:-1].split("|")
    if not parts or not parts[0]:
        return None
    mpos: dict[str, float] = {}
    wpos: dict[str, float] = {}
    wco: dict[str, float] = {}
    feed = 0.0
    spindle = 0.0
    pins = ""
    for part in parts[1:]:
        if ":" not in part:
            continue
        key, value = part.split(":", 1)
        if key == "Pn":
            pins = value.strip()
            continue
        nums = _numbers(value)
        if key == "MPos":
            mpos = _map_axes(nums, axis_names)
        elif key == "WPos":
            wpos = _map_axes(nums, axis_names)
        elif key == "WCO":
            wco = _map_axes(nums, axis_names)
        elif key == "FS" and nums:
            feed = nums[0]
            if len(nums) > 1:
                spindle = nums[1]
        elif key == "F" and nums:
            feed = nums[0]
    if mpos and not wpos:
        wpos = {name: mpos[name] - wco.get(name, 0.0) for name in mpos}
    if wpos and not mpos:
        mpos = {name: wpos[name] + wco.get(name, 0.0) for name in wpos}
    return Status(
        state=parts[0],
        mpos=mpos,
        wpos=wpos,
        feed=feed,
        spindle=spindle,
        raw=line,
        t=time.time(),
        pins=pins,
        wco=wco or None,
    )


def _parse_setting_value(text: str):
    try:
        return float(text) if "." in text else int(text)
    except ValueError:
        return text


def detect_firmware_kind(banner: str) -> str:
    low = banner.lower()
    if "fluidnc" in low:
        return "fluidnc"
    if "grbl" in low:
        return "grbl"
    return "unknown"


class SimSerial:
    """Минимальный симулятор FluidNC / GRBL для проверки ядра без платы."""

    def __init__(self, axes: list[str] | None = None, mode: str = "fluidnc"):
        self.axes = list(axes or ("X", "Y", "Z", "A"))
        self.mode = mode.lower()
        self.pos = {name: 0.0 for name in self.axes}
        self.wco = {name: 0.0 for name in self.axes}
        self.state = "Idle"
        self.relative_mode = True
        self.is_homed = False
        self.hard_limits = False
        self.soft_limits = False
        # Физические концевики в симуляторе: {"X": (min_pos, max_pos), ...}
        self.limits: dict[str, tuple[float, float]] = {}
        # Виртуальные контакты probe (для проверки G38.2 / G38.3)
        self.probe_limits: dict[str, tuple[float, float]] = {}
        self.homing_dirs: dict[str, int] = {name: (+1 if name in ("Y", "Z") else -1) for name in self.axes}
        self.forced_pins = ""
        self.settings = {
            0: 10,
            1: 25,
            2: 0,
            3: 0,
            4: 0,
            10: 1,
            20: 0,
            21: 0,
            22: 0,
            100: 320.0,
            101: 320.0,
            102: 320.0,
            103: 4.4444,
            110: 3000.0,
            111: 3000.0,
            112: 1500.0,
            113: 2000.0,
        }
        self.outputs: dict[int, bool] = {}
        self.lines: list[str] = []
        self.raw = bytearray()
        self.cancels = 0
        self._jog_until = 0.0
        self._buf = bytearray()
        self._rx: queue.Queue[bytes] = queue.Queue()
        self._lock = threading.RLock()
        self.closed = False
        self._emit(self._banner())

    def _banner(self) -> str:
        if self.mode == "fluidnc":
            return "Grbl 3.7 [FluidNC 3.7.17 (sim) '$' for help]"
        return "Grbl 1.2i ['$' for help]"

    def _active_pins(self) -> str:
        pins = set(self.forced_pins)
        eps = 1e-4
        for name, (lo, hi) in self.limits.items():
            pos = self.pos.get(name, 0.0)
            if pos <= lo + eps or pos >= hi - eps:
                pins.add(name)
        for name, (lo, hi) in self.probe_limits.items():
            pos = self.pos.get(name, 0.0)
            if pos <= lo + eps or pos >= hi - eps:
                pins.add("P")
        return "".join(sorted(pins))

    def write(self, data: bytes) -> None:
        with self._lock:
            if self.closed:
                raise OSError("serial closed")
            self.raw.extend(data)
            for byte in data:
                if byte == 0x85:
                    self.cancels += 1
                    if not self.state.startswith("Alarm"):
                        self.state = "Idle"
                elif byte == 0x21:  # !
                    if not self.state.startswith("Alarm"):
                        self.state = "Hold:0"
                elif byte == 0x7E:  # ~
                    if self.state.startswith("Hold"):
                        self.state = "Idle"
                elif byte == 0x3F:  # ?
                    self._emit(self._status_line())
                elif byte == 0x18:
                    self.state = "Idle"
                    self.is_homed = False
                    self._emit(self._banner())
                elif byte in (10, 13):
                    if self._buf:
                        self._handle(self._buf.decode("ascii", "ignore").strip())
                    self._buf.clear()
                elif byte >= 32:
                    self._buf.append(byte)

    def readline(self) -> bytes:
        try:
            return self._rx.get(timeout=0.1)
        except queue.Empty:
            return b""

    def close(self) -> None:
        with self._lock:
            self.closed = True
        self._rx.put(b"")

    def _emit(self, line: str) -> None:
        self._rx.put((line + "\n").encode("ascii", "ignore"))

    def _status_line(self) -> str:
        if self.state == "Jog" and self._jog_until and time.time() >= self._jog_until:
            self.state = "Idle"
            self._jog_until = 0.0
        pos = ",".join(f"{self.pos.get(name, 0.0):.3f}" for name in self.axes)
        wco = ",".join(f"{self.wco.get(name, 0.0):.3f}" for name in self.axes)
        pins = self._active_pins()
        pin_part = f"|Pn:{pins}" if pins else ""
        return f"<{self.state}|MPos:{pos}|FS:0,0|WCO:{wco}{pin_part}>"

    def _handle(self, line: str) -> None:
        self.lines.append(line)
        if not line:
            return
        upper = line.upper()
        if upper.startswith("$J"):
            if self.state.startswith("Alarm"):
                self._emit("error:9")
                return
            ok = self._move_words(line.split("=", 1)[1], is_jog=True)
            if ok:
                self.state = "Jog"
                self._jog_until = time.time() + self._estimate_jog_duration(line.split("=", 1)[1])
                self._emit("ok")
            return
        if upper == "$I":
            if self.mode == "fluidnc":
                self._emit("[VER:3.7 FluidNC v3.7.17-sim:]")
                self._emit("[OPT:PH,63,128]")
                self._emit("[MSG:Machine: PiBot V4.96 Pro (sim)]")
            else:
                self._emit("[VER:1.2i.sim:]")
            self._emit("ok")
            return
        if upper == "$CONFIG/DUMP":
            self._emit("board: PiBot V4.96 Pro")
            self._emit("name: sim-fluidnc")
            self._emit("ok")
            return
        if upper == "$#":
            vals = ",".join(f"{self.wco.get(name, 0.0):.3f}" for name in self.axes)
            self._emit(f"[G54:{vals}]")
            self._emit("ok")
            return
        if upper.startswith("$H"):
            self._handle_home(upper)
            return
        if upper.startswith("$$"):
            for key in sorted(self.settings):
                self._emit(f"${key}={self.settings[key]}")
            self._emit("ok")
            return
        if upper.startswith("$") and "=" in line:
            key_text, value_text = line[1:].split("=", 1)
            key_s = key_text.strip()
            if key_s.isdigit():
                num = int(key_s)
                val = _parse_setting_value(value_text.strip())
                self.settings[num] = val
                if num == 20:
                    self.soft_limits = bool(val)
                elif num == 21:
                    self.hard_limits = bool(val)
                self._emit("ok")
                return
            # FluidNC $/... или $Param=Value
            self._emit("ok")
            return
        if upper.startswith("$X"):
            self.state = "Idle"
            self._emit("ok")
            return
        if upper.startswith(("M64", "M62")):
            self._set_output(line, True)
            return
        if upper.startswith(("M65", "M63")):
            self._set_output(line, False)
            return
        if upper.startswith("G10"):
            self._handle_g10(line)
            return
        if "G90" in upper and not upper.startswith("$"):
            self.relative_mode = False
        if "G91" in upper and not upper.startswith("$"):
            self.relative_mode = True
        if "G38.2" in upper or "G38.3" in upper:
            self._handle_probe(line, error_if_miss="G38.2" in upper)
            return
        if upper.startswith(("G0", "G1", "G53")):
            if self.state.startswith("Alarm"):
                self._emit("error:9")
                return
            if self._move_words(line, is_jog=False):
                self._emit("ok")
            return
        self._emit("ok")

    def _handle_home(self, upper: str) -> None:
        if upper in ("$H", "$HOME"):
            targets = list(self.axes)
        else:
            suffix = upper[2:].lstrip("=")
            targets = [ch for ch in suffix if ch in self.pos] or list(self.axes)
        for name in targets:
            if name in self.limits:
                lo, hi = self.limits[name]
                direction = self.homing_dirs.get(name, -1)
                self.pos[name] = hi if direction > 0 else lo
            else:
                self.pos[name] = 0.0
        self.is_homed = True
        self.state = "Idle"
        self._emit("ok")

    def _handle_g10(self, line: str) -> None:
        for axis, value in _WORD.findall(line):
            axis = axis.upper()
            if axis in self.pos:
                self.wco[axis] = self.pos[axis] - float(value)
        self._emit("ok")

    def _handle_probe(self, line: str, error_if_miss: bool) -> None:
        if self.state.startswith("Alarm"):
            self._emit("error:9")
            return
        upper = line.upper()
        use_rel = ("G91" in upper) or (not ("G90" in upper) and self.relative_mode)
        words = {a.upper(): float(v) for a, v in _WORD.findall(line) if a.upper() in self.pos}
        triggered = False
        for axis, val in words.items():
            target = (self.pos[axis] + val) if use_rel else (val + self.wco[axis])
            bounds = self.probe_limits.get(axis) or self.limits.get(axis)
            if bounds is not None:
                lo, hi = bounds
                if target <= lo:
                    target = lo
                    triggered = True
                elif target >= hi:
                    target = hi
                    triggered = True
            self.pos[axis] = target
        coords = ",".join(f"{self.pos.get(a, 0.0):.3f}" for a in self.axes)
        self._emit(f"[PRB:{coords}:{1 if triggered else 0}]")
        if error_if_miss and not triggered:
            self._emit("ALARM:5")
            self.state = "Alarm"
        else:
            self._emit("ok")

    def _set_output(self, line: str, on: bool) -> None:
        match = re.search(r"P\s*(\d+)", line, re.I)
        index = int(match.group(1)) if match else 0
        self.outputs[index] = on
        self._emit("ok")

    def _estimate_jog_duration(self, body: str) -> float:
        feed = 1200.0
        sq = 0.0
        for axis, value in _WORD.findall(body):
            key = axis.upper()
            val = float(value)
            if key == "F" and val > 0:
                feed = val
            elif key in self.pos:
                sq += val * val
        dist = sq ** 0.5
        if dist <= 0 or feed <= 0:
            return 0.05
        return max(0.05, min(dist / feed * 60.0, 0.45))

    def _move_words(self, body: str, is_jog: bool) -> bool:
        upper = body.upper()
        use_rel = ("G91" in upper) or (not ("G90" in upper) and self.relative_mode)
        use_mpos = "G53" in upper
        updates: dict[str, float] = {}
        for axis, value in _WORD.findall(body):
            axis = axis.upper()
            if axis not in self.pos:
                continue
            val = float(value)
            if use_rel:
                updates[axis] = self.pos[axis] + val
            else:
                updates[axis] = val if use_mpos else (val + self.wco[axis])

        for axis, target in updates.items():
            bounds = self.limits.get(axis)
            if self.soft_limits and self.is_homed and bounds is not None:
                lo, hi = bounds
                if target < lo - 1e-4 or target > hi + 1e-4:
                    self._emit("error:15")
                    return False
            if bounds is not None:
                lo, hi = bounds
                if target <= lo - 1e-4 or target >= hi + 1e-4:
                    self.pos[axis] = max(lo, min(hi, target))
                    if self.hard_limits:
                        self.state = "Alarm"
                        self._emit("ALARM:1")
                        return False
                    continue
            self.pos[axis] = target
        return True


class GrblLink:
    def __init__(self, ser, axis_names: list[str]):
        self._ser = ser
        self.axis_names = list(axis_names)
        self.settings: dict[int, object] = {}
        self.status: Status | None = None
        self.alarm: str | None = None
        self.firmware_kind: str = "unknown"
        self.firmware_info: str = ""
        self.last_probe: dict[str, float] | None = None
        self.last_probe_ok: bool = False
        self.on_status = None
        self.on_alarm = None
        self.on_info = None
        self.poll_interval = 0.1
        self.polling = True
        self._status_lock = threading.Lock()
        self._line_lock = threading.Lock()
        self._io_lock = threading.Lock()
        self._capture_lock = threading.Lock()
        self._capture_lines: list[str] | None = None
        self._acks: queue.Queue[Reply] = queue.Queue()
        self._cb: queue.Queue = queue.Queue(maxsize=64)
        self._stop = threading.Event()
        self._reader: threading.Thread | None = None
        self._poller: threading.Thread | None = None
        self._callbacks: threading.Thread | None = None

    def start(self) -> None:
        self._reader = threading.Thread(target=self._read_loop, name="grbl-reader", daemon=True)
        self._poller = threading.Thread(target=self._poll_loop, name="grbl-status", daemon=True)
        self._callbacks = threading.Thread(target=self._callback_loop, name="grbl-callbacks", daemon=True)
        self._reader.start()
        self._poller.start()
        self._callbacks.start()

    def close(self) -> None:
        self._stop.set()
        try:
            self._ser.close()
        except Exception:
            pass
        for thread in (self._reader, self._poller, self._callbacks):
            if thread is not None and thread is not threading.current_thread():
                thread.join(timeout=1.0)

    def write_raw(self, data: bytes) -> None:
        with self._io_lock:
            self._ser.write(data)

    def jog_cancel(self) -> None:
        self.write_raw(b"\x85")

    def feed_hold(self) -> None:
        self.write_raw(b"!")

    def cycle_start(self) -> None:
        self.write_raw(b"~")

    def soft_reset(self) -> None:
        self.write_raw(b"\x18")

    def status_query(self) -> None:
        self.write_raw(b"?")

    def command(self, line: str, timeout: float = 2.0, epoch_fn=None, epoch=None) -> Reply:
        line = line.strip()
        if not line:
            return Reply(True, "")
        with self._line_lock:
            self._discard_acks()
            with self._capture_lock:
                self._capture_lines = []
            try:
                with self._io_lock:
                    self._ser.write((line + "\n").encode("ascii", "ignore"))
                reply = self._wait_ack(timeout, epoch_fn, epoch)
            finally:
                with self._capture_lock:
                    captured = tuple(self._capture_lines or ())
                    self._capture_lines = None
            return Reply(reply.ok, reply.text, captured)

    def get_status(self) -> Status | None:
        with self._status_lock:
            return self.status

    def _discard_acks(self) -> None:
        while True:
            try:
                self._acks.get_nowait()
            except queue.Empty:
                return

    def _wait_ack(self, timeout: float, epoch_fn=None, epoch=None) -> Reply:
        deadline = time.time() + timeout
        poll = 0.01
        while time.time() < deadline:
            alarm = self.alarm
            if alarm:
                self.alarm = None
                return Reply(False, alarm)
            try:
                return self._acks.get(timeout=poll)
            except queue.Empty:
                continue
        return Reply(False, "timeout")

    def _read_loop(self) -> None:
        pending = ""
        while not self._stop.is_set():
            try:
                raw = self._ser.readline()
            except Exception:
                if self._stop.is_set():
                    return
                time.sleep(0.05)
                continue
            if not raw:
                continue
            if isinstance(raw, bytes):
                piece = raw.decode("ascii", "ignore")
            else:
                piece = str(raw)
            pending += piece
            while "\n" in pending:
                chunk, pending = pending.split("\n", 1)
                line = chunk.strip()
                if line:
                    try:
                        self._dispatch(line)
                    except Exception:
                        continue

    def _dispatch(self, line: str) -> None:
        if line == "ok" or line.startswith("ok"):
            self._acks.put(Reply(True, line))
            return
        if line.startswith("error"):
            self._acks.put(Reply(False, line))
            return
        if line.startswith("ALARM"):
            self.alarm = line
            self._post("alarm", line)
            return
        if line.startswith("<"):
            status = parse_status(line, self.axis_names)
            if status is not None:
                with self._status_lock:
                    self.status = status
                self._post("status", status)
            return
        prb = _PRB.match(line)
        if prb:
            nums = _numbers(prb.group(1))
            self.last_probe = _map_axes(nums, self.axis_names)
            self.last_probe_ok = prb.group(2) == "1"
        if line.startswith("$") and "=" in line:
            key_text, value_text = line[1:].split("=", 1)
            key_text = key_text.strip()
            if key_text.isdigit():
                self.settings[int(key_text)] = _parse_setting_value(value_text.strip())
                return
        if "fluidnc" in line.lower() or line.startswith("Grbl"):
            detected = detect_firmware_kind(line)
            if detected != "unknown":
                self.firmware_kind = detected
                if not self.firmware_info or line.startswith("[VER:") or line.startswith("Grbl"):
                    self.firmware_info = line
        with self._capture_lock:
            if self._capture_lines is not None:
                self._capture_lines.append(line)
        if line.startswith("[") or line.startswith("Grbl") or "fluidnc" in line.lower():
            self._post("info", line)

    def _post(self, kind: str, payload) -> None:
        try:
            self._cb.put_nowait((kind, payload))
        except queue.Full:
            if kind != "status":
                try:
                    self._cb.get_nowait()
                    self._cb.put_nowait((kind, payload))
                except queue.Empty:
                    pass

    def _callback_loop(self) -> None:
        while not self._stop.is_set():
            try:
                kind, payload = self._cb.get(timeout=0.1)
            except queue.Empty:
                continue
            callback = {"status": self.on_status, "alarm": self.on_alarm, "info": self.on_info}.get(kind)
            if callback is None:
                continue
            try:
                callback(payload)
            except Exception:
                continue

    def _poll_loop(self) -> None:
        while not self._stop.wait(self.poll_interval):
            if not self.polling:
                continue
            try:
                self.status_query()
            except Exception:
                if self._stop.is_set():
                    return
                time.sleep(0.05)
