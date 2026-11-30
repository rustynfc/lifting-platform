"""Host side of the Lifting Platform.

Typical use in your own scripts::

    import lifting_platform

    with lifting_platform.connect() as lift:  # port is detected automatically
        lift.home()                           # homing (blocks until done)
        lift.move_to(12.5)                    # mm, blocks until the target is reached
        print(lift.status())

All methods are thread-safe. Events (Homed, MoveDone, Stopped) can additionally be
subscribed to via ``add_listener``.
"""
from __future__ import annotations

import enum
import itertools
import threading
import time
from collections import deque
from collections.abc import Callable, Iterable
from dataclasses import dataclass
from typing import Any, TypeVar

import serial
from serial.tools import list_ports

from ._proto import pb
from .framing import FrameReader, encode_frame

__all__ = [
    "PROTOCOL_VERSION",
    "State",
    "ErrorCode",
    "Info",
    "Status",
    "Homed",
    "MoveDone",
    "Stopped",
    "LiftError",
    "LiftTimeout",
    "DeviceError",
    "Lift",
    "find_ports",
    "connect",
]

PROTOCOL_VERSION = 1

# USB ID of the built-in USB Serial/JTAG of the ESP32-C3/-S3/-C6
ESPRESSIF_VID = 0x303A
USB_SERIAL_JTAG_PID = 0x1001

# take the enums straight from the .proto file (single source of truth)
State = enum.IntEnum("State", {v.name: v.number for v in pb.State.DESCRIPTOR.values})
ErrorCode = enum.IntEnum("ErrorCode", {v.name: v.number for v in pb.ErrorCode.DESCRIPTOR.values})


# ------------------------------------------------------------------------- data types
@dataclass(frozen=True)
class Info:
    protocol_version: int
    firmware: str
    max_position_mm: float
    steps_per_mm: float


@dataclass(frozen=True)
class Status:
    state: State
    position_mm: float
    target_mm: float
    hold: bool
    speed_steps_per_s: int

    @property
    def homed(self) -> bool:
        return self.state in (State.IDLE, State.MOVING)

    @property
    def busy(self) -> bool:
        return self.state in (State.HOMING, State.MOVING)


@dataclass(frozen=True)
class Homed:
    pass


@dataclass(frozen=True)
class MoveDone:
    position_mm: float


@dataclass(frozen=True)
class Stopped:
    position_mm: float
    homed: bool


Event = Homed | MoveDone | Stopped
E = TypeVar("E")


# ------------------------------------------------------------------------- errors
class LiftError(Exception):
    """Base class of all errors raised by this package."""


class LiftTimeout(LiftError, TimeoutError):
    """No response or event within the timeout."""


class DeviceError(LiftError):
    """The device rejected the command."""

    def __init__(self, code: ErrorCode, request: str) -> None:
        self.code = code
        super().__init__(f"{request}: {code.name}")


# ------------------------------------------------------------------------- helpers
def find_ports() -> list[str]:
    """Returns the ports of all connected ESP32-C3 devices (USB Serial/JTAG)."""
    return [
        p.device
        for p in list_ports.comports()
        if p.vid == ESPRESSIF_VID and p.pid == USB_SERIAL_JTAG_PID
    ]


def connect(port: str | None = None, **kwargs: Any) -> Lift:
    """Connects to the Lifting Platform. Without ``port`` the device is detected automatically."""
    return Lift(port, **kwargs)


def _mm(um: int) -> float:
    return um / 1000.0


def _um(mm: float) -> int:
    return int(round(mm * 1000.0))


def _status(msg: Any) -> Status:
    return Status(
        state=State(msg.state),
        position_mm=_mm(msg.position_um),
        target_mm=_mm(msg.target_um),
        hold=msg.hold,
        speed_steps_per_s=msg.speed_steps_per_s,
    )


def _event(msg: Any) -> Event | None:
    kind = msg.WhichOneof("kind")
    if kind == "homed":
        return Homed()
    if kind == "move_done":
        return MoveDone(_mm(msg.move_done.position_um))
    if kind == "stopped":
        return Stopped(_mm(msg.stopped.position_um), msg.stopped.homed)
    return None


class _Pending:
    __slots__ = ("done", "response")

    def __init__(self) -> None:
        self.done = threading.Event()
        self.response: Any = None


# ------------------------------------------------------------------------- Client
class Lift:
    """Connection to the Lifting Platform.

    :param port: serial port (``COM5``, ``/dev/ttyACM0``); ``None`` = detect automatically
    :param timeout: time to wait for a response in s (per attempt)
    :param retries: retries when no response arrives (all commands are safe to repeat)
    :param check_version: check the protocol version when connecting
    """

    def __init__(
        self,
        port: str | None = None,
        *,
        timeout: float = 0.5,
        retries: int = 3,
        check_version: bool = True,
    ) -> None:
        if port is None:
            ports = find_ports()
            if not ports:
                raise LiftError("no Lifting Platform found (USB ID 303A:1001)")
            if len(ports) > 1:
                raise LiftError(f"several devices found, please specify a port: {', '.join(ports)}")
            port = ports[0]
        self.port = port
        self.timeout = timeout
        self.retries = retries

        self._ser = serial.Serial()
        self._ser.port = port
        self._ser.baudrate = 115200          # irrelevant for USB Serial/JTAG
        self._ser.timeout = 0.05
        self._ser.dtr = False                # do not assert DTR/RTS: that would reset the ESP32-C3
        self._ser.rts = False
        self._ser.open()
        self._ser.reset_input_buffer()

        self._seq = itertools.count(1)
        self._write_lock = threading.Lock()
        self._pending: dict[int, _Pending] = {}
        self._pending_lock = threading.Lock()
        self._events: deque[tuple[int, Event]] = deque(maxlen=1000)   # (running index, event)
        self._event_count = 0
        self._events_cv = threading.Condition()
        self._listeners: list[Callable[[Event], None]] = []
        self._closed = threading.Event()
        self._reader = FrameReader()
        self._thread = threading.Thread(target=self._read_loop, name=f"lifting_platform[{port}]", daemon=True)
        self._thread.start()

        self._info: Info | None = None
        if check_version:
            info = self.info()
            if info.protocol_version != PROTOCOL_VERSION:
                self.close()
                raise LiftError(
                    f"firmware protocol version {info.protocol_version} does not match "
                    f"(expected {PROTOCOL_VERSION})"
                )

    # ------------------------------------------------------------ connection
    def close(self) -> None:
        """Close the connection (the motor stays where it is)."""
        self._closed.set()
        try:
            self._ser.close()
        finally:
            self._thread.join(timeout=1.0)
            with self._events_cv:
                self._events_cv.notify_all()

    def __enter__(self) -> Lift:
        return self

    def __exit__(self, *exc: object) -> None:
        self.close()

    @property
    def is_open(self) -> bool:
        return not self._closed.is_set()

    # ------------------------------------------------------------ queries
    def info(self) -> Info:
        """Firmware, protocol and mechanical data."""
        resp = self._call("GetInfo", lambda r: r.get_info.SetInParent())
        i = resp.info
        self._info = Info(
            protocol_version=i.protocol_version,
            firmware=f"{i.fw_major}.{i.fw_minor}.{i.fw_patch}",
            max_position_mm=_mm(i.max_position_um),
            steps_per_mm=i.steps_per_m / 1000.0,
        )
        return self._info

    def status(self) -> Status:
        """Current state and position."""
        return _status(self._call("GetStatus", lambda r: r.get_status.SetInParent()).status)

    # ------------------------------------------------------------ motion
    def home(self, wait: bool = True, timeout: float = 30.0) -> Status:
        """Home against the mechanical hard stop. Afterwards the position is 0 mm."""
        mark = self._event_mark()
        st = _status(self._call("Home", lambda r: r.home.SetInParent()).status)
        if wait:
            ev = self._wait_event(mark, (Homed, Stopped), timeout)
            if isinstance(ev, Stopped):
                raise LiftError("homing was aborted")
            st = self.status()
        return st

    def ensure_homed(self, timeout: float = 30.0) -> None:
        """Home only if the device is not homed yet."""
        if not self.status().homed:
            self.home(timeout=timeout)

    def move_to(self, position_mm: float, wait: bool = True, timeout: float | None = None) -> float:
        """Moves to the absolute ``position_mm`` (0 = bottom). Returns the position reached.

        With ``wait=False`` the call returns immediately; a MoveDone event signals the end.
        """
        start = self.status().position_mm if (wait and timeout is None) else 0.0
        mark = self._event_mark()
        um = _um(position_mm)
        st = _status(self._call(f"MoveTo({position_mm} mm)", lambda r: setattr(r.move_to, "position_um", um)).status)
        if not wait:
            return st.position_mm
        if timeout is None:
            timeout = self._travel_time(abs(position_mm - start), st.speed_steps_per_s) * 1.5 + 2.0
        ev = self._wait_event(mark, (MoveDone, Stopped), timeout)
        if isinstance(ev, Stopped):
            raise LiftError(f"move stopped at {ev.position_mm:.3f} mm")
        return ev.position_mm

    def move_by(self, delta_mm: float, wait: bool = True, timeout: float | None = None) -> float:
        """Relative move (sent as an absolute target position)."""
        return self.move_to(self.status().target_mm + delta_mm, wait=wait, timeout=timeout)

    def stop(self) -> Status:
        """Stop a move or homing run immediately."""
        return _status(self._call("Stop", lambda r: r.stop.SetInParent()).status)

    def set_speed(self, steps_per_s: int) -> Status:
        """Speed in half-steps/s (100 ... 1000; ~54 half-steps = 1 mm)."""
        return _status(
            self._call(f"SetSpeed({steps_per_s})", lambda r: setattr(r.set_speed, "steps_per_s", int(steps_per_s))).status
        )

    def set_hold(self, enabled: bool) -> Status:
        """Keep the coils energised after a move (default: off - less noise and heat)."""
        return _status(self._call(f"SetHold({enabled})", lambda r: setattr(r.set_hold, "enabled", bool(enabled))).status)

    def wait_idle(self, timeout: float = 30.0, poll: float = 0.05) -> Status:
        """Waits until the device is no longer moving."""
        end = time.monotonic() + timeout
        while True:
            st = self.status()
            if not st.busy:
                return st
            if time.monotonic() > end:
                raise LiftTimeout("device is still moving")
            time.sleep(poll)

    # ------------------------------------------------------------ measurement helpers
    def scan(
        self,
        positions_mm: Iterable[float],
        measure: Callable[[float], E],
        settle: float = 0.2,
    ) -> list[tuple[float, E]]:
        """Moves to each position in turn and calls ``measure(position_mm)`` there.

        :param settle: time to wait after arriving before measuring (s)
        :return: list of (position reached, measurement result)
        """
        results: list[tuple[float, E]] = []
        for p in positions_mm:
            reached = self.move_to(p)
            if settle > 0:
                time.sleep(settle)
            results.append((reached, measure(reached)))
        return results

    # ------------------------------------------------------------ events
    def add_listener(self, callback: Callable[[Event], None]) -> Callable[[], None]:
        """Calls ``callback(event)`` for every event (from the reader thread!).
        Returns a function that unsubscribes the callback."""
        self._listeners.append(callback)
        return lambda: self._listeners.remove(callback)

    def wait_event(self, types: tuple[type, ...] = (Homed, MoveDone, Stopped), timeout: float = 30.0) -> Event:
        """Waits for the next event of the given types."""
        return self._wait_event(self._event_mark(), types, timeout)

    # ------------------------------------------------------------ internals
    def _travel_time(self, distance_mm: float, speed: int) -> float:
        spm = self._info.steps_per_mm if self._info else 54.06
        return distance_mm * spm / max(speed, 1)

    def _event_mark(self) -> int:
        with self._events_cv:
            return self._event_count

    def _wait_event(self, mark: int, types: tuple[type, ...], timeout: float) -> Any:
        end = time.monotonic() + timeout
        with self._events_cv:
            while True:
                for idx, ev in self._events:
                    if idx >= mark and isinstance(ev, types):
                        return ev
                mark = self._event_count
                remaining = end - time.monotonic()
                if remaining <= 0:
                    raise LiftTimeout(f"no {', '.join(t.__name__ for t in types)} event after {timeout:.1f} s")
                if self._closed.is_set():
                    raise LiftError("connection closed")
                self._events_cv.wait(remaining)

    def _call(self, name: str, build: Callable[[Any], None]) -> Any:
        if self._closed.is_set():
            raise LiftError("connection closed")
        seq = next(self._seq) & 0xFFFFFFFF
        req = pb.Request(seq=seq)
        build(req)
        frame = encode_frame(req.SerializeToString())
        slot = _Pending()
        with self._pending_lock:
            self._pending[seq] = slot
        try:
            for _ in range(self.retries + 1):
                with self._write_lock:
                    self._ser.write(frame)
                    self._ser.flush()
                if slot.done.wait(self.timeout):
                    resp = slot.response
                    if resp.error != pb.OK:
                        raise DeviceError(ErrorCode(resp.error), name)
                    return resp
                if self._closed.is_set():
                    raise LiftError("connection closed")
            raise LiftTimeout(f"{name}: no response from {self.port}")
        finally:
            with self._pending_lock:
                self._pending.pop(seq, None)

    def _read_loop(self) -> None:
        while not self._closed.is_set():
            try:
                data = self._ser.read(self._ser.in_waiting or 1)
            except (serial.SerialException, OSError, TypeError):
                break
            if not data:
                continue
            for payload in self._reader.feed(data):
                msg = pb.DeviceMessage()
                try:
                    msg.ParseFromString(payload)
                except Exception:  # noqa: BLE001 - drop a corrupted message
                    continue
                kind = msg.WhichOneof("msg")
                if kind == "response":
                    with self._pending_lock:
                        slot = self._pending.get(msg.response.seq)
                    if slot is not None and not slot.done.is_set():
                        slot.response = msg.response
                        slot.done.set()
                elif kind == "event":
                    ev = _event(msg.event)
                    if ev is None:
                        continue
                    with self._events_cv:
                        self._events.append((self._event_count, ev))
                        self._event_count += 1
                        self._events_cv.notify_all()
                    for cb in list(self._listeners):
                        try:
                            cb(ev)
                        except Exception:  # noqa: BLE001 - do not propagate callback errors
                            pass
        self._closed.set()
        with self._events_cv:
            self._events_cv.notify_all()
