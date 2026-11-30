"""lifting_platform - host control for the Lifting Platform (ESP32-C3, protobuf over USB).

Public API::

    connect(port=None, **kw) -> Lift     open a connection (port is detected automatically)
    find_ports() -> list[str]            connected devices

    Lift.info() / status()               queries
    Lift.home() / ensure_homed()         homing
    Lift.move_to(mm) / move_by(mm)       moves (blocking, or non-blocking with wait=False)
    Lift.stop() / set_speed() / set_hold()
    Lift.scan(positions, measure)        visit positions and measure at each one
    Lift.add_listener(cb) / wait_event() events Homed, MoveDone, Stopped
"""
from .client import (
    PROTOCOL_VERSION,
    DeviceError,
    ErrorCode,
    Homed,
    Info,
    Lift,
    LiftError,
    LiftTimeout,
    MoveDone,
    State,
    Status,
    Stopped,
    connect,
    find_ports,
)
from .framing import FrameError

__all__ = [
    "PROTOCOL_VERSION",
    "DeviceError",
    "ErrorCode",
    "FrameError",
    "Homed",
    "Info",
    "Lift",
    "LiftError",
    "LiftTimeout",
    "MoveDone",
    "State",
    "Status",
    "Stopped",
    "connect",
    "find_ports",
]

__version__ = "0.1.0"
