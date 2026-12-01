# lifting-platform

Host-side Python package for the [Lifting Platform](https://github.com/rustynfc/lifting-platform):
a 3D-printed USB test fixture that moves an NFC card (or a second reader) from 0 to 65 mm over a
reader antenna with ~0.02 mm resolution, e.g. to measure read ranges. The device is an
ESP32-C3 SuperMini driving a 28BYJ-48 stepper; it speaks protobuf in COBS + CRC-32 frames over
its built-in USB Serial/JTAG port. Hardware, firmware and protocol are in the repository.

## Installation

```
pip install lifting-platform        # or: uv add lifting-platform
```

Requires Python 3.10+, `pyserial` and `protobuf`. The device is found automatically by its USB
ID (303A:1001).

## Command line

```
lifting-platform ports              # connected devices
lifting-platform info               # firmware and mechanical data
lifting-platform home               # home against the mechanical hard stop
lifting-platform move 12.5          # absolute position in mm (homes first if needed)
lifting-platform status
lifting-platform sweep 0 60 1       # 0 to 60 mm in 1 mm steps
lifting-platform --port COM3 info   # explicit port
```

## Python API

```python
import lifting_platform

with lifting_platform.connect() as lift:     # finds the port itself
    lift.ensure_homed()
    lift.move_to(10.0)                       # mm, blocks until MoveDone
    results = lift.scan([0, 5, 10, 15], measure=lambda mm: my_reader.detect())
    lift.add_listener(print)                 # events Homed / MoveDone / Stopped
```

`connect`, `find_ports`, `Lift` (`info`, `status`, `home`, `ensure_homed`, `move_to`, `move_by`,
`stop`, `set_speed`, `set_hold`, `wait_idle`, `scan`, `add_listener`, `wait_event`), data types
`Info`, `Status`, `Homed`, `MoveDone`, `Stopped`, enums `State`, `ErrorCode`, errors `LiftError`,
`LiftTimeout`, `DeviceError`. Positions are absolute, so every command is safely repeated when a
response is missing.

## Development

In a clone of the repository, from `python/`:

```
uv sync                             # .venv with the dev group (grpcio-tools, pytest)
uv run pytest
uv run scripts/gen_proto.py         # after every change to ../proto/lifting_platform.proto
uv build                            # wheel and sdist in dist/
```

`src/lifting_platform/lifting_platform_pb2.py` is generated from `../proto/lifting_platform.proto`
and checked in; a test fails while it is out of date.

## License

Dual-licensed under the MIT License or the Apache License 2.0, at your option.
