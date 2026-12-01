# Lifting Platform

A USB-controlled test fixture that moves an NFC card (or a second reader) up and down over an
NFC reader antenna, from 0 to 60 mm, with ~0.02 mm resolution. Almost everything is 3D-printed;
the drive is a cheap 28BYJ-48 stepper with a rack and pinion, controlled by an ESP32-C3 SuperMini
running Rust/Embassy firmware. A Python package lets you script measurements such as read-range
sweeps.

![Assembly](hardware/images/assembly.png)

## Repository layout

| Path | Content |
|---|---|
| `hardware/print/3mf/`, `hardware/print/stl/` | printed parts, already in print orientation |
| `hardware/print/step/` | the same parts as STEP solids in assembly position, plus the whole assembly |
| `hardware/cad/designs/` | [SolidCraft](https://solidcraft.io) designs to open in the app: one per part and the assembly `lifting_platform.json` |
| `hardware/cad/lifting_platform.py` | parametric model: all dimensions; writes the build scripts, designs and print files |
| `hardware/cad/scripts/` | generated SolidCraft command scripts the designs are built from |
| `hardware/cad/sc.py` | small helper that turns Python into SolidCraft commands |
| `proto/lifting_platform.proto` | protocol definition, the single source for firmware and Python |
| `firmware/` | Rust + Embassy firmware for the ESP32-C3 SuperMini, no heap |
| `python/` | Python package `lifting_platform` (pyserial + protobuf) with CLI |

## How it works

- The base holds the reader on an exchangeable **carrier plate** that slides into two dovetail
  grooves in the deck plate, from the front or the back. 10 mm are reserved for carrier plate +
  reader PCB, with 2 mm clearance to the platform in its lowest position. Four spring tongues
  with a small 45° ridge click into the top edge chamfer of the base (or of the platform) and
  centre the plate.
- The **platform** runs on four fixed square columns. Its bushings point downwards and dip into
  chamfered cups in the deck plate with 1.1 mm play per side: only the columns guide, the cup
  floor is the mechanical hard stop used for homing.
- Two identical **racks** are slid sideways into dovetail slots on the platform (a shoulder
  carries the platform, the dovetail head stops it lifting off) and mesh with two **pinions**
  on a common D-shaft, so the platform always stays level.
- Each pinion is guided axially between two bearing cheeks. The shaft is locked axially by a
  **shaft retainer** slide on the left and the coupling bottom on the right.
- The same carrier plates also fit on top of the platform, e.g. for a reader with card
  emulation. Alternatively an ID-1 card sits in a pocket in the platform with a window
  underneath, so there is no plastic between card and antenna.
- PCB and bottom cover slide into rails: no snap hooks anywhere.

![Section](hardware/images/section_front.png)

## Printed parts

![Printed parts](hardware/images/print_parts.png)

| Part | Qty | Orientation (already set in the file) | Material / settings |
|---|---|---|---|
| 01_base | 1 | upside down, deck plate on the bed | PLA, 0.2 mm, 3 walls, 15 % gyroid |
| 02_bottom_cover | 1 | flat, chamfers down | PLA, 0.2 mm |
| 03_platform | 1 | upside down, top side on the bed | PLA, 0.2 mm, 3 walls |
| 04_column | 4 | lying on a side | PLA, 0.16 mm, 4 walls |
| 05_rack | 2 | lying, tooth profile on the bed | **PETG**, 0.12–0.16 mm, 100 % |
| 06_pinion | 2 | flat | **PETG**, 0.12–0.16 mm, 100 % |
| 07_shaft | 1 | lying on the flat | **PETG**, 0.16 mm, 100 % |
| 08_coupling | 1 | upright | **TPU 95A** (compensates misalignment) or PETG, 100 % |
| 09_carrier_plate | 1 per reader | upside down, smooth top on the bed | PLA, 0.2 mm (smooth PEI sheet gives a nice gluing surface) |
| 10_shaft_retainer | 1 | flat | PETG, 0.2 mm |

Every part fits a 256 × 256 mm bed on its own (largest part 205 × 150 × 89 mm). PLA is stiff and
accurate for the structural parts; PETG is tougher and wears better for the gear train.
**Do not use carbon-fibre filled filaments** (e.g. PA6-CF): they are conductive and detune or
shield the RF field near the antenna.

Only the base may need a little support: the horizontal holes for the shaft (left wall and the four
bearing cheeks, Ø 8.5 mm) are round. A Bambu P1S/X1 usually bridges them
cleanly without support; if the shaft binds, ream the bearing holes with an 8.5 mm drill. With
`TEARDROP_HOLES = True` in `hardware/cad/lifting_platform.py` they become teardrop holes (45° tip)
that print without any support, at the cost of about 0.1 mm more play downwards. The motor
bracket has a slot open to the bottom instead of a hole and needs no support.

Two small overhangs remain and print fine without support on a P1S/X1: the PCB groove floors in
the base (2.5 mm ledges; the groove has 0.25 mm extra room below the PCB for a little sag) and the
3 mm card ledge around the window in the platform. Turn on elephant-foot compensation (Bambu
Studio default 0.15 mm) - the bushings, columns and dovetails are sliding fits.

## Bill of materials

- 28BYJ-48 stepper motor (5 V)
- ULN2003A in DIP-16 (+ socket), or the usual ULN2003 module
- ESP32-C3 SuperMini
- perfboard cut to **55.0 × 40.0 mm** (rather 0.2 mm smaller)
- 5-pin JST-XH header for the motor connector (or a 2.54 mm pin header)
- 2 × M3 × 8 screw + 2 × M3 nut (motor)
- optional: 4 rubber feet

## Assembly

1. **Columns**: push them from the top through the four cups of the deck plate into the bosses
   in the cup floor until they bottom out (13 mm insertion depth). Too tight: file the boss
   slightly; too loose: a drop of superglue.
2. **Motor**: bring it in from below on the right of the motor bracket and push its shaft up
   into the slot of the bracket (flange against the bracket, body below the shaft); fix it with
   2 × M3 × 8 and nuts. There is not enough room to thread the shaft in sideways.
3. **Coupling**: push the side with the two flats onto the motor shaft.
4. **Pinions**: slide them from the front/below between the two bearing cheeks on the left and
   on the right (flat of the bore pointing down, both the same way).
5. **Shaft** (flat also pointing down): push it from the left through the hole in the left wall:
   outer cheek → left pinion → inner cheek → … → inner cheek → right pinion → outer cheek → into
   the coupling, until the shaft has disappeared into the housing and bottoms out in the coupling
   bore. The cheeks guide the pinions sideways (0.3 mm play), the flat drives them – **no glue
   needed**. Both pinions are automatically in phase.
   Then slide the **shaft retainer** from below into the vertical guide on the inside of the left
   wall until it hits the top stop. It now sits in front of the left shaft end; the bottom cover
   (step 10) holds it from below. The whole chain is now axially secured:
   retainer → shaft → coupling bottom → coupling → motor bracket (about 1 mm play in total).
6. **Racks**: slide them **sideways from the outside** into the two slots on the left and right
   platform edges (teeth pointing to the back, towards the shaft) until they stop. The platform
   now sits between the rack shoulder (below, carrying it) and the dovetail head (inside,
   preventing lift-off). The head is flush with the platform top.
7. **Platform**: put it with its bushings over the columns and lower it; the racks run through
   the slots in the deck plate, between the bearing cheeks, and mesh with the pinions. From now
   on they cannot slide out of their slots because the deck slot holds them. Both racks are
   identical, so they engage the same tooth and the platform is level. Turn by hand – nothing
   may bind.
8. **Reader**: stick it onto a carrier plate (double-sided tape) and slide the plate with its
   rails into the two grooves of the deck plate – **from the front or the back, either way
   round**, the plate is mirror-symmetric. Correct position: flush with the housing front and
   back (150 mm = housing depth); the plate clicks in there. Push it out from the other side or
   pull at one of the finger notches. Carrier plate (2.5 mm) + reader PCB with components:
   max. 10 mm. Keep the spring tongues at both ends free (reader at most ~105 mm long, no tape
   on the tongues). Route the cable out at
   the front or the side below the platform.
   For card emulation, slide a second carrier plate **onto the platform** the same way (same
   grooves, also from both sides; there it protrudes 1 mm at the front and back and clicks in
   behind the platform edges). The card pocket is then covered.
9. **PCB**: wire it (see below) and route the motor cable through the passage in the partition.
   Lay the device on its side and slide the PCB, components up, **from the left** into the two
   grooves (front at the partition, back at the rear wall) until it stops at the right wall. The
   USB-C connector then sits in the cut-out of the rear wall. Plug-in forces act across the
   grooves and are taken up by the groove bottoms.
10. **Bottom cover** (chamfers down): slide it **from the left** into the rails until it stops on
    the right. The chamfer on its leading top edge lifts the shaft retainer, which then stands on
    the cover. To remove it, hook a finger into the hole on the left. Too loose: a strip of tape
    on one rail; too tight: deburr the chamfers.

![Inside view](hardware/images/inside_from_below.png)

## PCB (perfboard 55 × 40, components on top)

The PCB runs in grooves at the front and back that overlap its edges by 2 mm.

- ESP32-C3 SuperMini **at the back left**: left edge 1 mm from the left PCB edge, USB-C flush with
  the rear edge.
- Front edge: keep 2.5 mm free on top and bottom (no components, no solder joints).
- Rear edge: 2.5 mm free on the bottom along the whole length; on top from 20.5 mm from the left
  to the right end (the SuperMini sits left of that, there is no upper jaw there).
- Components max. ~25 mm high on top, max. 2 mm protrusion on the solder side.
- Wiring: ULN2003A IN1–IN4 to GPIO 4, 5, 6, 7; ULN2003A pin 8 to GND, pin 9 (COM) to 5 V;
  motor red to 5 V, the four coil wires in connector order (blue, pink, yellow, orange) to
  OUT1–OUT4 (pins 16, 15, 14, 13); 5 V from the SuperMini "5V" pin (USB VBUS).
  If the motor turns the wrong way, set `DIR_UP = -1` in `firmware/src/shared.rs`.

## Card

The card lies with its long side front-to-back in a pocket on a 3 mm wide, 1.5 mm thick ledge;
below it is a window, so there is no plastic between card and antenna. Distance from card
underside to antenna top in the lowest position: 3.5 mm if the reader uses the full 10 mm
(including the carrier plate); flatter readers sit correspondingly further away. Remove the card
via the finger notches or push it out from below through the window.

## Protocol

- Transport: built-in USB Serial/JTAG of the ESP32-C3 (virtual COM port, USB ID 303A:1001).
- Framing: `COBS( protobuf || CRC-32 little endian ) || 0x00`. COBS guarantees that 0x00 only
  appears as the frame delimiter, so after a disturbance the receiver resynchronises at the next
  zero byte. The CRC-32 (same as `zlib.crc32`) rejects corrupted frames.
- Host → device: `Request` with a sequence number and exactly one command
  (`GetInfo`, `GetStatus`, `Home`, `MoveTo`, `Stop`, `SetHold`, `SetSpeed`).
- Device → host: `Response` (same sequence number, `ErrorCode`, status or info) and unsolicited
  `Event`s (`Homed`, `MoveDone`, `Stopped`) as soon as a move has finished.
- Positions are integers in µm and targets are absolute, so every command can safely be repeated
  when a response is missing (the Python package does this automatically).
- Extending: only add commands/fields, never reuse field numbers, and regenerate the Python
  module (`uv run scripts/gen_proto.py` in `python/`). For incompatible changes bump
  `PROTOCOL_VERSION` in `firmware/src/shared.rs` and `python/src/lifting_platform/client.py`.

## Firmware

Requirements: Rust (stable, set up via `rust-toolchain.toml`), `espflash`
(`cargo install espflash`), `protoc` in PATH (`winget install protobuf`, `brew install protobuf`,
`apt install protobuf-compiler`).

```
cd firmware
cargo run --release        # builds and flashes (no monitor - the port speaks the binary protocol)
```

- Crates: esp-hal 1.1 + esp-rtos 0.3 (Embassy integration), embassy-time/-sync/-futures,
  micropb 0.6 (protobuf without an allocator), own COBS implementation, `crc`.
- No heap: all buffers are fixed-size (payload max. 96 bytes, frame max. 103 bytes).
- Three futures joined in the main executor: USB receive, USB transmit, motor. The motor runs in
  half-step mode; a new command interrupts a running move immediately. Events are never sent
  blocking – if the host is not reading, the motor keeps running.
- Homing drives stroke + 3 mm down against the mechanical hard stop (bushings on the cup floor).
  The motor skips a few steps there, which is harmless (< 3 N at the pinion). No end switch needed.
- After each move the coils are switched off; the gearbox holds the platform (`SetHold` changes this).
- Adjust in `src/shared.rs`: `MAX_POSITION_UM` (travel limit), `DIR_UP` (direction), speeds.
  `MAX_POSITION_UM` is 65 mm, 5 mm above the CAD stroke: the racks carry 5 mm of extra teeth,
  and 65 mm was tested on the device. Beyond that the racks run out of the pinions.

Note on library versions: the esp-rs crates change their APIs between release trains. The code
targets the April 2026 train (esp-hal 1.1, esp-rtos 0.3, esp-bootloader-esp-idf 0.5). If the
first build fails, the most likely places are `esp_rtos::start(...)` in `main.rs`, the names
generated by micropb (`liftingplatform_`, `State::Idle`, `ErrorCode::NotHomed`, `Request_::Cmd`)
and `add_protoc_arg` / `into_writer` (micropb-gen / micropb). A fresh project from
`esp-generate --chip esp32c3 -o unstable-hal -o embassy` and a look at
`target/.../out/lifting_platform.rs` help to compare.

## Python

The host package is published on PyPI as `lifting-platform`; to only use the device:

```
pip install lifting-platform        # or: uv add lifting-platform
lifting-platform info
```

To work on it in this repository: the host side is a [uv](https://docs.astral.sh/uv/) project (`winget install astral-sh.uv`,
`brew install uv`, or see the uv docs). uv picks the Python version from `python/.python-version`
(3.12) and installs it if needed, so the system Python does not matter. Run everything from
`python/`:

```
cd python
uv sync                                    # creates .venv from uv.lock (pyserial, protobuf + dev group)
uv run lifting-platform info
uv run lifting-platform home
uv run lifting-platform move 12.5
uv run lifting-platform sweep 0 60 1
uv run scripts/gen_proto.py                # after every change to proto/lifting_platform.proto
uv run pytest
uv build                                   # wheel and sdist in python/dist/
```

`uv run` syncs the environment by itself, so `uv sync` is optional. The default `dev` dependency
group contains `grpcio-tools` and `pytest`; neither is needed by the published package.

`python/src/lifting_platform/lifting_platform_pb2.py` is generated from the .proto file and
**checked in**, so the package needs only the protobuf runtime. After changing the .proto, run
`uv run scripts/gen_proto.py` and commit the result; `tests/test_proto.py` fails while the two
are out of sync. `grpcio-tools` is pinned (1.86.0, protoc for protobuf 7.35.1) because the
generated module requires a protobuf runtime at least as new as its generator: when bumping it,
regenerate and raise the `protobuf` minimum in `pyproject.toml` to match. Add dependencies with
`uv add <package>` and commit `uv.lock`.

**Publishing:** bump `version` in `python/pyproject.toml`, then `uv build` and `uv publish`
(needs a PyPI API token).

In your own scripts (run them with `uv run my_script.py` from `python/`):

```python
import lifting_platform

with lifting_platform.connect() as lift:     # finds the port itself (303A:1001)
    lift.ensure_homed()
    lift.move_to(10.0)                       # mm, blocks until MoveDone
    results = lift.scan([0, 5, 10, 15], measure=lambda mm: my_reader.detect())
    lift.add_listener(print)                 # events Homed / MoveDone / Stopped
```

Public API: `connect`, `find_ports`, `Lift` (`info`, `status`, `home`, `ensure_homed`, `move_to`,
`move_by`, `stop`, `set_speed`, `set_hold`, `wait_idle`, `scan`, `add_listener`, `wait_event`),
data types `Info`, `Status`, `Homed`, `MoveDone`, `Stopped`, enums `State`, `ErrorCode` (taken
directly from the .proto), errors `LiftError`, `LiftTimeout`, `DeviceError`.

A complete example is in `python/examples/read_range_sweep.py`
(`uv run examples/read_range_sweep.py > range.csv`). Framing tests (no device needed):
`uv run pytest`. Firmware and Python frames are byte-identical.

## Changing the stroke

The stroke is a free parameter: set `STROKE` in `hardware/cad/lifting_platform.py`, run
`python lifting_platform.py --check --images` (see [CAD model](#cad-model)) and set `MAX_POSITION_UM` in
`firmware/src/shared.rs` to the same value. The base grows by exactly the stroke
(height = stroke + 29 mm); columns and racks get longer, PCB, cover and drive parts stay the same.
In practice only the column length limits it – printed lying down, it fits a P1S/X1 bed up to
well over 200 mm of stroke. In the lowest position the columns protrude above the platform by
the stroke; in the highest position they are flush.

## Key parameters (in `hardware/cad/lifting_platform.py`)

| Parameter | Value | Meaning |
|---|---|---|
| `STROKE` | 60 | stroke; base height (= stroke + 29), columns and racks follow |
| `READER_H`, `GAP` | 10, 2 | space for carrier + reader, clearance above → platform zero position at 12 |
| `CARR_W`, `CARR_L`, `CARR_T` | 100, 150, 2.5 | carrier plate (R8, finger notches on both short sides, symmetric) |
| `GROOVE_X`, `G_NECK/G_WIDE`, `G_DEPTH` | ±40, 6/11, 4 | dovetail grooves (deck plate and platform) |
| `KEY_CLR` | 0.3 | clearance of the carrier rails in the groove, per side |
| `DET_*` | | carrier detents: tongue 6 × 20 mm, 1.5 thick, ridge 0.6 high pressing 0.3 mm into the base chamfer |
| `G_RIB_W/H` | 14 × 5 | reinforcing rib below each deck plate groove |
| `PLAT_T` | 7 | platform thickness (room for the top grooves) |
| `BUSH_OUT`, `CUP_IN` | 18.4, 20.6 | bushing outside and cup opening: 1.1 mm play per side, 0.8 mm from bushing to carrier plate |
| `CUP_CH`, `BUSH_CH` | 1.5, 1.0 | lead-in chamfers on cups and bushings |
| `BUSH_HOLE` | 10.5 | sliding clearance of the platform on the 10 × 10 column |
| `SOCK_HOLE` | 10.25 | snug fit of the column in its socket (closed at the bottom) |
| `BORE_CLR` | 0.15 | clearance of the shaft in pinion/coupling |
| `MOD`, `ZT` | 1.5 / 16 | gearing (pitch diameter 24 mm, ~54 half-steps per mm) |
| `RACK_T`, `RACK_BACK` | 10, 8 | rack width and back thickness |
| `DOVE_CLR` | 0.15 | clearance of the dovetail in the platform slot |
| `PIN_GAP` | 0.3 | axial play of the pinion between the bearing cheeks |
| `COL_CH` | 1.0 | chamfer on the column edges |
| `CARD_W/H` | 86 × 54.4 | card pocket (ID-1) with finger notches; 3 mm ledge, window below |
| `R_OUT`, `CH_TOP` | 8, 1.2 | corner radius and chamfer of the deck plate |
| `PCB_*`, `SUPERMINI_X`, `USB_*` | | PCB size, SuperMini position and USB-C cut-out |
| `JAW_LO`, `JAW_HI` | ±0.1 | clearance of the PCB in its groove |
| `COVER_CLR` | 0.25 | clearance of the cover in its rails |

If sliding clearances or press fits do not suit your printer, change only these values and
rerun `python lifting_platform.py`.

## CAD model

The parts are modelled with [SolidCraft](https://solidcraft.io), an open-source parametric CAD
program with a headless command line (`solidcraft-cli`).

**Open in the app:** `hardware/cad/designs/lifting_platform.json` is the assembly. It links the ten
part designs next to it (it does not copy them) and relates them with joints:

- the base is grounded; columns, motor and PCB are rigid on it
- the platform slides on the joint **Lift** (0 to 60 mm), the racks are rigid on the platform
- shaft, pinions and coupling turn together on the joint **Drive**
- a rack-and-pinion link couples Drive and Lift (pitch radius 12 mm), so turning the shaft or
  dragging the platform moves the whole mechanism
- bottom cover, carrier plate and shaft retainer sit on slider joints along the way they are
  inserted, so they can be pulled out in the app

Each part design (`01_base.json` ... `10_shaft_retainer.json`) has a readable feature timeline
(boxes, fillets, chamfers, mirrors and patterns; sketches only where a profile needs one). The
designs are plain JSON, so they diff well in Git; the app rebuilds them on opening.

**Regenerate:** `hardware/cad/lifting_platform.py` holds every dimension. It writes the SolidCraft
command scripts (`scripts/`), runs them to save the designs and exports the print files. It
needs only the Python standard library (Pillow is optional, for the parts sheet).

```
cd hardware/cad
python lifting_platform.py --scripts-only     # only the SolidCraft scripts
python lifting_platform.py                    # + designs/, STEP/STL/3MF in ../print (needs solidcraft-cli)
python lifting_platform.py --check --images   # + collision check and pictures in ../images
```

`solidcraft-cli` is part of every SolidCraft download (Windows, macOS, Linux); the script finds it
on the `PATH` or through the `SOLIDCRAFT_CLI` environment variable. Every part is modelled in its
assembly position (repeated parts once), so the STEP files fit together directly; a marked print
face lays each part into its print orientation for the STL/3MF export.

`--check` turns the Drive joint over the full stroke in 145 steps and lets SolidCraft check every
pair of parts for collisions at each step (the rack-and-pinion link moves the platform along), and
computes the exact overlap of all parts at the bottom, middle and top position. It must report no
collision. Parts that rest on each other by design (platform on the cup floors, racks in the
platform, carrier plate on the deck) are listed separately. The detent ridges of the carrier plate
press 0.3 mm into the base chamfer on purpose (spring preload); the check computes this overlap
and does not count it as a collision.

## License

- **Software** (`firmware/`, `python/`, `proto/`): dual-licensed under either the
  [MIT License](LICENSE-MIT) or the [Apache License 2.0](LICENSE-APACHE), at your option.
- **Hardware** (`hardware/`: CAD scripts, STL/3MF print files, images): licensed under the
  [CERN Open Hardware Licence Version 2 - Permissive](hardware/LICENSE) (CERN-OHL-P-2.0).

Unless you explicitly state otherwise, any contribution you intentionally submit for inclusion
in this project shall be licensed as above, without any additional terms or conditions.
