"""Lifting Platform - parametric model of all printed parts and the assembly, built with SolidCraft.

SPDX-License-Identifier: CERN-OHL-P-2.0

This file holds every dimension. It writes one SolidCraft command script per part plus one for
the assembly (scripts/*.json) and, with `solidcraft-cli` installed, builds them:

    python lifting_platform.py                  -> scripts/, designs/, ../print/{step,stl,3mf}/
    python lifting_platform.py --check          -> + sweeps the drive over the full stroke, checks collisions
    python lifting_platform.py --images         -> + renders ../images/

designs/*.json are SolidCraft designs (plain JSON, opened directly by the SolidCraft app). The
assembly designs/lifting_platform.json links the part designs - it does not copy them - and
relates them with joints: the platform slides on a "Lift" joint, the drive shaft turns on a
"Drive" joint and a rack-and-pinion link couples the two.

Only the Python standard library is needed; SolidCraft (https://solidcraft.io) does the modelling.

Assembly ("device") coordinates: mm, Z up, Z = 0 is the top face of the deck plate (where the
reader antenna sits), centre of the antenna area at X = Y = 0. Front = -Y, back = +Y (USB-C),
right = +X (motor). Every part is modelled in its assembly position (repeated parts once), so the
assembly places most parts without any offset; a marked print face lays each part into its print
orientation for the STL/3MF export, STEP files keep the assembly position.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import tempfile

from sc import Path, Script, circle, d_shape, poly, rect, rrect, teardrop, two_flat

# ================================================================== parameters
STROKE = 60.0             # platform stroke
READER_H = 10.0           # space for carrier plate + reader/antenna PCB above the deck plate
GAP = 2.0                 # clearance between antenna and platform in the lowest position
ZP0 = READER_H + GAP      # platform underside in the lowest position (bushings rest on the cup floor)

# Base
X0, X1 = -85.0, 120.0     # outer size X
Y0, Y1 = -75.0, 75.0      # outer size Y
WALL = 3.0
TOP_T = 5.0               # deck plate thickness
OVL = 0.5                 # overlap of joined features (avoids coincident faces in booleans)

# Styling
R_OUT = 8.0               # radius of the vertical outer corners
CH_TOP = 1.2              # chamfer on the top edge of the deck plate
MARK_D = 0.6              # depth of the antenna position marks
CH_PLAT = 0.8             # chamfer on the platform top edge

# Columns / bushings
COL = 10.0                # square column
COL_POS = 60.0            # column centre at (±COL_POS, ±COL_POS)
BOSS_H = 10.0             # boss below the cup floor
BOSS = 18.0
SOCK_HOLE = 10.25         # snug fit of the column in the boss (printed holes come out a little small)
SOCK_FLOOR = 1.5          # closed bottom of the column socket: the column bottoms out on it
BUSH_OUT = 18.4          # 1.1 mm play per side in the cup: only the columns guide, the cup floor is the stop
BUSH_HOLE = 10.5          # sliding clearance 0.25 per side
BUSH_L = 26.0             # bushings point down and dip into cups in the deck plate
CUP_IN = 20.6             # cup opening (fixed: printed bases have it; was 20.0 bushing + 2 x 0.3)
CUP_WALL = 2.5
CUP_FLOOR = 3.0
CUP_CH = 1.5              # lead-in chamfer at the cup opening
BUSH_CH = 1.0             # chamfer at the lower bushing end (outside) / 0.8 inside

# Platform
PLAT = 74.0               # half edge length
PLAT_T = 7.0              # thick enough for the carrier plate grooves on top
RACK_HEAD = 4.0           # height of the 45° part of the rack head (vertical above it)
LEDGE_T = 1.5             # card support ledge (window below = air instead of plastic)
CARD_W, CARD_H, CARD_R = 86.0, 54.4, 3.0   # pocket for ID-1 cards (85.6 x 54)
NOTCH_R = 8.0             # finger notches on the short sides
CARD_LEDGE = 3.0          # width of the support ledge

# Drive
MOD, ZT = 1.5, 16         # module, pinion tooth count (pitch diameter 24 mm)
R_P = MOD * ZT / 2        # pitch radius 12
BACKLASH = 0.15
SHAFT_Z = -20.0           # shaft axis
SHAFT_R, SHAFT_FLAT = 4.0, 3.0      # Ø8 shaft with a flat (centre-to-flat 3)
BORE_CLR = 0.15
PIN_W = 10.0
RACK_X = 64.0             # rack / pinion centre in X (±)
RACK_T = 10.0             # rack width (X)
RACK_BACK = 8.0           # back thickness behind the tooth root
DOVE_CLR = 0.15           # clearance of the rack/platform dovetail, per side
SHOULDER_W, SHOULDER_T = 4.0, 3.0   # shoulder under the platform (overhang per side, thickness)
PIN_GAP = 0.3             # axial play of the pinion between the bearing cheeks
CHEEK_T = 5.0             # bearing cheek thickness

# Motor 28BYJ-48
XM = 96.0                 # motor flange face (motor to the right of it)
MOTOR_L = 20.0            # motor body behind the flange (19-20 mm depending on the maker)
BRACKET_T = 3.0
MOTOR_HOLE_Y, MOTOR_HOLE_Z = 17.5, SHAFT_Z - 8.0   # mounting tab holes, 35 mm apart
MOTOR_SHAFT_OUT = 11.5    # longest shaft protrusion from the flange (collar 1.5 + shaft 9-10)
COUPLING_L, COUPLING_D = 17.5, 14.0
COUPLING_SHAFT_DEPTH = 8.0    # D bore for the printed shaft (shaft sits 7.5 mm in it)
COUPLING_MOTOR_DEPTH = 8.5    # double-D bore for the motor shaft

# Carrier plate for the reader (slides in from front or back, dovetail rails underneath)
CARR_W = 100.0            # width; passes the bushings of the lowered platform with 0.8 mm each side
CARR_L = 150.0            # length = housing depth -> flush front and back, symmetric
CARR_GRIP_R = 6.0         # finger notch centred on both short sides
CARR_T = 2.5
CARR_R = 8.0
GROOVE_X = 40.0           # groove centre at X = ±40
G_NECK, G_WIDE = 6.0, 11.0  # groove width at the surface / bottom (45° flanks, 2.5 high)
G_DEPTH = 4.0             # groove depth (flank 2.5 + straight bottom 1.5)
G_RIB_W, G_RIB_H = 14.0, 5.0   # reinforcing rib below each groove in the deck plate
KEY_CLR = 0.3             # clearance of the carrier rails in the groove, per side
# Detents: 4 spring tongues near the carrier ends with a 45° ridge underneath that catches the
# 45° top edge chamfer of the base (CH_TOP) or of the platform (CH_PLAT) -> self-centring at both ends
DET_X = 22.0              # tongue centre at X = ±DET_X
DET_W, DET_LEN = 6.0, 20.0   # tongue width, free length (from the plate end inwards)
DET_SLIT = 1.0            # width of the slits beside the tongue
DET_T = 1.5               # tongue thickness (thinned from below)
DET_Y = 73.5              # inner foot of the ridge (|Y|); base chamfer starts at 73.8, platform at 73.2
DET_H = 0.6               # ridge height below the plate underside

# PCB (perfboard) and ESP32-C3 SuperMini
PCB_X0, PCB_X1 = 61.5, 116.5
PCB_Y0, PCB_Y1 = 31.5, 71.5
PCB_T = 1.6
SUPERMINI_X = (62.5, 80.5)        # 18 mm wide, left on the PCB, USB-C at the rear edge
USB_W = 13.5

# Bottom cover
COVER_T = 2.5
COVER_CLR = 0.25

# Derived values
IX0, IX1 = X0 + WALL, X1 - WALL
IY0, IY1 = Y0 + WALL, Y1 - WALL
RACK_PITCH_Y = -R_P                        # rack pitch line
RACK_TIP_Y = RACK_PITCH_Y + MOD
RACK_ROOT_Y = RACK_PITCH_Y - 1.25 * MOD
RACK_BACK_Y = RACK_ROOT_Y - RACK_BACK
RACK_YC = (RACK_BACK_Y + RACK_ROOT_Y) / 2     # middle of the rack back
# toothing: at both ends of the stroke at least one full tooth lies beyond the contact point
U_TEETH_TOP = -(ZP0 - SHAFT_Z) + 6.0       # teeth start here (6 mm reserve, platform at the bottom)
U_BOTTOM = -(ZP0 + STROKE - SHAFT_Z) - 5.0    # and end here (5 mm reserve, platform at the top)
RACK_L = -U_BOTTOM
H = RACK_L - ZP0 + COVER_T + 1.5           # base height grows with the stroke
PCB_BOT = -H + 7.0                         # PCB 7 mm above the table
USB_Z0, USB_Z1 = PCB_BOT + 0.5, PCB_BOT + 10.5
COL_TOP = ZP0 + STROKE + PLAT_T - 0.5         # top: flush with the platform in the highest position
CUP_FLOOR_Z = ZP0 - BUSH_L                 # cup floor = hard stop (bushings rest on it)
COL_BOT = CUP_FLOOR_Z - CUP_FLOOR - BOSS_H
COUPLING_X1 = XM - BRACKET_T - 0.5
COUPLING_X0 = COUPLING_X1 - COUPLING_L
SLIDER_T, SLIDER_W = 2.8, 20.0           # shaft retainer slide (inside, left)
SLIDER_SLOT = SLIDER_T + 0.4             # slot width of the guide (X)
SLIDER_TOP = -10.2                       # top edge of the slide = upper stop
SHAFT_X0 = IX0 + SLIDER_SLOT + 0.2       # left shaft end 0.2 mm before the guide
SHAFT_X1 = COUPLING_X0 + COUPLING_SHAFT_DEPTH - 0.5   # 0.5 mm before the bottom of the coupling bore

# Sanity checks
assert R_P + MOD < -SHAFT_Z - TOP_T - 1.0, "pinion hits the deck plate"
assert ZP0 - RACK_L > -H + COVER_T + 1.0, "rack hits the cover in the lowest position"
assert COL_BOT - SOCK_FLOOR > -H + 20.0, "column bosses reach too deep"
assert -H + 2.5 + 1.0 < PCB_BOT - 2.0, "PCB groove hits the cover"
assert COUPLING_X0 >= RACK_X + PIN_W / 2 + PIN_GAP + CHEEK_T + 0.5, "coupling hits the bearing cheek"
assert COUPLING_L - COUPLING_SHAFT_DEPTH - COUPLING_MOTOR_DEPTH >= 1.0, "no wall between the coupling bores"
assert XM - MOTOR_SHAFT_OUT >= COUPLING_X1 - COUPLING_MOTOR_DEPTH + 0.5, "motor shaft bottoms out in the coupling"
assert XM + MOTOR_L + 0.5 <= IX1, "motor does not fit into the base"
assert COL_TOP >= ZP0 + STROKE, "columns too short for the stroke"
assert COL_POS - BUSH_OUT / 2 - CARR_W / 2 >= 0.7, "carrier plate hits the bushings of the lowered platform"
assert CUP_IN - BUSH_OUT >= 2.0, "bushing guided by the cup (only the columns should guide)"
assert DET_X + DET_W / 2 + DET_SLIT < GROOVE_X - G_WIDE / 2, "detent tongue runs into the rail"
assert CARR_L / 2 - DET_Y - 2 * DET_H > 0.0 and DET_Y < Y1 - CH_TOP, "detent ridge outside the plate / chamfer"
assert GROOVE_X + G_WIDE / 2 < COL_POS - CUP_IN / 2 - 2.0, "groove cuts into the cups"
assert GROOVE_X - G_WIDE / 2 > CARD_H / 2 + 2.0, "groove cuts into the card pocket"
assert PLAT_T - G_DEPTH >= LEDGE_T + 1.0, "platform too thin for the grooves"




# ===================================================================== helpers
DOWN = (0.0, -1.0)   # teardrop tip towards device -Z = print "up" for the upside-down printed base
# Horizontal holes in the base (shaft bearings, motor bracket): round, printed with a little support
# or bridged; True gives teardrop holes with a 45° tip that print without any support.
TEARDROP_HOLES = False


def cross_hole(cx, cy, r):
    """Hole across the print direction of the base: round, or a teardrop (see TEARDROP_HOLES)."""
    return teardrop(cx, cy, r, DOWN) if TEARDROP_HOLES else circle(cx, cy, r)


COL_XY = [(sx * COL_POS, sy * COL_POS) for sx in (-1, 1) for sy in (-1, 1)]
SLOT_CLR = 0.5
Z_DECK = -TOP_T + OVL             # underside of the deck plate (+ overlap) for parts joined to it

# Rails: cover and PCB slide in from the left, no snap hooks
COVER_TOP = -H + COVER_T          # top edge of the cover
LIP = 1.5                         # dovetail flank (45°) at the bottom of the front/back wall
LEDGE_Z = COVER_TOP + 0.2         # lower edge of the retaining ledge above the cover
PCB_TOP = PCB_BOT + PCB_T
JAW = 2.5                         # width of the groove jaws (PCB engages 2 mm)
JAW_Z0 = PCB_BOT - 2.0            # lower edge of the lower jaw
JAW_LO = PCB_BOT - 0.25           # groove: 0.25 mm below (this face overhangs in print and may sag) ...
JAW_HI = PCB_TOP + 0.1            # ... and above the PCB
PART_X0 = PCB_X0 - 5.5            # left end of the partition and grooves (insertion side)
PART_Y1 = PCB_Y0 - 0.5            # front groove bottom = back of the partition
PART_Y0 = PART_Y1 - 2.0
CABLE_WIN = (80.0, 95.0, -40.0, -30.0)   # cable passage motor -> PCB
COL_CH = 1.0                      # chamfer on the long edges of the column
FLANK = (G_WIDE - G_NECK) / 2     # height of the 45° dovetail flank
DRIVE_RANGE = -math.degrees(STROKE / R_P)   # shaft turn for the full stroke (negative = platform up)

COLORS = {
    "Base": "#c9c7be", "Bottom cover": "#8f8d86", "Platform": "#5dcaa5", "Column": "#e2e0d8",
    "Rack": "#1d9e75", "Pinion": "#ef9f27", "Shaft": "#ba7517", "Coupling": "#fac775",
    "Carrier plate": "#f5c4b3", "Shaft retainer": "#afa9ec",
    "Motor": "#85b7eb", "Controller PCB": "#97c459", "SuperMini": "#7f77dd", "Reader": "#378add",
}


def groove_profile(xc, z_top):
    """Dovetail groove (profile in X, Z) below a surface at z_top, 1 mm overshoot above it."""
    n, w = G_NECK / 2, G_WIDE / 2
    return poly([(xc - n, z_top + 1.0), (xc - n, z_top), (xc - w, z_top - FLANK), (xc - w, z_top - G_DEPTH),
                 (xc + w, z_top - G_DEPTH), (xc + w, z_top - FLANK), (xc + n, z_top), (xc + n, z_top + 1.0)])


def start(s: Script, name: str):
    """Colour of the body (carried into the assembly)."""
    s.add("appearance.assign", bodies=[name], color=COLORS[name])


# ======================================================================== base
def base(s: Script):
    s.box("Housing", X0, X1, Y0, Y1, -H, 0.0, "new", body="Base")
    s.fillet("Corner radius", [(x, y, -H / 2) for x in (X0, X1) for y in (Y0, Y1)], R_OUT)
    s.box("Interior", IX0, IX1, IY0, IY1, -H - 1.0, -TOP_T, "cut")
    s.chamfer("Top edge chamfer", [(0.0, Y0, 0.0)], CH_TOP)
    s.box("Cover opening", X0 - 1.0, IX0, IY0, IY1, -H - 1.0, LEDGE_Z, "cut")   # left wall ends above the cover

    # reinforcing ribs below the carrier plate grooves
    s.box("Groove rib", GROOVE_X - G_RIB_W / 2, GROOVE_X + G_RIB_W / 2, IY0 - OVL, IY1 + OVL,
          -TOP_T - G_RIB_H, Z_DECK)
    s.mirror("Groove rib (left)", ["Groove rib"], "YZ")

    # cups for the bushings (floor = hard stop) with the column bosses below: one, patterned 2 x 2
    x = y = COL_POS
    co, ci = CUP_IN / 2 + CUP_WALL, CUP_IN / 2
    s.extrude_z("Cup", [rrect(x - co, y - co, x + co, y + co, 3.3 + CUP_WALL)], CUP_FLOOR_Z - CUP_FLOOR, Z_DECK)
    s.box("Column boss", x - BOSS / 2, x + BOSS / 2, y - BOSS / 2, y + BOSS / 2, COL_BOT - SOCK_FLOOR,
          CUP_FLOOR_Z - CUP_FLOOR + OVL)
    s.extrude_z("Cup pocket", [rrect(x - ci, y - ci, x + ci, y + ci, 3.3)], CUP_FLOOR_Z, 1.0, "cut")
    h = SOCK_HOLE / 2
    s.box("Column socket", x - h, x + h, y - h, y + h, COL_BOT, CUP_FLOOR_Z + 0.5, "cut")   # closed at the bottom
    s.pattern("Cups", ["Cup", "Column boss", "Cup pocket", "Column socket"],
              (-1, 0, 0), 2, 2 * COL_POS, (0, -1, 0), 2, 2 * COL_POS)
    s.chamfer("Cup lead-in", [(cx, cy - ci, 0.0) for cx, cy in COL_XY], CUP_CH)

    # slots the racks run through
    s.box("Rack slot", RACK_X - RACK_T / 2 - SLOT_CLR, RACK_X + RACK_T / 2 + SLOT_CLR,
          RACK_BACK_Y - SLOT_CLR, RACK_TIP_Y + SLOT_CLR, -TOP_T - 1.0, 1.0, "cut")
    s.mirror("Rack slot (left)", ["Rack slot"], "YZ")

    # walls: shaft hole (left) and USB-C opening (back)
    s.extrude_x("Shaft hole", [cross_hole(0.0, SHAFT_Z, SHAFT_R + 0.25)], X0 - 1.0, IX0 + 0.01, "cut")
    uc = sum(SUPERMINI_X) / 2
    s.extrude_y("USB-C opening", [rrect(uc - USB_W / 2, USB_Z0, uc + USB_W / 2, USB_Z1, 2.5)], IY1 - 1.0, Y1 + 1.0,
                "cut")

    # rails for the bottom cover: dovetail lip at the bottom, retaining ledge above (front, mirrored to the back)
    s.extrude_x("Cover lip", [poly([(IY0 - OVL, -H), (IY0 + LIP, -H), (IY0 - OVL, -H + LIP + OVL)])],
                X0 + R_OUT, IX1 + OVL)
    s.extrude_x("Cover ledge", [poly([(IY0 - OVL, LEDGE_Z), (IY0 + LIP, LEDGE_Z), (IY0 + LIP, LEDGE_Z + 0.5),
                                      (IY0 - OVL, LEDGE_Z + 0.5 + LIP + OVL)])], X0 + R_OUT, IX1 + OVL)
    s.mirror("Cover rail (back)", ["Cover lip", "Cover ledge"], "XZ")

    # bearing frame on the right: two cheeks guide the pinion axially, a web joins them below
    z_bot = SHAFT_Z - R_P - MOD - 4.5
    cheek = poly([(20.0, Z_DECK), (11.0, SHAFT_Z), (11.0, z_bot), (-9.0, z_bot), (-11.0, SHAFT_Z - 11.0),
                  (-11.0, SHAFT_Z), (-20.0, Z_DECK)])
    hole = cross_hole(0.0, SHAFT_Z, SHAFT_R + 0.25)
    a = PIN_W / 2 + PIN_GAP
    s.extrude_x("Bearing cheek (inner)", [cheek, hole], RACK_X - a - CHEEK_T, RACK_X - a)
    s.extrude_x("Bearing cheek (outer)", [cheek, hole], RACK_X + a, RACK_X + a + CHEEK_T)
    s.box("Bearing web", RACK_X - a - CHEEK_T + 0.5, RACK_X + a + CHEEK_T - 0.5, -9.0, 11.0, z_bot, z_bot + 3.5)
    g_in, g_out = RACK_X - a - CHEEK_T, RACK_X + a + CHEEK_T
    s.extrude_y("Bearing gusset (inner)", [poly([(g_in + OVL, Z_DECK), (g_in - 7.0, Z_DECK), (g_in + OVL, Z_DECK - 7.0)])],
                -14.0, 14.0)
    s.extrude_y("Bearing gusset (outer)", [poly([(g_out - OVL, Z_DECK), (g_out + 7.0, Z_DECK), (g_out - OVL, Z_DECK - 7.0)])],
                -14.0, 14.0)
    s.mirror("Bearing frame (left)", ["Bearing cheek (inner)", "Bearing cheek (outer)", "Bearing web",
                                      "Bearing gusset (inner)", "Bearing gusset (outer)"], "YZ")

    # motor bracket with shaft and screw holes, two ribs mirrored front/back
    s.extrude_x("Motor bracket", [rect(-25.0, MOTOR_HOLE_Z - 8.0, 25.0, Z_DECK),
                                  cross_hole(0.0, SHAFT_Z, 5.0),
                                  cross_hole(-MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7),
                                  cross_hole(MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7)], XM - BRACKET_T, XM)
    # open to the bottom: the motor goes in from below, its shaft slides up into the slot
    s.box("Motor shaft slot", XM - BRACKET_T - 1.0, XM + 1.0, -5.0, 5.0, MOTOR_HOLE_Z - 9.0, SHAFT_Z, "cut")
    rib = poly([(XM - BRACKET_T + OVL, Z_DECK), (XM - BRACKET_T - 11.0, Z_DECK), (XM - BRACKET_T + OVL, MOTOR_HOLE_Z - 6.0)])
    s.extrude_y("Motor rib (outer)", [rib], 22.0, 25.0)
    s.extrude_y("Motor rib (inner)", [rib], 9.5, 12.5)
    s.mirror("Motor ribs (front)", ["Motor rib (outer)", "Motor rib (inner)"], "XZ")

    # vertical guide for the shaft retainer (inside of the left wall), mirrored front/back, upper stop
    xs0, xs1, lip = IX0 - OVL, IX0 + SLIDER_SLOT, 1.2
    s.box("Retainer rail", xs0, xs1 + lip, SLIDER_W / 2 + 0.4, SLIDER_W / 2 + 3.4, LEDGE_Z, Z_DECK)
    s.box("Retainer lip", xs1, xs1 + lip, SLIDER_W / 2 - 2.5, SLIDER_W / 2 + 0.4 + OVL, LEDGE_Z, Z_DECK)
    s.mirror("Retainer guide (front)", ["Retainer rail", "Retainer lip"], "XZ")
    s.box("Retainer stop", xs0, xs1 + lip, -(SLIDER_W / 2 + 3.4), SLIDER_W / 2 + 3.4, SLIDER_TOP, Z_DECK)

    # PCB bay: partition with cable passage, C-grooves front and back
    s.box("PCB partition", PART_X0, IX1 + OVL, PART_Y0, PART_Y1, JAW_Z0, Z_DECK)
    cx0, cx1, cz0, cz1 = CABLE_WIN
    s.box("Cable passage", cx0, cx1, PART_Y0 - 0.1, PART_Y1 + 0.1, cz0, cz1, "cut")
    s.box("PCB groove front (lower)", PART_X0, IX1 + OVL, PART_Y1 - OVL, PART_Y1 + JAW, JAW_Z0, JAW_LO)
    s.extrude_x("PCB groove front (upper)", [poly([(PART_Y1 - OVL, JAW_HI), (PART_Y1 + JAW, JAW_HI),
                                                   (PART_Y1 + JAW, JAW_HI + 1.5),
                                                   (PART_Y1 - OVL, JAW_HI + 1.5 + JAW + OVL)])], PART_X0, IX1 + OVL)
    s.box("PCB groove back (lower)", PART_X0, IX1 + OVL, IY1 - JAW, IY1 + OVL, JAW_Z0, JAW_LO)
    s.extrude_x("PCB groove back (upper)", [poly([(IY1 + OVL, JAW_HI), (IY1 - JAW, JAW_HI), (IY1 - JAW, JAW_HI + 1.5),
                                                  (IY1 + OVL, JAW_HI + 1.5 + JAW + OVL)])],
                SUPERMINI_X[1] + 1.5, IX1 + OVL)

    # carrier plate grooves (open front and back) - last, so they cut through everything above
    s.extrude_y("Carrier groove", [groove_profile(GROOVE_X, 0.0)], Y0 - 1.0, Y1 + 1.0, "cut")
    s.mirror("Carrier groove (left)", ["Carrier groove"], "YZ")
    s.print_face((0.0, 0.0, 0.0))                                  # upside down, deck plate on the bed
    start(s, "Base")


# ================================================================ bottom cover
def cover(s: Script):
    """Sliding cover: slides from the left into the dovetail rails, stops against the right wall."""
    x1 = IX1 - COVER_CLR
    yt = IY1 - COVER_CLR
    z0, z1 = -H, COVER_TOP
    s.box("Plate", X0 - 1.0, x1, -yt, yt, z0, z1, "new", body="Bottom cover")
    s.chamfer("Dovetail flanks", [((X0 + x1) / 2, sy * yt, z0) for sy in (-1, 1)], LIP)
    s.extrude_z("Rounded end", [rrect(X0, Y0, X1, Y1, R_OUT)], z0 - 1.0, z1 + 1.0, "intersect")
    s.cylinder("Finger hole", (X0 + 13.0, 0.0, z0 - 1.0), 8.0, COVER_T + 2.0, op="cut")
    s.chamfer("Lead-in chamfer", [(x1, 0.0, z1)], 1.2)     # lifts the shaft retainer when sliding in
    s.print_face((0.0, 30.0, z0))
    start(s, "Bottom cover")


# ==================================================================== platform
def card_pocket() -> Path:
    """ID-1 pocket with finger notches, rotated 90°: long card side along Y."""
    hw, hh, r, nr = CARD_W / 2, CARD_H / 2, CARD_R, NOTCH_R
    p = Path(hw - r, -hh).arc(hw - r, -hh + r, hw, -hh + r)
    p.line(hw, -nr).arc(hw, 0.0, hw, nr)
    p.line(hw, hh - r).arc(hw - r, hh - r, hw - r, hh)
    p.line(-hw + r, hh).arc(-hw + r, hh - r, -hw, hh - r)
    p.line(-hw, nr).arc(-hw, 0.0, -hw, -nr)
    p.line(-hw, -hh + r).arc(-hw + r, -hh + r, -hw + r, -hh)
    return p.mapped(lambda q: (-q[1], q[0]))


def platform(s: Script):
    """Underside at Z = ZP0 (lowest position), bushings point down. Printed upside down."""
    z0, zt = ZP0, ZP0 + PLAT_T
    s.box("Plate", -PLAT, PLAT, -PLAT, PLAT, z0, zt, "new", body="Platform")
    s.fillet("Corner radius", [(x, y, z0 + PLAT_T / 2) for x in (-PLAT, PLAT) for y in (-PLAT, PLAT)], 4.0)
    s.chamfer("Top edge chamfer", [(0.0, -PLAT, zt)], CH_PLAT)
    # bushings: one, patterned 2 x 2
    x = y = COL_POS
    b, h = BUSH_OUT / 2, BUSH_HOLE / 2
    s.extrude_z("Bushing", [rrect(x - b, y - b, x + b, y + b, 3.0)], z0 - BUSH_L, z0 + OVL)
    s.box("Bushing bore", x - h, x + h, y - h, y + h, z0 - BUSH_L - 1.0, zt + 1.0, "cut")
    s.pattern("Bushings", ["Bushing", "Bushing bore"], (-1, 0, 0), 2, 2 * COL_POS, (0, -1, 0), 2, 2 * COL_POS)
    s.chamfer("Bushing chamfer", [(cx, cy - b, z0 - BUSH_L) for cx, cy in COL_XY], BUSH_CH)
    s.chamfer("Bushing lead-in", [(cx + dx, cy + dy, z0 - BUSH_L) for cx, cy in COL_XY
                                  for dx, dy in ((h, 0), (-h, 0), (0, h), (0, -h))], 0.8, tangent_chain=False)
    # card: window through, pocket from the ledge up
    ww, wh = CARD_W / 2 - CARD_LEDGE, CARD_H / 2 - CARD_LEDGE
    s.extrude_z("Card window", [rrect(-wh, -ww, wh, ww, CARD_R)], z0 - 1.0, zt + 1.0, "cut")
    s.extrude_z("Card pocket", [card_pocket()], z0 + LEDGE_T, zt + 1.0, "cut")
    # finger notches go all the way through: no unsupported ceiling over them when printing upside down
    s.cylinder("Finger notch", (0.0, CARD_W / 2, z0 - 1.0), NOTCH_R, PLAT_T + 2.0, op="cut")
    s.mirror("Finger notch (front)", ["Finger notch"], "XZ")
    # side-open dovetail slot for the rack head (45° at the bottom, vertical above), mirrored to the left
    yc, h0 = RACK_YC, RACK_BACK / 2 + DOVE_CLR
    h1 = h0 + RACK_HEAD
    slot = poly([(yc - h0, z0 - 1.0), (yc + h0, z0 - 1.0), (yc + h0, z0), (yc + h1, z0 + RACK_HEAD),
                 (yc + h1, zt + 1.0), (yc - h1, zt + 1.0), (yc - h1, z0 + RACK_HEAD), (yc - h0, z0)])
    s.extrude_x("Rack slot", [slot], RACK_X - RACK_T / 2 - 0.2, PLAT + 1.0, "cut")    # slot end = inner stop
    s.mirror("Rack slot (left)", ["Rack slot"], "YZ")
    # carrier plate grooves on top (through, front to back)
    s.extrude_y("Carrier groove", [groove_profile(GROOVE_X, zt)], -PLAT - 1.0, PLAT + 1.0, "cut")
    s.mirror("Carrier groove (left)", ["Carrier groove"], "YZ")
    s.print_face((0.0, 65.0, zt))
    start(s, "Platform")


# =============================================================== carrier plate
def carrier(s: Script):
    """Smooth, mirror-symmetric carrier plate (underside at Z = 0); two dovetail rails underneath.
    Fits from the front or back, either way up, into the deck plate and onto the platform."""
    w, l = CARR_W / 2, CARR_L / 2
    s.box("Plate", -w, w, -l, l, 0.0, CARR_T, "new", body="Carrier plate")
    s.fillet("Corner radius", [(x, y, CARR_T / 2) for x in (-w, w) for y in (-l, l)], CARR_R)
    s.cylinder("Finger notch", (0.0, -l, -1.0), CARR_GRIP_R, CARR_T + 2.0, op="cut")
    s.mirror("Finger notch (back)", ["Finger notch"], "XZ")
    hn, hw = (G_NECK - 2 * KEY_CLR) / 2, (G_WIDE - 2 * KEY_CLR) / 2
    zb = -G_DEPTH + KEY_CLR
    L = CARR_L / 2 - 1.0                 # rails 1 mm shorter than the plate -> soft insertion
    xc = GROOVE_X
    s.extrude_y("Rail", [poly([(xc - hn, OVL), (xc + hn, OVL), (xc + hn, 0.0), (xc + hw, -FLANK), (xc + hw, zb),
                               (xc - hw, zb), (xc - hw, -FLANK), (xc - hn, 0.0)])], -L, L)
    s.mirror("Rail (left)", ["Rail"], "YZ")
    edges = []
    for x in (-xc, xc):
        for y in (-L, L):
            edges += [(x, y, zb), (x - hw, y, (zb - FLANK) / 2), (x + hw, y, (zb - FLANK) / 2),
                      (x - (hn + hw) / 2, y, -FLANK / 2), (x + (hn + hw) / 2, y, -FLANK / 2)]
    s.chamfer("Rail end chamfer", edges, 0.8, tangent_chain=False)
    # detents: tongue between two slits from the plate end, thinned from below, 45° ridge at its tip
    x0, x1, y0 = DET_X - DET_W / 2, DET_X + DET_W / 2, l - DET_LEN
    s.box("Detent slit (inner)", x0 - DET_SLIT, x0, y0, l + 1.0, -1.0, CARR_T + 1.0, "cut")
    s.box("Detent slit (outer)", x1, x1 + DET_SLIT, y0, l + 1.0, -1.0, CARR_T + 1.0, "cut")
    s.box("Detent tongue", x0, x1, y0 + 1.0, l + 1.0, -1.0, CARR_T - DET_T, "cut")
    y, h, zt = DET_Y, DET_H, CARR_T - DET_T
    s.extrude_x("Detent ridge", [poly([(y, zt + OVL), (y + 2 * h, zt + OVL), (y + 2 * h, 0.0), (y + h, -h), (y, 0.0)])],
                x0, x1)
    s.mirror("Detent (left)", ["Detent slit (inner)", "Detent slit (outer)", "Detent tongue", "Detent ridge"], "YZ")
    s.mirror("Detent (front)", ["Detent slit (inner)", "Detent slit (outer)", "Detent tongue", "Detent ridge",
                                "Detent (left)"], "XZ")
    s.print_face((0.0, 0.0, CARR_T))
    start(s, "Carrier plate")


# ============================================================== shaft retainer
def retainer(s: Script):
    """Flat slide; stands on the bottom cover and blocks the left shaft end."""
    z0, z1 = COVER_TOP + 0.05, SLIDER_TOP - 0.2
    x0, w = IX0 + 0.2, SLIDER_W / 2
    s.box("Slide", x0, x0 + SLIDER_T, -w, w, z0, z1, "new", body="Shaft retainer")
    s.chamfer("Lead-in chamfer", [(x0 + SLIDER_T / 2, sy * w, z0) for sy in (-1, 1)], 1.5)
    # ramp towards the cover's insertion side: the cover lifts the slide even if it has dropped onto the table
    s.chamfer("Cover ramp", [(x0, 0.0, z0)], 2.4, tangent_chain=False)
    s.print_face((x0 + SLIDER_T, 0.0, (z0 + z1) / 2))
    start(s, "Shaft retainer")


# ====================================================================== column
def column(s: Script):
    """Square column at X = Y = 0 (the assembly places it four times); chamfered edges and ends."""
    h, c = COL / 2, COL_CH
    zm = (COL_BOT + COL_TOP) / 2
    s.box("Column", -h, h, -h, h, COL_BOT, COL_TOP, "new", body="Column")
    s.chamfer("Edge chamfer", [(sx * h, sy * h, zm) for sx in (-1, 1) for sy in (-1, 1)], c, tangent_chain=False)
    ends = []
    for z in (COL_BOT, COL_TOP):
        ends += [(h, 0.0, z), (-h, 0.0, z), (0.0, h, z), (0.0, -h, z)]
        ends += [(sx * (h - c / 2), sy * (h - c / 2), z) for sx in (-1, 1) for sy in (-1, 1)]
    s.chamfer("Lead-in", ends, 0.8, tangent_chain=False)
    s.print_face((0.0, -h, zm))
    start(s, "Column")


# ======================================================================== rack
def rack_profile() -> Path:
    """Profile in (device Y, Z) with the platform in its lowest position."""
    p = math.pi * MOD
    tan = math.tan(math.radians(20))
    half_tip = p / 4 - MOD * tan - BACKLASH / 4
    half_root = p / 4 + 1.25 * MOD * tan - BACKLASH / 4
    # head: 45° dovetail; shoulder (carries the platform) below it, the head keeps it from lifting off
    fy0, fy1, ft = RACK_BACK_Y - SHOULDER_W, RACK_TIP_Y + SHOULDER_W, SHOULDER_T
    pts = [(RACK_BACK_Y, U_BOTTOM), (RACK_BACK_Y, -ft - SHOULDER_W), (fy0, -ft), (fy0, 0.0),
           (RACK_BACK_Y, 0.0), (RACK_BACK_Y - RACK_HEAD, RACK_HEAD), (RACK_BACK_Y - RACK_HEAD, PLAT_T),
           (RACK_ROOT_Y + RACK_HEAD, PLAT_T), (RACK_ROOT_Y + RACK_HEAD, RACK_HEAD), (RACK_ROOT_Y, 0.0),
           (fy1, 0.0), (fy1, -ft), (RACK_ROOT_Y, -ft - (fy1 - RACK_ROOT_Y))]
    u = U_TEETH_TOP                     # teeth from top to bottom
    pts.append((RACK_ROOT_Y, u))
    uc = u - p / 2
    while uc - half_root > U_BOTTOM + 0.3:
        pts += [(RACK_ROOT_Y, uc + half_root), (RACK_TIP_Y, uc + half_tip),
                (RACK_TIP_Y, uc - half_tip), (RACK_ROOT_Y, uc - half_root)]
        uc -= p
    pts.append((RACK_ROOT_Y, U_BOTTOM))
    return poly([(v, ZP0 + u) for v, u in pts])


def rack(s: Script):
    """Right rack (the assembly places the same part on the left)."""
    x0 = RACK_X - RACK_T / 2
    s.extrude_x("Rack", [rack_profile()], x0, x0 + RACK_T, "new", body="Rack")
    s.print_face((x0, RACK_YC, ZP0 + U_BOTTOM / 2))
    start(s, "Rack")


# =============================================================== pinion, shaft
def tooth_path(module, z, backlash, pa=20.0, steps=6) -> Path:
    """One involute tooth on the +Y axis of a (Y, Z) sketch centred on the shaft axis."""
    r = module * z / 2
    ra, rf = r + module, r - 1.25 * module
    rb = r * math.cos(math.radians(pa))
    inv = lambda a: math.tan(a) - a
    half = (math.pi * module / 2 - backlash) / (2 * r) + inv(math.acos(rb / r))
    psi = lambda rr: half - inv(math.acos(rb / max(rr, rb)))
    at = lambda rr, a: (rr * math.cos(a), SHAFT_Z + rr * math.sin(a))
    r0 = max(rb, rf)
    flank = [r0 + (ra - r0) * k / steps for k in range(steps + 1)]
    right = [at(rr, -psi(rr)) for rr in flank]
    left = [at(rr, psi(rr)) for rr in reversed(flank)]
    foot = rf - 0.5                                   # 0.5 mm into the root circle
    p = Path(*at(foot, -psi(r0)))
    p.line(*right[0]).spline(right[1:])
    p.arc(0.0, SHAFT_Z, *left[0])                     # tip
    p.spline(left[1:]).line(*at(foot, psi(r0)))
    return p


def pinion(s: Script):
    """Right pinion (the assembly places the same part on the left); D bore with the flat pointing down."""
    x0 = RACK_X - PIN_W / 2
    rf = R_P - 1.25 * MOD
    s.cylinder("Root circle", (x0, 0.0, SHAFT_Z), rf, PIN_W, axis="X", op="new", body="Pinion")
    s.extrude_x("Tooth", [tooth_path(MOD, ZT, BACKLASH)], x0, x0 + PIN_W)
    s.circular_pattern("Teeth", ["Tooth"], (x0, 0.0, SHAFT_Z), (1, 0, 0), ZT)
    s.extrude_x("Shaft bore", [d_shape(0.0, SHAFT_Z, SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR)],
                x0 - 1.0, x0 + PIN_W + 1.0, "cut")
    s.print_face((x0, 0.0, SHAFT_Z + SHAFT_R + 2.0))
    start(s, "Pinion")


def shaft(s: Script):
    s.cylinder("Shaft", (SHAFT_X0, 0.0, SHAFT_Z), SHAFT_R, SHAFT_X1 - SHAFT_X0, axis="X", op="new", body="Shaft")
    s.box("Flat", SHAFT_X0 - 1.0, SHAFT_X1 + 1.0, -SHAFT_R - 1.0, SHAFT_R + 1.0,
          SHAFT_Z - SHAFT_R - 1.0, SHAFT_Z - SHAFT_FLAT, "cut")
    s.print_face(((SHAFT_X0 + SHAFT_X1) / 2, 0.0, SHAFT_Z - SHAFT_FLAT))
    start(s, "Shaft")


def coupling(s: Script):
    """D bore for the printed shaft on the left, double-D bore for the motor shaft on the right."""
    x0, x1 = COUPLING_X0, COUPLING_X1
    s.cylinder("Coupling", (x0, 0.0, SHAFT_Z), COUPLING_D / 2, COUPLING_L, axis="X", op="new", body="Coupling")
    s.extrude_x("Shaft bore", [d_shape(0.0, SHAFT_Z, SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR)], x0 - 1.0,
                x0 + COUPLING_SHAFT_DEPTH, "cut")
    s.extrude_x("Motor bore", [two_flat(0.0, SHAFT_Z, 2.6, 1.6)], x1 - COUPLING_MOTOR_DEPTH, x1 + 1.0, "cut")
    s.print_face((x0, 0.0, SHAFT_Z + 5.5))
    start(s, "Coupling")


# ==================================================================== assembly
def pinion_phase(z_plat: float = ZP0) -> float:
    """Turn of the drive train (degrees about +X) so that the pinions mesh with the racks at z_plat."""
    p = math.pi * MOD
    gap = z_plat + U_TEETH_TOP           # a tooth gap of the rack (top end of the toothing)
    d = (SHAFT_Z - gap) % p
    if d > p / 2:
        d -= p
    return math.degrees(d / R_P)


def assembly(s: Script):
    """Links the part designs (no copies) and relates them with joints.

    Static parts are rigid on the base; the platform slides on "Lift" (0 .. stroke), the drive
    train turns on "Drive", and a rack-and-pinion link couples the two, so driving "Drive" (or
    dragging the platform in the app) moves everything together. Cover, carrier plate and shaft
    retainer sit on slider joints along the way they are inserted.
    """
    def insert(part, name, **kw):
        s.add("component.insert_design", path=f"../designs/{part}.json", name=name, **kw)

    def origin(occ, point, z):
        return {"occurrence": occ, "point": [float(v) for v in point], "z": list(z)}

    def joint(kind, a, b, name, at=None, limits=None):
        prm = {"type": kind, "a": a, "b": b, "name": name}
        if at:
            prm["at"] = at
        if limits:
            prm["limits"] = limits
        s.add("joint.as_built", **prm)

    turn = {"axis": [1, 0, 0], "angle": f"{round(pinion_phase(), 6)} deg", "origin": [0.0, 0.0, SHAFT_Z]}
    insert("01_base", "Base")                                       # first part: grounded
    insert("02_bottom_cover", "Bottom cover")
    insert("09_carrier_plate", "Carrier plate")
    insert("03_platform", "Platform")
    x, y = COL_XY[0]
    insert("04_column", "Column", translate=[x, y, 0.0])
    for x2, y2 in COL_XY[1:]:
        s.add("occurrence.copy", component="Column", translate=[x2 - x, y2 - y, 0.0])
    insert("05_rack", "Rack")
    s.add("occurrence.copy", component="Rack", translate=[-2 * RACK_X, 0.0, 0.0])
    insert("07_shaft", "Shaft", **turn)
    insert("06_pinion", "Pinion", **turn)
    s.add("occurrence.copy", component="Pinion", translate=[-2 * RACK_X, 0.0, 0.0])
    insert("08_coupling", "Coupling", **turn)
    insert("10_shaft_retainer", "Shaft retainer")

    # bought parts (simplified, for the pictures and the bill of materials)
    def bought(name, build):
        s.add("component.create", name=name)
        build()
        s.add("component.activate", component="root")
        s.add("component.metadata.set", component=name, bom_type="purchased")
    s.body = None
    bought("Motor 28BYJ-48", lambda: s.cylinder("Motor body", (XM, 0.0, MOTOR_HOLE_Z), 14.0, MOTOR_L, axis="X",
                                                 op="new", body="Motor"))
    bought("Controller PCB", lambda: (s.box("PCB", PCB_X0, PCB_X1, PCB_Y0, PCB_Y1, PCB_BOT, PCB_TOP, "new",
                                            body="Controller PCB"),
                                      s.box("SuperMini", SUPERMINI_X[0], SUPERMINI_X[1], PCB_Y1 - 22.5, PCB_Y1,
                                            PCB_TOP + 2.5, PCB_TOP + 3.5, "new", body="SuperMini")))
    bought("NFC reader", lambda: s.box("Reader", -40.0, 40.0, -45.0, 45.0, CARR_T, READER_H, "new", body="Reader"))
    for b in ("Motor", "Controller PCB", "SuperMini", "Reader"):
        s.add("appearance.assign", bodies=[b], color=COLORS[b])

    # joints
    for i, (cx, cy) in enumerate(COL_XY, 1):
        joint("rigid", "Base:1", f"Column:{i}", f"Column {i}", origin(f"Column:{i}", (cx, cy, COL_BOT), (0, 0, 1)))
    joint("slider", "Base:1", "Platform:1", "Lift", origin("Base:1", (0, 0, 0), (0, 0, 1)), [[0.0, STROKE]])
    joint("rigid", "Platform:1", "Rack:1", "Rack right")
    joint("rigid", "Platform:1", "Rack:2", "Rack left")
    joint("revolute", "Base:1", "Shaft:1", "Drive", origin("Base:1", (0, 0, SHAFT_Z), (1, 0, 0)),
          [[round(DRIVE_RANGE, 4), 0.0]])
    for occ, name in (("Pinion:1", "Pinion right"), ("Pinion:2", "Pinion left"), ("Coupling:1", "Coupling")):
        joint("rigid", "Shaft:1", occ, name)
    joint("slider", "Base:1", "Bottom cover:1", "Bottom cover", origin("Base:1", (0, 0, -H), (-1, 0, 0)),
          [[0.0, X1 - X0 + 10.0]])
    joint("slider", "Base:1", "Carrier plate:1", "Carrier plate", origin("Base:1", (0, 0, 0), (0, 1, 0)),
          [[-CARR_L - 10.0, CARR_L + 10.0]])
    joint("slider", "Base:1", "Shaft retainer:1", "Shaft retainer",
          origin("Base:1", (IX0, 0, SLIDER_TOP), (0, 0, -1)), [[0.0, SLIDER_TOP - COVER_TOP]])
    joint("rigid", "Base:1", "Motor 28BYJ-48:1", "Motor")
    joint("rigid", "Base:1", "Controller PCB:1", "Controller PCB")
    joint("rigid", "Carrier plate:1", "NFC reader:1", "Reader")
    s.add("joint.rack_pinion", a="Drive", b="Lift", radius=R_P, reverse=True)


# ================================================================ print parts
# name: (builder, quantity, print orientation)
PARTS = {
    "01_base": (base, 1, "upside down, deck plate on the bed"),
    "02_bottom_cover": (cover, 1, "flat, chamfers down"),
    "03_platform": (platform, 1, "upside down, top side on the bed"),
    "04_column": (column, 4, "lying on a side"),
    "05_rack": (rack, 2, "lying, tooth profile on the bed"),
    "06_pinion": (pinion, 2, "flat"),
    "07_shaft": (shaft, 1, "lying on the flat"),
    "08_coupling": (coupling, 1, "upright, motor side up"),
    "09_carrier_plate": (carrier, 1, "upside down, smooth top on the bed"),
    "10_shaft_retainer": (retainer, 1, "flat"),
}
ASSEMBLY = "lifting_platform"

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "scripts")
DESIGNS = os.path.join(HERE, "designs")
PRINT = os.path.normpath(os.path.join(HERE, "..", "print"))
IMAGES = os.path.normpath(os.path.join(HERE, "..", "images"))


def find_cli() -> str | None:
    return os.environ.get("SOLIDCRAFT_CLI") or shutil.which("solidcraft-cli")


def cli(*args, json_out: bool = True):
    """Runs solidcraft-cli and returns its JSON report."""
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, "report.json")
        cmd = [find_cli(), *args] + (["--json-out", out] if json_out else [])
        r = subprocess.run(cmd, capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"solidcraft-cli {' '.join(args[:2])} failed:\n{r.stdout[-3000:]}\n{r.stderr[-3000:]}")
        return json.load(open(out)) if json_out else None


def run_with(script_path, extra, *args):
    """Runs a script with extra commands appended (from a temporary file next to it)."""
    cmds = json.load(open(script_path))["commands"] + extra
    tmp = os.path.join(os.path.dirname(script_path), f".tmp_{os.path.basename(script_path)}")
    with open(tmp, "w") as f:
        json.dump({"commands": cmds}, f)
    try:
        return cli("run", tmp, "--script-relative", *args)
    finally:
        os.unlink(tmp)


def write_scripts() -> dict[str, str]:
    os.makedirs(SCRIPTS, exist_ok=True)
    paths = {}
    for name, (fn, _, _) in list(PARTS.items()) + [(ASSEMBLY, (assembly, 1, ""))]:
        s = Script(name)
        fn(s)
        paths[name] = os.path.join(SCRIPTS, f"{name}.json")
        with open(paths[name], "w") as f:
            f.write(s.json())
    return paths


def build(paths):
    """Part designs + print files, then the assembly design that links them."""
    for sub in ("step", "stl", "3mf"):
        os.makedirs(os.path.join(PRINT, sub), exist_ok=True)
    os.makedirs(DESIGNS, exist_ok=True)
    report = []
    for name in PARTS:
        extra = [{"command": "file.save", "params": {"path": f"../designs/{name}.json", "format": "json"}}]
        extra += [{"command": "file.export", "params": {"path": f"../../print/{ext}/{name}.{ext}",
                                                        "lay_on_print_faces": True, "overwrite": True}}
                  for ext in ("stl", "3mf")]
        rep = run_with(paths[name], extra, "--out", os.path.join(PRINT, "step", f"{name}.step"))
        b = rep["bodies"][0]
        report.append((name, b["volume_mm3"], b["faces"], b.get("closed")))
    extra = [{"command": "file.save", "params": {"path": f"../designs/{ASSEMBLY}.json", "format": "json",
                                                 "linked_bodies": False}}]
    run_with(paths[ASSEMBLY], extra, "--out", os.path.join(PRINT, "step", f"{ASSEMBLY}.step"))
    for f in os.listdir(DESIGNS):              # SolidCraft keeps a backup of every file it overwrites
        if f.endswith(".bak"):
            os.unlink(os.path.join(DESIGNS, f))
    return report


def check_assembly():
    """Sweeps the drive over the full stroke (collision check at every step) and checks the end positions."""
    design = os.path.join(DESIGNS, f"{ASSEMBLY}.json")
    steps = [{"command": "inspect.interference", "params": {}},
             {"command": "joint.sweep", "params": {"joint": "Drive", "from": 0.0, "to": round(DRIVE_RANGE, 4),
                                                   "step": 2.0, "budget_s": 1200}}]
    for frac in (0.5, 1.0):
        steps += [{"command": "joint.drive", "params": {"joint": "Drive", "value": round(DRIVE_RANGE * frac, 4)}},
                  {"command": "joint.list", "params": {"summary": True}},
                  {"command": "inspect.interference", "params": {}}]
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        json.dump({"commands": steps}, f)
    try:
        res = cli("run", f.name, "--in", design, "--results")
    finally:
        os.unlink(f.name)
    ok = True

    # the detent ridges of the carrier plate press 0.3 mm into the base chamfer on purpose (spring preload)
    pre = Y1 - CH_TOP - DET_Y
    detent = 4 * DET_W * (pre * DET_H - pre * pre / 4)

    def hits(r):
        out = []
        for i in r.get("interferences", []):
            if {i["a"], i["b"]} == {"Base", "Carrier plate"} and abs(i["volume_mm3"] - detent) < 0.05:
                continue
            out.append((i["a"], i["b"], round(i["volume_mm3"], 3)))
        return out

    h = hits(res[0])
    print(f"  platform at   0.0 mm: {res[0]['checked']} bodies, {len(h)} interference(s) {h or ''}")
    ok &= not h
    sw = res[1]
    print(f"  sweep 0 -> {STROKE:.0f} mm ({len(sw.get('samples', []))} positions): "
          + ("no collision" if sw.get("stopped_by") is None else f"stopped at {sw['stopped_at']} by {sw['stopped_by']}"))
    print("    parts resting on each other (by design): "
          + ", ".join(f"{a} / {b}" for a, b in sw.get("touching_at_start", [])))
    ok &= sw.get("stopped_by") is None
    print(f"  carrier plate detents: {detent:.2f} mm³ preload against the base chamfer (intended, not counted)")
    for k in range(2):
        jl, it = res[3 + 3 * k], res[4 + 3 * k]
        lift = next(j["values"][0]["value"] for j in jl["joints"] if j["name"] == "Lift")
        h = hits(it)
        print(f"  platform at {lift:5.1f} mm: {it['checked']} bodies, {len(h)} interference(s) {h or ''}")
        ok &= not h
    return ok


def render_images():
    os.makedirs(os.path.join(IMAGES, "parts"), exist_ok=True)
    design = os.path.join(DESIGNS, f"{ASSEMBLY}.json")
    common = ["--width", "1400", "--height", "1000", "--no-grid", "--no-axes", "--quality", "fine"]
    mid = [{"command": "joint.drive", "params": {"joint": "Drive", "value": round(DRIVE_RANGE / 2, 4)}}]
    cover_out = mid + [{"command": "joint.drive", "params": {"joint": "Bottom cover", "value": 120.0}}]
    shots = {
        "assembly.png": (mid, ["--view", "iso"]),
        "section_front.png": (mid, ["--section", "y=0,flip", "--view", "front"]),
        "inside_from_below.png": (cover_out, ["--camera", json.dumps(
            {"target": [-10, 0, -44], "yaw": -2.2, "pitch": -0.6, "distance": 470})]),
    }
    for fname, (cmds, extra) in shots.items():
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump({"commands": cmds}, f)
        try:
            cli("snapshot", f.name, "--in", design, "--out", os.path.join(IMAGES, fname), *common, *extra,
                json_out=False)
        finally:
            os.unlink(f.name)
    tiles = []
    for name in PARTS:
        out = os.path.join(IMAGES, "parts", f"{name}.png")
        cli("snapshot", os.path.join(DESIGNS, f"{name}.json"), "--out", out, "--view", "iso", "--width", "700",
            "--height", "520", "--no-grid", "--no-axes", "--quality", "fine", json_out=False)
        tiles.append((name, out))
    try:                         # optional: one sheet with all parts (needs Pillow)
        from PIL import Image, ImageDraw, ImageFont
    except ImportError:
        return
    w, h = 700, 520
    sheet = Image.new("RGB", (2 * w, h * ((len(tiles) + 1) // 2)), "white")
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 26)
    except OSError:
        font = ImageFont.load_default()
    for i, (name, f) in enumerate(tiles):
        img = Image.open(f).convert("RGB")
        ImageDraw.Draw(img).text((16, 12), f"{name}  ({PARTS[name][1]}x)", fill=(30, 30, 30), font=font)
        sheet.paste(img, ((i % 2) * w, (i // 2) * h))
    sheet.save(os.path.join(IMAGES, "print_parts.png"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="sweep the drive over the stroke and check collisions")
    ap.add_argument("--images", action="store_true", help="render the pictures in ../images")
    ap.add_argument("--scripts-only", action="store_true", help="only write the SolidCraft scripts")
    args = ap.parse_args()

    paths = write_scripts()
    print(f"SolidCraft scripts written to {SCRIPTS}")
    if args.scripts_only:
        return 0
    if not find_cli():
        print("solidcraft-cli not found (set SOLIDCRAFT_CLI or add it to PATH)")
        return 1
    for name, vol, faces, closed in build(paths):
        qty, orient = PARTS[name][1:]
        print(f"  {name:18s} {qty}x  {vol / 1000:8.2f} cm³  {faces:4d} faces  closed={closed}  ({orient})")
    print(f"designs written to {DESIGNS}, print files to {PRINT}")
    ok = True
    if args.check:
        ok = check_assembly()
    if args.images:
        render_images()
        print(f"images written to {IMAGES}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
