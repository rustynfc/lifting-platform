"""Lifting Platform - parametric model of all printed parts, built with SolidCraft.

SPDX-License-Identifier: CERN-OHL-P-2.0

This script writes one SolidCraft command script per part (scripts/*.json) plus an assembly
script, and - if `solidcraft-cli` is installed - runs them to export the print files:

    python lifting_platform.py            -> scripts/*.json, ../print/{step,stl,3mf}/*
    python lifting_platform.py --check    -> additionally builds the assembly and checks interferences
    python lifting_platform.py --designs  -> additionally saves designs/*.sc to open in the SolidCraft app

Only the Python standard library is needed; SolidCraft (https://solidcraft.io) does the modelling.
The JSON scripts can also be run or opened on their own: `solidcraft-cli run scripts/03_platform.json`.

Assembly ("device") coordinates: mm, Z up, Z = 0 is the top face of the deck plate (where the
reader antenna sits), centre of the antenna area at X = Y = 0. Front = -Y, back = +Y (USB-C),
right = +X (motor). Every part is modelled in its assembly position; a marked print face lays
it into its print orientation for STL/3MF export, STEP files keep the assembly position.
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

from sc import Path, Script, circle, d_shape, poly, rect, rrect, sq, teardrop, two_flat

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
SOCK_HOLE = 10.25         # press fit of the column in the boss
BUSH_OUT = 20.0
BUSH_HOLE = 10.5          # sliding clearance 0.25 per side
BUSH_L = 26.0             # bushings point down and dip into cups in the deck plate
CUP_CLR = 0.3             # clearance of the bushing in the cup, per side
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
XM = 97.0                 # motor flange face (motor to the right of it)
BRACKET_T = 3.0
MOTOR_HOLE_Y, MOTOR_HOLE_Z = 17.5, SHAFT_Z - 8.0   # mounting tab holes, 35 mm apart
MOTOR_SHAFT_OUT = 11.5    # shaft protrusion from the flange (collar 1.5 + shaft 10)
COUPLING_L, COUPLING_D = 18.0, 14.0

# Carrier plate for the reader (slides in from front or back, dovetail rails underneath)
CARR_W = 94.0             # width (passes between the column cups)
CARR_L = 150.0            # length = housing depth -> flush front and back, symmetric
CARR_GRIP_R = 6.0         # finger notch centred on both short sides
CARR_T = 3.0
CARR_R = 8.0
GROOVE_X = 40.0           # groove centre at X = ±40
G_NECK, G_WIDE = 6.0, 11.0  # groove width at the surface / bottom (45° flanks, 2.5 high)
G_DEPTH = 4.0             # groove depth (flank 2.5 + straight bottom 1.5)
G_RIB_W, G_RIB_H = 14.0, 5.0   # reinforcing rib below each groove in the deck plate
KEY_CLR = 0.2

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
U_TEETH_TOP = -(ZP0 - SHAFT_Z) + 4.0       # teeth start here (4 mm reserve at the bottom)
U_BOTTOM = -(ZP0 + STROKE - SHAFT_Z) - 4.0    # and end here (4 mm reserve at the top)
RACK_L = -U_BOTTOM
H = RACK_L - ZP0 + COVER_T + 1.5           # base height grows with the stroke
PCB_BOT = -H + 7.0                         # PCB 7 mm above the table
USB_Z0, USB_Z1 = PCB_BOT + 0.5, PCB_BOT + 10.5
COL_TOP = ZP0 + STROKE + PLAT_T - 0.5         # top: flush with the platform in the highest position
CUP_IN = BUSH_OUT + 2 * CUP_CLR            # cup opening
CUP_FLOOR_Z = ZP0 - BUSH_L                 # cup floor = hard stop (bushings rest on it)
COL_BOT = CUP_FLOOR_Z - CUP_FLOOR - BOSS_H
COUPLING_X1 = XM - BRACKET_T - 0.5
COUPLING_X0 = COUPLING_X1 - COUPLING_L
SLIDER_T, SLIDER_W = 2.8, 20.0           # shaft retainer slide (inside, left)
SLIDER_SLOT = SLIDER_T + 0.4             # slot width of the guide (X)
SLIDER_TOP = -10.2                       # top edge of the slide = upper stop
SHAFT_X0 = IX0 + SLIDER_SLOT + 0.2       # left shaft end 0.2 mm before the guide
SHAFT_X1 = COUPLING_X0 + 9.0             # 0.5 mm before the bottom of the coupling bore

# Sanity checks
assert R_P + MOD < -SHAFT_Z - TOP_T - 1.0, "pinion hits the deck plate"
assert ZP0 - RACK_L > -H + COVER_T + 1.0, "rack hits the cover in the lowest position"
assert COL_BOT > -H + 20.0, "column bosses reach too deep"
assert -H + 2.5 + 1.0 < PCB_BOT - 2.0, "PCB groove hits the cover"
assert COUPLING_X0 > RACK_X + PIN_W / 2 + 1.0, "coupling collides with the pinion"
assert XM + 19.0 <= IX1, "motor does not fit into the base"
assert COL_TOP >= ZP0 + STROKE, "columns too short for the stroke"
assert COL_POS - CUP_IN / 2 - CUP_CH > CARR_W / 2 + 1.0, "carrier plate does not pass between the cups"
assert GROOVE_X + G_WIDE / 2 < COL_POS - CUP_IN / 2 - 2.0, "groove cuts into the cups"
assert GROOVE_X - G_WIDE / 2 > CARD_H / 2 + 2.0, "groove cuts into the card pocket"
assert PLAT_T - G_DEPTH >= LEDGE_T + 1.0, "platform too thin for the grooves"



# ===================================================================== helpers
DOWN = (0.0, -1.0)   # teardrop tip towards device -Z = print "up" for the upside-down printed base
COL_XY = [(sx * COL_POS, sy * COL_POS) for sx in (-1, 1) for sy in (-1, 1)]
SLOT_CLR = 0.5

# Rails: cover and PCB slide in from the left, no snap hooks
COVER_TOP = -H + COVER_T          # top edge of the cover
LIP = 1.5                         # dovetail flank (45°) at the bottom of the front/back wall
LEDGE_Z = COVER_TOP + 0.2         # lower edge of the retaining ledge above the cover
PCB_TOP = PCB_BOT + PCB_T
JAW = 2.5                         # width of the groove jaws (PCB engages 2 mm)
JAW_Z0 = PCB_BOT - 2.0            # lower edge of the lower jaw
JAW_LO = PCB_BOT - 0.1            # groove: 0.1 mm clearance below ...
JAW_HI = PCB_TOP + 0.1            # ... and above the PCB
PART_X0 = PCB_X0 - 5.5            # left end of the partition and grooves (insertion side)
PART_Y1 = PCB_Y0 - 0.5            # front groove bottom = back of the partition
PART_Y0 = PART_Y1 - 2.0
CABLE_WIN = (80.0, 95.0, -40.0, -30.0)   # cable passage motor -> PCB
COL_CH = 1.0                      # chamfer on the long edges of the column
FLANK = (G_WIDE - G_NECK) / 2     # height of the 45° dovetail flank


def rack_slot(sx):
    return rect(sx * RACK_X - RACK_T / 2 - SLOT_CLR, RACK_BACK_Y - SLOT_CLR,
                sx * RACK_X + RACK_T / 2 + SLOT_CLR, RACK_TIP_Y + SLOT_CLR)


def groove_profile(xc, z_top):
    """Dovetail groove (profile in X, Z) below a surface at z_top, 1 mm overshoot above it."""
    n, w = G_NECK / 2, G_WIDE / 2
    return poly([(xc - n, z_top + 1.0), (xc - n, z_top), (xc - w, z_top - FLANK), (xc - w, z_top - G_DEPTH),
                 (xc + w, z_top - G_DEPTH), (xc + w, z_top - FLANK), (xc + n, z_top), (xc + n, z_top + 1.0)])


# ======================================================================== base
def jaws(s, face, d, x0, x1, upper=True, lower=True):
    """C-groove (profile in Y, Z) along X. face = groove bottom (Y), d = +1/-1 towards the PCB."""
    if lower:
        s.prism_x([poly([(face - d * OVL, JAW_Z0), (face + d * JAW, JAW_Z0),
                         (face + d * JAW, JAW_LO), (face - d * OVL, JAW_LO)])], x0, x1)
    if upper:   # with a 45° chamfer above -> no support needed upside down
        s.prism_x([poly([(face - d * OVL, JAW_HI), (face + d * JAW, JAW_HI), (face + d * JAW, JAW_HI + 1.5),
                         (face - d * OVL, JAW_HI + 1.5 + JAW + OVL)])], x0, x1)


def cover_rail(s, face, d):
    """Dovetail lip at the bottom + retaining ledge above it on the front/back wall (profile Y, Z)."""
    lip = poly([(face - d * OVL, -H), (face + d * LIP, -H), (face - d * OVL, -H + LIP + OVL)])
    ledge = poly([(face - d * OVL, LEDGE_Z), (face + d * LIP, LEDGE_Z), (face + d * LIP, LEDGE_Z + 0.5),
                  (face - d * OVL, LEDGE_Z + 0.5 + LIP + OVL)])
    s.prism_x([lip], X0 + R_OUT, IX1 + OVL)
    s.prism_x([ledge], X0 + R_OUT, IX1 + OVL)


def bearing_pair(s, sx):
    """Two bearing cheeks directly left and right of a pinion, joined into a frame by a web
    below. They guide the pinion axially; the rack runs between them."""
    zt = -TOP_T + OVL
    zb = SHAFT_Z
    z_bot = SHAFT_Z - R_P - MOD - 4.5          # lower edge of the web
    prof = poly([(20.0, zt), (11.0, zb), (11.0, z_bot), (-9.0, z_bot), (-11.0, zb - 11.0),
                 (-11.0, zb), (-20.0, zt)])
    hole = teardrop(0.0, zb, SHAFT_R + 0.25, DOWN)
    xc = sx * RACK_X
    x_in0, x_in1 = xc - sx * (PIN_W / 2 + PIN_GAP + CHEEK_T), xc - sx * (PIN_W / 2 + PIN_GAP)
    x_out0, x_out1 = xc + sx * (PIN_W / 2 + PIN_GAP), xc + sx * (PIN_W / 2 + PIN_GAP + CHEEK_T)
    for a, b in ((x_in0, x_in1), (x_out0, x_out1)):
        s.prism_x([prof, hole], min(a, b), max(a, b))
    # web below the pinion (passing in front of the rack, Y >= -9)
    lo, hi = min(x_in0, x_out1), max(x_in0, x_out1)
    s.box(lo + 0.5, hi - 0.5, -9.0, 11.0, z_bot, z_bot + 3.5)
    # 45° gussets to the deck plate, each on the side facing away from the pinion
    for face, d in ((x_in0, -sx), (x_out1, sx)):
        s.prism_y([poly([(face - d * OVL, zt), (face + d * 7.0, zt), (face - d * OVL, zt - 7.0)])], -14.0, 14.0)


def base(s: Script):
    B = "Base"
    zt = -TOP_T + OVL
    # outer shell: rounded outline from the table up to the deck top, hollowed out below the deck
    s.prism_z([rrect(X0, Y0, X1, Y1, R_OUT)], -H, 0.0, "new", body=B)
    s.box(IX0, IX1, IY0, IY1, -H - 1.0, -TOP_T, "cut")
    s.chamfer([(0.0, Y0, 0.0)], CH_TOP)                                   # top outer edge
    # cover track: the left wall ends above the cover
    s.box(X0 - 1.0, IX0, IY0, IY1, -H - 1.0, LEDGE_Z, "cut")
    # reinforcing ribs below the carrier plate grooves
    for xc in (-GROOVE_X, GROOVE_X):
        s.box(xc - G_RIB_W / 2, xc + G_RIB_W / 2, IY0 - OVL, IY1 + OVL, -TOP_T - G_RIB_H, zt)
    # cups for the bushings (floor = hard stop) and column bosses below
    co, ci = CUP_IN / 2 + CUP_WALL, CUP_IN / 2
    for x, y in COL_XY:
        s.prism_z([rrect(x - co, y - co, x + co, y + co, 3.3 + CUP_WALL)], CUP_FLOOR_Z - CUP_FLOOR, zt)
        s.prism_z([sq(x, y, BOSS)], COL_BOT, CUP_FLOOR_Z - CUP_FLOOR + OVL)
    for x, y in COL_XY:
        s.prism_z([rrect(x - ci, y - ci, x + ci, y + ci, 3.3)], CUP_FLOOR_Z, 1.0, "cut")
        s.prism_z([sq(x, y, SOCK_HOLE)], COL_BOT - 1.0, CUP_FLOOR_Z + 0.5, "cut")
    s.chamfer([(x, y - ci, 0.0) for x, y in COL_XY], CUP_CH)               # lead-in of the cups
    # slots for the racks
    for sx in (-1, 1):
        s.prism_z([rack_slot(sx)], -TOP_T - 1.0, 1.0, "cut")
    # walls: shaft hole (left) and USB-C cut-out (back)
    s.prism_x([teardrop(0.0, SHAFT_Z, SHAFT_R + 0.25, DOWN)], X0 - 1.0, IX0 + 0.01, "cut")
    usb_c = sum(SUPERMINI_X) / 2
    s.prism_y([rrect(usb_c - USB_W / 2, USB_Z0, usb_c + USB_W / 2, USB_Z1, 2.5)], IY1 - 1.0, Y1 + 1.0, "cut")
    # rails for the bottom cover
    cover_rail(s, IY0, +1)
    cover_rail(s, IY1, -1)
    # bearing frames (two cheeks each) left and right of the pinions
    for sx in (-1, 1):
        bearing_pair(s, sx)
    # motor bracket (plate with shaft and screw holes) + 4 ribs
    s.prism_x([rect(-25.0, MOTOR_HOLE_Z - 8.0, 25.0, zt),
               teardrop(0.0, SHAFT_Z, 5.0, DOWN),
               teardrop(-MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7, DOWN),
               teardrop(MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7, DOWN)], XM - BRACKET_T, XM)
    rib = poly([(XM - BRACKET_T + OVL, zt), (XM - BRACKET_T - 11.0, zt), (XM - BRACKET_T + OVL, MOTOR_HOLE_Z - 6.0)])
    for y in (-25.0, -12.5, 9.5, 22.0):
        s.prism_y([rib], y, y + 3.0)
    # guide for the shaft retainer (inside of the left wall): side rails with lips + upper stop
    xs0, xs1, lip = IX0 - OVL, IX0 + SLIDER_SLOT, 1.2
    for sy in (-1, 1):
        y_in, y_out = SLIDER_W / 2 + 0.4, SLIDER_W / 2 + 3.4
        a, b = sorted((sy * y_in, sy * y_out))
        s.box(xs0, xs1 + lip, a, b, LEDGE_Z, zt)                       # side rail
        a, b = sorted((sy * (SLIDER_W / 2 - 2.5), sy * y_in + sy * OVL))
        s.box(xs1, xs1 + lip, a, b, LEDGE_Z, zt)                       # lip in front of the slide
    s.box(xs0, xs1 + lip, -(SLIDER_W / 2 + 3.4), SLIDER_W / 2 + 3.4, SLIDER_TOP, zt)   # upper stop
    # PCB guide: front partition (with cable passage) + C-grooves front and back
    cx0, cx1, cz0, cz1 = CABLE_WIN
    s.prism_y([rect(PART_X0, JAW_Z0, IX1 + OVL, zt), rect(cx0, cz0, cx1, cz1)], PART_Y0, PART_Y1)
    jaws(s, PART_Y1, +1, PART_X0, IX1 + OVL)
    jaws(s, IY1, -1, PART_X0, IX1 + OVL, upper=False)
    jaws(s, IY1, -1, SUPERMINI_X[1] + 1.5, IX1 + OVL, lower=False)
    # carrier plate grooves (open front and back) - last, so they cut through everything above
    for xc in (-GROOVE_X, GROOVE_X):
        s.prism_y([groove_profile(xc, 0.0)], Y0 - 1.0, Y1 + 1.0, "cut")
    s.add("body.print_face", body=B, point=[0.0, 0.0, 0.0])               # upside down, deck on the bed
    return B


# ================================================================ bottom cover
def cover(s: Script):
    """Sliding cover: slides from the left into the dovetail rails, stops against the right wall.
    The left end is flush with the rounded outer contour."""
    B = "Cover"
    x1 = IX1 - COVER_CLR
    yb = IY1 - COVER_CLR - LIP          # half width at the bottom (at the 45° flank)
    yt = IY1 - COVER_CLR                # half width at the top
    z0, z1 = -H, COVER_TOP
    s.prism_x([poly([(-yb, z0), (yb, z0), (yt, z0 + LIP), (yt, z1), (-yt, z1), (-yt, z0 + LIP)])],
              X0 - 1.0, x1, "new", body=B)
    s.prism_z([rrect(X0, Y0, X1, Y1, R_OUT)], z0 - 1.0, z1 + 1.0, "intersect")   # rounded left end
    s.prism_z([circle(X0 + 13.0, 0.0, 8.0)], z0 - 1.0, z1 + 1.0, "cut")          # finger hole
    s.chamfer([(x1, 0.0, z1)], 1.2)     # chamfer at the front top edge: lifts the retainer slide
    s.add("body.print_face", body=B, point=[0.0, 30.0, z0])
    return B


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


def platform(s: Script, z0: float = ZP0, body: str = "Platform"):
    """Underside at Z = z0, bushings point down. Printed upside down (top side on the bed)."""
    B = body
    zt = z0 + PLAT_T
    s.prism_z([rrect(-PLAT, -PLAT, PLAT, PLAT, 4.0)], z0, zt, "new", body=B)
    s.chamfer([(0.0, -PLAT, zt)], CH_PLAT)
    b = BUSH_OUT / 2
    for x, y in COL_XY:
        s.prism_z([rrect(x - b, y - b, x + b, y + b, 3.0)], z0 - BUSH_L, z0 + OVL)
    for x, y in COL_XY:
        s.prism_z([sq(x, y, BUSH_HOLE)], z0 - BUSH_L - 1.0, zt + 1.0, "cut")
    # lower bushing end: 45° chamfer outside, lead-in for the column inside
    s.chamfer([(x, y - b, z0 - BUSH_L) for x, y in COL_XY], BUSH_CH)
    h = BUSH_HOLE / 2
    s.chamfer([(x + dx, y + dy, z0 - BUSH_L) for x, y in COL_XY
               for dx, dy in ((h, 0), (-h, 0), (0, h), (0, -h))], 0.8, tangent_chain=False)
    # card: window through, pocket from the ledge up
    ww, wh = CARD_W / 2 - CARD_LEDGE, CARD_H / 2 - CARD_LEDGE
    s.prism_z([rrect(-wh, -ww, wh, ww, CARD_R)], z0 - 1.0, zt + 1.0, "cut")
    s.prism_z([card_pocket()], z0 + LEDGE_T, zt + 1.0, "cut")
    # side-open dovetail slots for the rack heads (45° at the bottom, vertical above)
    yc = RACK_YC
    h0 = RACK_BACK / 2 + DOVE_CLR
    h1 = h0 + RACK_HEAD
    slot = poly([(yc - h0, z0 - 1.0), (yc + h0, z0 - 1.0), (yc + h0, z0), (yc + h1, z0 + RACK_HEAD),
                 (yc + h1, zt + 1.0), (yc - h1, zt + 1.0), (yc - h1, z0 + RACK_HEAD), (yc - h0, z0)])
    x_in = RACK_X - RACK_T / 2 - 0.2                 # slot end = inner stop
    s.prism_x([slot], x_in, PLAT + 1.0, "cut")
    s.prism_x([slot], -PLAT - 1.0, -x_in, "cut")
    # carrier plate grooves on top (through, front to back)
    for xc in (-GROOVE_X, GROOVE_X):
        s.prism_y([groove_profile(xc, zt)], -PLAT - 1.0, PLAT + 1.0, "cut")
    s.add("body.print_face", body=B, point=[0.0, 65.0, zt])
    return B


# =============================================================== carrier plate
def carrier_outline() -> Path:
    """94 x 150, R8 corners, a finger notch centred on both short sides - mirror-symmetric."""
    w, l, r, g = CARR_W / 2, CARR_L / 2, CARR_R, CARR_GRIP_R
    p = Path(-g, -l).arc(0.0, -l, g, -l, cw=True)                  # finger notch front
    p.line(w - r, -l).arc(w - r, -l + r, w, -l + r)
    p.line(w, l - r).arc(w - r, l - r, w - r, l)
    p.line(g, l).arc(0.0, l, -g, l, cw=True)                        # finger notch rear
    p.line(-w + r, l).arc(-w + r, l - r, -w, l - r)
    p.line(-w, -l + r).arc(-w + r, -l + r, -w + r, -l)
    return p


def carrier(s: Script, z0: float = 0.0, body: str = "Carrier"):
    """Smooth, mirror-symmetric carrier plate; two through dovetail rails underneath.
    Fits from the front or back, either way up, into the deck plate and onto the platform."""
    B = body
    s.prism_z([carrier_outline()], z0, z0 + CARR_T, "new", body=B)
    hn, hw = (G_NECK - 2 * KEY_CLR) / 2, (G_WIDE - 2 * KEY_CLR) / 2
    zb = z0 - G_DEPTH + KEY_CLR
    L = CARR_L / 2 - 1.0                 # rails 1 mm shorter than the plate -> soft insertion
    for xc in (-GROOVE_X, GROOVE_X):
        s.prism_y([poly([(xc - hn, z0 + OVL), (xc + hn, z0 + OVL), (xc + hn, z0), (xc + hw, z0 - FLANK),
                         (xc + hw, zb), (xc - hw, zb), (xc - hw, z0 - FLANK), (xc - hn, z0)])], -L, L)
    # chamfered rail ends
    edges = []
    for xc in (-GROOVE_X, GROOVE_X):
        for y in (-L, L):
            edges += [(xc, y, zb), (xc - hw, y, (zb + z0 - FLANK) / 2), (xc + hw, y, (zb + z0 - FLANK) / 2),
                      (xc - (hn + hw) / 2, y, z0 - FLANK / 2), (xc + (hn + hw) / 2, y, z0 - FLANK / 2)]
    s.chamfer(edges, 0.8, tangent_chain=False)
    s.add("body.print_face", body=B, point=[0.0, 0.0, z0 + CARR_T])
    return B


# ============================================================== shaft retainer
def retainer(s: Script):
    """Flat slide; stands on the bottom cover and blocks the left shaft end."""
    B = "Retainer"
    z0, z1 = COVER_TOP + 0.05, SLIDER_TOP - 0.2
    w = SLIDER_W / 2
    s.prism_x([poly([(-w + 1.5, z0), (w - 1.5, z0), (w, z0 + 1.5), (w, z1), (-w, z1), (-w, z0 + 1.5)])],
              IX0 + 0.2, IX0 + 0.2 + SLIDER_T, "new", body=B)
    s.add("body.print_face", body=B, point=[IX0 + 0.2 + SLIDER_T, 0.0, (z0 + z1) / 2])
    return B


# ====================================================================== column
def column(s: Script, x: float = 0.0, y: float = 0.0, body: str = "Column"):
    """Square column, long edges chamfered, both ends with a lead-in taper."""
    B = body
    h, c = COL / 2, COL_CH
    s.box(x - h, x + h, y - h, y + h, COL_BOT, COL_TOP, "new", body=B)
    zm = (COL_BOT + COL_TOP) / 2
    s.chamfer([(x + sx * h, y + sy * h, zm) for sx in (-1, 1) for sy in (-1, 1)], c, tangent_chain=False)
    ends = []
    for z in (COL_BOT, COL_TOP):
        ends += [(x + h, y, z), (x - h, y, z), (x, y + h, z), (x, y - h, z)]
        ends += [(x + sx * (h - c / 2), y + sy * (h - c / 2), z) for sx in (-1, 1) for sy in (-1, 1)]
    s.chamfer(ends, 0.8, tangent_chain=False)
    s.add("body.print_face", body=B, point=[x, y - h, zm])
    return B


# ======================================================================== rack
def rack_profile(z0: float) -> Path:
    """Profile in (device Y, Z) for a platform underside at z0."""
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
    return poly([(v, z0 + u) for v, u in pts])


def rack(s: Script, sx: int = 1, z0: float = ZP0, body: str = "Rack"):
    B = body
    x0 = sx * RACK_X - RACK_T / 2
    s.prism_x([rack_profile(z0)], x0, x0 + RACK_T, "new", body=B)
    s.add("body.print_face", body=B, point=[x0, RACK_YC, z0 + U_BOTTOM / 2])
    return B


# =============================================================== pinion, shaft
def gear_path(cx, cy, module, z, backlash, pa=20.0, steps=6) -> Path:
    """Involute spur gear outline: spline flanks, tip arcs, radial root lines and root arcs."""
    r = module * z / 2
    ra, rf = r + module, r - 1.25 * module
    rb = r * math.cos(math.radians(pa))
    inv = lambda a: math.tan(a) - a
    half = (math.pi * module / 2 - backlash) / (2 * r) + inv(math.acos(rb / r))
    psi = lambda rr: half - inv(math.acos(rb / max(rr, rb)))
    at = lambda rr, a: (cx + rr * math.cos(a), cy + rr * math.sin(a))
    r0 = max(rb, rf)
    flank = [r0 + (ra - r0) * k / steps for k in range(steps + 1)]
    cmds = []
    pitch = 2 * math.pi / z
    for i in range(z):
        c = pitch * i
        right = [at(rr, c - psi(rr)) for rr in flank]
        left = [at(rr, c + psi(rr)) for rr in reversed(flank)]
        if rf < rb:
            cmds.append(("L", [at(rf, c - psi(rb)), right[0]]))
        cmds.append(("S", right))
        cmds.append(("A", right[-1], left[0]))
        cmds.append(("S", left))
        if rf < rb:
            cmds.append(("L", [left[-1], at(rf, c + psi(rb))]))
            nxt = at(rf, c + pitch - psi(rb))
            cmds.append(("A", at(rf, c + psi(rb)), nxt))
    return GearPath(cx, cy, cmds)


class GearPath:
    """Pre-built sketch commands (splines need their own command, so not a plain Path)."""

    def __init__(self, cx, cy, cmds):
        self.cx, self.cy, self.cmds = cx, cy, cmds

    def commands(self):
        from sc import p2
        out = []
        for c in self.cmds:
            if c[0] == "L":
                out.append({"command": "sketch.line", "params": {"points": [p2(q) for q in c[1]]}})
            elif c[0] == "S":
                out.append({"command": "sketch.spline.fit_point", "params": {"points": [p2(q) for q in c[1]]}})
            else:
                out.append({"command": "sketch.arc.center_point",
                            "params": {"center": p2((self.cx, self.cy)), "start": p2(c[1]), "end": p2(c[2])}})
        return out


def pinion(s: Script, sx: int = 1, body: str = "Pinion"):
    """Spur gear on the shaft axis; D bore (flat pointing down, like the shaft)."""
    B = body
    x0 = sx * RACK_X - PIN_W / 2
    s.prism_x([gear_path(0.0, SHAFT_Z, MOD, ZT, BACKLASH),
               d_shape(0.0, SHAFT_Z, SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR)], x0, x0 + PIN_W, "new", body=B)
    s.add("body.print_face", body=B, point=[x0, 0.0, SHAFT_Z + SHAFT_R + 2.0])
    return B


def shaft(s: Script):
    B = "Shaft"
    s.prism_x([d_shape(0.0, SHAFT_Z, SHAFT_R, SHAFT_FLAT)], SHAFT_X0, SHAFT_X1, "new", body=B)
    s.add("body.print_face", body=B, point=[(SHAFT_X0 + SHAFT_X1) / 2, 0.0, SHAFT_Z - SHAFT_FLAT])
    return B


def coupling(s: Script):
    """Shaft side 9.5 deep (shaft sits 8 mm in it -> 1.5 mm axial play), motor side 7 deep."""
    B = "Coupling"
    x0, x1 = COUPLING_X0, COUPLING_X1
    s.prism_x([circle(0.0, SHAFT_Z, COUPLING_D / 2)], x0, x1, "new", body=B)
    s.prism_x([d_shape(0.0, SHAFT_Z, SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR)], x0 - 1.0, x0 + 9.5, "cut")
    s.prism_x([two_flat(0.0, SHAFT_Z, 2.6, 1.6)], x0 + 11.0, x1 + 1.0, "cut")
    s.add("body.print_face", body=B, point=[x0, 0.0, SHAFT_Z + 5.5])
    return B


# ==================================================================== assembly
def pinion_phase(z_plat: float) -> float:
    """Rotation of the pinions (degrees about +X) so that they mesh with the racks at z_plat."""
    p = math.pi * MOD
    gap = z_plat + U_TEETH_TOP           # a tooth gap of the rack (top end of the toothing)
    d = (SHAFT_Z - gap) % p
    if d > p / 2:
        d -= p
    return math.degrees(d / R_P)


def assembly(s: Script, z_plat: float = ZP0, dummies: bool = True, with_cover: bool = True):
    """All parts in assembly position (for previews and interference checks)."""
    base(s)
    if with_cover:
        cover(s)
    carrier(s, 0.0, "Carrier")
    platform(s, z_plat)
    for i, (x, y) in enumerate(COL_XY):
        column(s, x, y, f"Column_{i + 1}")
    for sx, side in ((-1, "L"), (1, "R")):
        rack(s, sx, z_plat, f"Rack_{side}")
        pinion(s, sx, f"Pinion_{side}")
    shaft(s)
    coupling(s)
    # turn the drive train (pinions, shaft, coupling) so the pinions mesh with the racks
    s.rotate(["Pinion_L", "Pinion_R", "Shaft", "Coupling"], (1, 0, 0), (0.0, 0.0, SHAFT_Z), pinion_phase(z_plat))
    retainer(s)
    if dummies:          # bought parts, for the pictures only
        s.prism_x([circle(0.0, MOTOR_HOLE_Z, 14.0)], XM, XM + 19.0, "new", body="Motor")
        s.box(PCB_X0, PCB_X1, PCB_Y0, PCB_Y1, PCB_BOT, PCB_TOP, "new", body="PCB")
        s.box(SUPERMINI_X[0], SUPERMINI_X[1], PCB_Y1 - 22.5, PCB_Y1, PCB_TOP + 2.5, PCB_TOP + 3.5, "new",
              body="SuperMini")
        s.box(-40.0, 40.0, -45.0, 45.0, CARR_T, READER_H, "new", body="Reader")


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

COLORS = {
    "Base": "#c9c7be", "Cover": "#8f8d86", "Platform": "#5dcaa5", "Column": "#e2e0d8", "Rack": "#1d9e75",
    "Pinion": "#ef9f27", "Shaft": "#ba7517", "Coupling": "#fac775", "Carrier": "#f5c4b3",
    "Retainer": "#afa9ec", "Motor": "#85b7eb", "PCB": "#97c459", "SuperMini": "#7f77dd", "Reader": "#378add",
}

HERE = os.path.dirname(os.path.abspath(__file__))
SCRIPTS = os.path.join(HERE, "scripts")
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


def write_scripts() -> dict[str, str]:
    os.makedirs(SCRIPTS, exist_ok=True)
    paths = {}
    for name, (fn, _, _) in PARTS.items():
        s = Script(name)
        fn(s)
        paths[name] = os.path.join(SCRIPTS, f"{name}.json")
        with open(paths[name], "w") as f:
            f.write(s.json())
    s = Script("assembly")
    assembly(s, ZP0 + STROKE / 2)
    paths["assembly"] = os.path.join(SCRIPTS, "assembly.json")
    with open(paths["assembly"], "w") as f:
        f.write(s.json())
    return paths


def export_parts(paths):
    """STEP in assembly position, STL and 3MF laid on the marked print face."""
    for sub in ("step", "stl", "3mf"):
        os.makedirs(os.path.join(PRINT, sub), exist_ok=True)
    report = []
    for name in PARTS:
        cmds = json.load(open(paths[name]))["commands"]
        for ext in ("stl", "3mf"):
            cmds.append({"command": "file.export", "params": {
                "path": os.path.join(PRINT, ext, f"{name}.{ext}"), "lay_on_print_faces": True, "overwrite": True}})
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            json.dump({"commands": cmds}, f)
        try:
            rep = cli("run", f.name, "--out", os.path.join(PRINT, "step", f"{name}.step"))
        finally:
            os.unlink(f.name)
        b = rep["bodies"][0]
        report.append((name, b["volume_mm3"], b["faces"], b.get("closed")))
    return report


DESIGNS = os.path.join(HERE, "designs")


def save_designs(paths):
    """SolidCraft design files (.sc, with the full feature timeline) to open in the app."""
    os.makedirs(DESIGNS, exist_ok=True)
    for name, path in paths.items():
        cli("run", path, "--save", os.path.join(DESIGNS, f"{name}.sc"), "--quiet", json_out=False)


def check_assembly():
    """Builds the assembly in the lowest, middle and highest position and checks for interferences."""
    ok = True
    for z in (ZP0, ZP0 + STROKE / 2, ZP0 + STROKE):
        s = Script("check")
        assembly(s, z, dummies=False)
        s.add("inspect.interference")
        with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
            f.write(s.json())
        try:
            rep = cli("run", f.name, "--results")
        finally:
            os.unlink(f.name)
        res = rep[-1] if isinstance(rep, list) else rep["results"][-1]
        hits = [(i["a"], i["b"], round(i.get("volume_mm3", i.get("volume", 0)), 3))
                for i in res.get("interferences", [])]
        print(f"  platform at +{z - ZP0:4.1f} mm: {res.get('checked', '?')} bodies, "
              f"{len(hits)} interference(s) {hits if hits else ''}")
        ok = ok and not hits
    return ok


def body_args(names):
    args = []
    for n in names:
        key = next((k for k in COLORS if n.startswith(k)), None)
        if key:
            args += ["--body", f"{n}:color={COLORS[key]}"]
    return args


def render_images(paths):
    os.makedirs(IMAGES, exist_ok=True)
    names = ["Base", "Cover", "Carrier", "Platform", "Shaft", "Coupling", "Retainer", "Motor", "PCB",
             "SuperMini", "Reader"] + [f"Column_{i}" for i in range(1, 5)] + \
            [f"{p}_{s}" for p in ("Rack", "Pinion") for s in "LR"]
    common = ["--width", "1400", "--height", "1000", "--no-grid", "--no-axes", "--quality", "fine"]
    open_asm = Script("assembly_open")              # without the bottom cover, for the view from below
    assembly(open_asm, ZP0 + STROKE / 2, with_cover=False)
    with tempfile.NamedTemporaryFile("w", suffix=".json", delete=False) as f:
        f.write(open_asm.json())
    shots = {
        "assembly.png": (paths["assembly"], ["--view", "iso"]),
        "section_front.png": (paths["assembly"], ["--section", "y=0,flip", "--view", "front"]),
        "inside_from_below.png": (f.name, ["--camera", json.dumps(
            {"target": [17, 0, -44], "yaw": -2.2, "pitch": -0.6, "distance": 420})]),
    }
    try:
        for fname, (script, extra) in shots.items():
            shown = [n for n in names if not (n == "Cover" and script == f.name)]
            cli("snapshot", script, "--out", os.path.join(IMAGES, fname), *common, *body_args(shown), *extra,
                json_out=False)
    finally:
        os.unlink(f.name)
    # one picture per print part
    tiles = []
    for name in PARTS:
        out = os.path.join(IMAGES, "parts", f"{name}.png")
        os.makedirs(os.path.dirname(out), exist_ok=True)
        body = {"01": "Base", "02": "Cover", "03": "Platform", "04": "Column", "05": "Rack", "06": "Pinion",
                "07": "Shaft", "08": "Coupling", "09": "Carrier", "10": "Retainer"}[name[:2]]
        cli("snapshot", paths[name], "--out", out, "--view", "iso", "--width", "700", "--height", "520",
            "--no-grid", "--no-axes", "--quality", "fine", *body_args([body]), json_out=False)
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
        d = ImageDraw.Draw(img)
        qty = PARTS[name][1]
        d.text((16, 12), f"{name}  ({qty}x)", fill=(30, 30, 30), font=font)
        sheet.paste(img, ((i % 2) * w, (i // 2) * h))
    sheet.save(os.path.join(IMAGES, "print_parts.png"))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="build the assembly and check for interferences")
    ap.add_argument("--images", action="store_true", help="render the pictures in ../images")
    ap.add_argument("--designs", action="store_true", help="save designs/*.sc for the SolidCraft app")
    ap.add_argument("--scripts-only", action="store_true", help="only write the SolidCraft scripts")
    args = ap.parse_args()

    paths = write_scripts()
    print(f"SolidCraft scripts written to {SCRIPTS}")
    if args.scripts_only:
        return 0
    if not find_cli():
        print("solidcraft-cli not found (set SOLIDCRAFT_CLI or add it to PATH) - skipping the export")
        return 1
    for name, vol, faces, closed in export_parts(paths):
        qty, orient = PARTS[name][1:]
        print(f"  {name:18s} {qty}x  {vol / 1000:8.2f} cm³  {faces:4d} faces  closed={closed}  ({orient})")
    print(f"print files written to {PRINT}")
    ok = True
    if args.check:
        ok = check_assembly()
    if args.designs:
        save_designs(paths)
        print(f"SolidCraft designs written to {DESIGNS}")
    if args.images:
        render_images(paths)
        print(f"images written to {IMAGES}")
    return 0 if ok else 2


if __name__ == "__main__":
    sys.exit(main())
