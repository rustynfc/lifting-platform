"""Lifting Platform - parametric model of all printed parts.

SPDX-License-Identifier: CERN-OHL-P-2.0

Usage:  python lifting_platform.py   -> STL and 3MF files in ../print/{stl,3mf}
Requires only numpy (and meshkit.py in the same folder).

Assembly ("device") coordinates: mm, Z up, Z = 0 is the top face of the deck
plate (where the reader antenna sits), centre of the antenna area at X = Y = 0.
Front = -Y, back = +Y (USB-C), right = +X (motor).
Each part is rotated into its print orientation for export.
"""
from __future__ import annotations

import math
import os

import numpy as np

import meshkit as mk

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
OVL = 0.5                 # overlap between sub-solids (merged by the slicer)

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
def prism_z(poly, holes=(), z0=0.0, z1=1.0):
    return mk.extrude(poly, holes, z0, z1)


def prism_x(poly_yz, holes=(), x0=0.0, x1=1.0):
    """Polygon in (Y, Z), extruded along X."""
    m = mk.extrude(poly_yz, holes, x0, x1)
    return m.map([[0, 0, 1], [1, 0, 0], [0, 1, 0]])


def prism_y(poly_xz, holes=(), y0=0.0, y1=1.0):
    """Polygon in (X, Z), extruded along Y."""
    m = mk.extrude(poly_xz, holes, y0, y1)
    return m.map([[1, 0, 0], [0, 0, 1], [0, 1, 0]])


def box(x0, x1, y0, y1, z0, z1):
    return prism_z(mk.rect(x0, y0, x1, y1), (), z0, z1)


def sq(cx, cy, s):
    return mk.rect(cx - s / 2, cy - s / 2, cx + s / 2, cy + s / 2)


DOWN = (0.0, -1.0)   # print direction "up" for the upside-down printed base = device -Z

COL_XY = [(sx * COL_POS, sy * COL_POS) for sx in (-1, 1) for sy in (-1, 1)]
SLOT_CLR = 0.5


def rack_slot(sx):
    return mk.rect(sx * RACK_X - RACK_T / 2 - SLOT_CLR, RACK_BACK_Y - SLOT_CLR,
                   sx * RACK_X + RACK_T / 2 + SLOT_CLR, RACK_TIP_Y + SLOT_CLR)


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


def jaws(face, d, x0, x1, upper=True, lower=True):
    """C-groove (profile in Y,Z) along X. face = groove bottom (Y), d = +1/-1 direction towards the PCB."""
    m = mk.Mesh()
    if lower:
        m += prism_x(np.array([(face - d * OVL, JAW_Z0), (face + d * JAW, JAW_Z0),
                               (face + d * JAW, JAW_LO), (face - d * OVL, JAW_LO)]), (), x0, x1)
    if upper:   # with a 45° chamfer above -> no support needed upside down
        m += prism_x(np.array([(face - d * OVL, JAW_HI), (face + d * JAW, JAW_HI),
                               (face + d * JAW, JAW_HI + 1.5),
                               (face - d * OVL, JAW_HI + 1.5 + JAW + OVL)]), (), x0, x1)
    return m


def cover_rail(face, d):
    """Dovetail lip at the bottom + retaining ledge above it on the front/back wall (profile Y,Z)."""
    lip = np.array([(face - d * OVL, -H), (face + d * LIP, -H), (face - d * OVL, -H + LIP + OVL)])
    ledge = np.array([(face - d * OVL, LEDGE_Z), (face + d * LIP, LEDGE_Z), (face + d * LIP, LEDGE_Z + 0.5),
                      (face - d * OVL, LEDGE_Z + 0.5 + LIP + OVL)])
    return prism_x(lip, (), X0 + R_OUT, IX1 + OVL) + prism_x(ledge, (), X0 + R_OUT, IX1 + OVL)


# ======================================================================== base
def outline(inset=0.0):
    """Outline (top view) with rounded corners, optionally offset inwards."""
    return mk.rrect(X0 + inset, Y0 + inset, X1 - inset, Y1 - inset, R_OUT - inset, seg=12)


def deck_layers():
    zs = sorted({-TOP_T, -G_DEPTH, -(G_WIDE - G_NECK) / 2, -CUP_CH, -CH_TOP, 0.0})
    return list(zip(zs[:-1], zs[1:]))


def groove_w(z):
    """Groove width at depth -z below the surface (z <= 0); 0 below the groove."""
    if z < -G_DEPTH + 1e-9:
        return 0.0
    fl = (G_WIDE - G_NECK) / 2
    return G_WIDE if z <= -fl else G_NECK + 2 * (-z)


def split_regions(e0, e1, f0, f1, r, cuts, holes, right_notch=None, left_notch=None, n=12):
    """Rounded rectangle, split into strips by vertical grooves (cuts = [(xa, xb), ...]).
    Returns [(polygon, holes), ...]; holes are assigned by their centre.
    right_notch/left_notch: point sequences inserted into the right/left outer edge."""
    def arc(cx, cy, a0, a1):
        return [(cx + r * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
                 cy + r * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]

    xs = [e0] + [v for c in cuts for v in c] + [e1]
    out = []
    for xl, xr in zip(xs[0::2], xs[1::2]):
        lr, rr = xl == e0, xr == e1
        pts = arc(e0 + r, f0 + r, 180, 270) if lr else [(xl, f0)]
        pts += arc(e1 - r, f0 + r, 270, 360) if rr else [(xr, f0)]
        if rr and right_notch:
            pts += right_notch
        pts += arc(e1 - r, f1 - r, 0, 90) if rr else [(xr, f1)]
        pts += arc(e0 + r, f1 - r, 90, 180) if lr else [(xl, f1)]
        if lr and left_notch:
            pts += left_notch
        hs = [h for h in holes if xl < np.mean(h[:, 0]) < xr]
        out.append((np.array(pts), hs))
    return out


def deck_holes(z):
    ch = max(0.0, z + CUP_CH)        # lead-in chamfer of the cups
    hs = []
    for x, y in COL_XY:
        c = CUP_IN / 2 + ch
        hs.append(mk.rrect(x - c, y - c, x + c, y + c, 3.3 + ch))
    return hs + [rack_slot(-1), rack_slot(1)]


def groove_cuts(z_rel):
    w = groove_w(z_rel)
    return [(xc - w / 2, xc + w / 2) for xc in (-GROOVE_X, GROOVE_X)] if w > 0 else []


def deck_regions(z):
    """Deck plate at height z: outer chamfer on top, cup chamfers, through grooves (open front and back)."""
    inset = max(0.0, z + CH_TOP)
    return split_regions(X0 + inset, X1 - inset, Y0 + inset, Y1 - inset, R_OUT - inset,
                         groove_cuts(z), deck_holes(z))


def corner(sx, sy, z0, z1, lower_left=False):
    """Corner piece: quarter arc outside, square inside (the interior stays rectangular)."""
    ccx = X0 + R_OUT if sx < 0 else X1 - R_OUT
    ccy = Y0 + R_OUT if sy < 0 else Y1 - R_OUT
    ix = IX0 if sx < 0 else IX1
    iy = IY0 if sy < 0 else IY1
    a_x = (360.0 if sy < 0 else 0.0) if sx > 0 else 180.0
    a_y = 90.0 if sy > 0 else 270.0
    if lower_left:
        # only the part outside the cover track (|y| >= inner wall), the cover fills the rest
        a_lim = math.degrees(math.asin((abs(iy) - abs(ccy)) / R_OUT))
        a_lim = 180.0 - a_lim if sy > 0 else 180.0 + a_lim
        n = 10
        pts = [(ccx + R_OUT * math.cos(math.radians(a_y + (a_lim - a_y) * k / n)),
                ccy + R_OUT * math.sin(math.radians(a_y + (a_lim - a_y) * k / n))) for k in range(n + 1)]
        pts.append((ccx, iy))
        return prism_z(np.array(pts), (), z0, z1)
    n = 12
    pts = [(ccx + R_OUT * math.cos(math.radians(a_x + (a_y - a_x) * k / n)),
            ccy + R_OUT * math.sin(math.radians(a_x + (a_y - a_x) * k / n))) for k in range(n + 1)]
    pts += [(ccx, iy), (ix, iy), (ix, ccy)]
    return prism_z(np.array(pts), (), z0, z1)


def bearing_pair(sx):
    """Two bearing cheeks directly left and right of a pinion, joined into a frame by a web
    below. They guide the pinion axially; the rack runs between them."""
    zt = -TOP_T + OVL
    zb = SHAFT_Z
    z_bot = SHAFT_Z - R_P - MOD - 4.5          # lower edge of the web, 1 mm below the pinion tip circle
    prof = np.array([(20.0, zt), (11.0, zb), (11.0, z_bot), (-9.0, z_bot), (-11.0, zb - 11.0),
                     (-11.0, zb), (-20.0, zt)])
    hole = [mk.teardrop(0.0, zb, SHAFT_R + 0.25, DOWN)]
    xc = sx * RACK_X
    x_in0, x_in1 = xc - sx * (PIN_W / 2 + PIN_GAP + CHEEK_T), xc - sx * (PIN_W / 2 + PIN_GAP)
    x_out0, x_out1 = xc + sx * (PIN_W / 2 + PIN_GAP), xc + sx * (PIN_W / 2 + PIN_GAP + CHEEK_T)
    m = mk.Mesh()
    for a, b in ((x_in0, x_in1), (x_out0, x_out1)):
        m += prism_x(prof, hole, min(a, b), max(a, b))
    # web below the pinion (passing in front of the rack, Y >= -9)
    lo, hi = min(x_in0, x_out1), max(x_in0, x_out1)
    m += box(lo + 0.5, hi - 0.5, -9.0, 11.0, z_bot, z_bot + 3.5)
    # 45° chamfers to the deck plate, each on the side facing away from the pinion
    for face, d in ((x_in0, -sx), (x_out1, sx)):
        tri = np.array([(face - d * OVL, zt), (face + d * 7.0, zt), (face - d * OVL, zt - 7.0)])
        m += prism_y(tri, (), -14.0, 14.0)
    return m


def housing():
    m = mk.Mesh()
    # deck plate in layers: outer chamfer, cup lead-in chamfers, dovetail grooves
    for za, zb in deck_layers():
        e = 1e-6   # evaluate the layer from inside (grooves/chamfers start exactly at layer boundaries)
        for (p0, h0), (p1, h1) in zip(deck_regions(za + e), deck_regions(zb - e)):
            m += mk.loft2(p0, p1, h0, h1, za - (0.01 if za > -TOP_T else 0.0), zb)
    # reinforcing ribs below the carrier plate grooves
    for xc in (-GROOVE_X, GROOVE_X):
        m += box(xc - G_RIB_W / 2, xc + G_RIB_W / 2, IY0 - OVL, IY1 + OVL, -TOP_T - G_RIB_H, -TOP_T + OVL)
    # cups for the bushings: walls, floor (= hard stop), column bosses below
    for x, y in COL_XY:
        co, ci = CUP_IN / 2 + CUP_WALL, CUP_IN / 2
        m += prism_z(mk.rrect(x - co, y - co, x + co, y + co, 3.3 + CUP_WALL),
                     [mk.rrect(x - ci, y - ci, x + ci, y + ci, 3.3)], CUP_FLOOR_Z - OVL, -TOP_T + OVL)
        m += prism_z(mk.rrect(x - co, y - co, x + co, y + co, 3.3 + CUP_WALL), [sq(x, y, SOCK_HOLE)],
                     CUP_FLOOR_Z - CUP_FLOOR, CUP_FLOOR_Z)
        m += prism_z(sq(x, y, BOSS), [sq(x, y, SOCK_HOLE)], COL_BOT, CUP_FLOOR_Z - CUP_FLOOR + OVL)

    zt = -TOP_T + OVL
    # walls: straight pieces + rounded corner pieces
    usb_c = sum(SUPERMINI_X) / 2
    usb = mk.rrect(usb_c - USB_W / 2, USB_Z0, usb_c + USB_W / 2, USB_Z1, 2.5)
    m += prism_y(mk.rect(X0 + R_OUT - OVL, -H, X1 - R_OUT + OVL, zt), (), Y0, IY0)
    m += prism_y(mk.rect(X0 + R_OUT - OVL, -H, X1 - R_OUT + OVL, zt), [usb], IY1, Y1)
    m += prism_x(mk.rect(Y0 + R_OUT - OVL, LEDGE_Z, Y1 - R_OUT + OVL, zt),
                 [mk.teardrop(0.0, SHAFT_Z, SHAFT_R + 0.25, DOWN)], X0, IX0)
    m += prism_x(mk.rect(Y0 + R_OUT - OVL, -H, Y1 - R_OUT + OVL, zt), (), IX1, X1)
    for sy in (-1, 1):
        m += corner(1, sy, -H, zt)                       # right: full height
        m += corner(-1, sy, LEDGE_Z, zt)                 # left: above the cover track
        m += corner(-1, sy, -H, LEDGE_Z + OVL, lower_left=True)
    # rails for the bottom cover
    m += cover_rail(IY0, +1)
    m += cover_rail(IY1, -1)

    # bearing frames (two cheeks each) left and right of the pinions
    for sx in (-1, 1):
        m += bearing_pair(sx)

    # motor bracket (plate) + 4 ribs
    mh = [mk.teardrop(0.0, SHAFT_Z, 5.0, DOWN),
          mk.teardrop(-MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7, DOWN),
          mk.teardrop(MOTOR_HOLE_Y, MOTOR_HOLE_Z, 1.7, DOWN)]
    m += prism_x(mk.rect(-25.0, MOTOR_HOLE_Z - 8.0, 25.0, zt), mh, XM - BRACKET_T, XM)
    rib = np.array([[XM - BRACKET_T + OVL, zt], [XM - BRACKET_T - 11.0, zt],
                    [XM - BRACKET_T + OVL, MOTOR_HOLE_Z - 6.0]])
    for y in (-25.0, -12.5, 9.5, 22.0):
        m += prism_y(rib, (), y, y + 3.0)

    # guide for the shaft retainer (inside of the left wall): side rails with lips + upper stop
    xs0, xs1 = IX0 - OVL, IX0 + SLIDER_SLOT
    lip = 1.2
    for sy in (-1, 1):
        y_in, y_out = SLIDER_W / 2 + 0.4, SLIDER_W / 2 + 3.4
        a, b = sorted((sy * y_in, sy * y_out))
        m += box(xs0, xs1 + lip, a, b, LEDGE_Z, zt)                        # side rail
        a, b = sorted((sy * (SLIDER_W / 2 - 2.5), sy * y_in + sy * OVL))
        m += box(xs1, xs1 + lip, a, b, LEDGE_Z, zt)                        # lip in front of the slide
    m += box(xs0, xs1 + lip, -(SLIDER_W / 2 + 3.4), SLIDER_W / 2 + 3.4, SLIDER_TOP, zt)  # upper stop

    # PCB guide: front partition (with cable passage) + C-grooves front and back
    cx0, cx1, cz0, cz1 = CABLE_WIN
    m += prism_y(mk.rect(PART_X0, JAW_Z0, IX1 + OVL, zt), [mk.rect(cx0, cz0, cx1, cz1)], PART_Y0, PART_Y1)
    m += jaws(PART_Y1, +1, PART_X0, IX1 + OVL)
    m += jaws(IY1, -1, PART_X0, IX1 + OVL, upper=False)
    m += jaws(IY1, -1, SUPERMINI_X[1] + 1.5, IX1 + OVL, lower=False)
    return m


# ================================================================ bottom cover
def cover():
    """Sliding cover: slides from the left into the dovetail rails, stops against the right wall.
    The left end is flush with the rounded outer contour."""
    x1 = IX1 - COVER_CLR
    yb = IY1 - COVER_CLR - LIP          # half width at the bottom (at the chamfer)
    yt = IY1 - COVER_CLR                # half width at the top
    z0, z1 = -H, COVER_TOP
    ccx, ccy = X0 + R_OUT, Y1 - R_OUT
    a0 = math.degrees(math.asin((yb - ccy) / R_OUT))
    arc_top = [(ccx + R_OUT * math.cos(math.radians(a)), ccy + R_OUT * math.sin(math.radians(a)))
               for a in np.linspace(180.0 - a0, 180.0, 10)]
    core = [(x1, -yb), (x1, yb)] + arc_top + [(x, -y) for x, y in reversed(arc_top)]
    finger = mk.circle(X0 + 13.0, 0.0, 8.0, 48)          # finger hole for pulling the cover out
    ch = 1.2                                            # chamfer at the front top edge: lifts the retainer slide
    core_ch = [(x1 - ch, -yb), (x1 - ch, yb)] + core[2:]
    m = prism_z(np.array(core), [finger], z0, z1 - ch + 0.01)
    m += mk.loft(np.array(core), np.array(core_ch), [finger], z1 - ch, z1)
    xs = ccx - math.sqrt(R_OUT ** 2 - (yt - ccy) ** 2)   # chamfer strips end at the outline
    edge = np.array([(yb - 1.0, z0), (yb, z0), (yt, z0 + LIP), (yt, z1), (yb - 1.0, z1)])
    m += prism_x(edge, (), xs, x1)
    m += prism_x(edge * np.array([-1.0, 1.0]), (), xs, x1)
    return m


# ==================================================================== platform
def card_pocket():
    hw, hh, r, nr = CARD_W / 2, CARD_H / 2, CARD_R, NOTCH_R
    pts = []

    def arc(cx, cy, rr, a0, a1, n=10):
        for i in range(n + 1):
            a = math.radians(a0 + (a1 - a0) * i / n)
            pts.append((cx + rr * math.cos(a), cy + rr * math.sin(a)))

    arc(hw - r, -hh + r, r, -90, 0)
    arc(hw, 0.0, nr, -90, 90, 20)
    arc(hw - r, hh - r, r, 0, 90)
    arc(-hw + r, hh - r, r, 90, 180)
    arc(-hw, 0.0, nr, 90, 270, 20)
    arc(-hw + r, -hh + r, r, 180, 270)
    p = np.array(pts)
    return np.stack([-p[:, 1], p[:, 0]], 1)     # rotated 90°: long card side along the insertion direction (Y)


def plat_regions(z, inset, card_hole):
    """Platform at height z (above the underside): left/right the side-open slots for the
    rack heads (45° at the bottom, vertical above), on top the through carrier plate grooves."""
    e = PLAT - inset
    hw = RACK_BACK / 2 + min(z, RACK_HEAD) + DOVE_CLR
    x_in = RACK_X - RACK_T / 2 - 0.2                # groove end = inner stop
    yc = RACK_YC
    right = [(e, yc - hw), (x_in, yc - hw), (x_in, yc + hw), (e, yc + hw)]
    left = [(-e, yc + hw), (-x_in, yc + hw), (-x_in, yc - hw), (-e, yc - hw)]
    holes = [sq(x, y, BUSH_HOLE) for x, y in COL_XY] + [card_hole]
    return split_regions(-e, e, -e, e, 4.0 - inset, groove_cuts(z - PLAT_T), holes,
                         right_notch=right, left_notch=left, n=8)


def card_window():
    hw, hh, r = CARD_W / 2 - CARD_LEDGE, CARD_H / 2 - CARD_LEDGE, CARD_R
    return mk.rrect(-hh, -hw, hh, hw, r)          # rotated 90° like the pocket


def platform():
    """Device position, underside at Z = 0, bushings point down.
    Printed upside down (top side on the bed): the bushings grow upwards, the card pocket and
    carrier plate grooves are open towards the bed, the window below the card is a cut-out."""
    fl = (G_WIDE - G_NECK) / 2
    zs = sorted({0.0, LEDGE_T, PLAT_T - G_DEPTH, RACK_HEAD, PLAT_T - fl, PLAT_T - CH_PLAT, PLAT_T})
    m = mk.Mesh()
    e = 1e-6
    ins = lambda z: max(0.0, z - (PLAT_T - CH_PLAT))
    for za, zb in zip(zs[:-1], zs[1:]):
        hole = card_window() if zb <= LEDGE_T + e else card_pocket()
        for (p0, h0), (p1, h1) in zip(plat_regions(za + e, ins(za), hole), plat_regions(zb - e, ins(zb), hole)):
            m += mk.loft2(p0, p1, h0, h1, za - (0.01 if za > 0 else 0.0), zb)
    for x, y in COL_XY:
        b, c = BUSH_OUT / 2, BUSH_CH
        m += prism_z(mk.rrect(x - b, y - b, x + b, y + b, 3.0), [sq(x, y, BUSH_HOLE)], -BUSH_L + c - 0.01, OVL)
        # lower end: 45° chamfer outside, lead-in taper for the column inside
        m += mk.loft2(mk.rrect(x - b + c, y - b + c, x + b - c, y + b - c, 3.0 - c),
                      mk.rrect(x - b, y - b, x + b, y + b, 3.0),
                      [sq(x, y, BUSH_HOLE + 1.6)], [sq(x, y, BUSH_HOLE)], -BUSH_L, -BUSH_L + c)
    return m


# =============================================================== carrier plate
def carrier_outline():
    """94 x 150, R8 corners, a finger notch centred on both short sides - mirror-symmetric."""
    w, l, r, gr = CARR_W / 2, CARR_L / 2, CARR_R, CARR_GRIP_R

    def arc(cx, cy, rr, a0, a1, n):
        return [(cx + rr * math.cos(math.radians(a0 + (a1 - a0) * k / n)),
                 cy + rr * math.sin(math.radians(a0 + (a1 - a0) * k / n))) for k in range(n + 1)]

    pts = arc(-w + r, -l + r, r, 180, 270, 10)
    pts += arc(0.0, -l, gr, 180, 90, 8) + arc(0.0, -l, gr, 90, 0, 8)[1:]     # finger notch front
    pts += arc(w - r, -l + r, r, 270, 360, 10) + arc(w - r, l - r, r, 0, 90, 10)
    pts += arc(0.0, l, gr, 0, -90, 8) + arc(0.0, l, gr, -90, -180, 8)[1:]    # finger notch rear
    pts += arc(-w + r, l - r, r, 90, 180, 10)
    return np.array(pts)


def carrier_device():
    """Smooth, mirror-symmetric carrier plate; two through dovetail rails underneath.
    Fits from the front or back, either way up, into the deck plate and onto the platform.
    Device position: underside at Z = 0, centred at X = Y = 0."""
    m = prism_z(carrier_outline(), (), 0.0, CARR_T)
    hn, hw = (G_NECK - 2 * KEY_CLR) / 2, (G_WIDE - 2 * KEY_CLR) / 2
    fl = (G_WIDE - G_NECK) / 2
    for xc in (-GROOVE_X, GROOVE_X):
        prof = np.array([(xc - hn, OVL), (xc + hn, OVL), (xc + hn, 0.0), (xc + hw, -fl),
                         (xc + hw, -G_DEPTH + KEY_CLR), (xc - hw, -G_DEPTH + KEY_CLR),
                         (xc - hw, -fl), (xc - hn, 0.0)])
        # rails 1 mm shorter than the plate -> soft insertion, chamfered ends
        L = CARR_L / 2 - 1.0
        m += prism_y(prof, (), -L + 1.5, L - 1.5)
        tip = np.array([(x * 0.6 + xc * 0.4, z if z > 0 else z * 0.6) for x, z in prof])
        for y0, y1, a, b in ((-L, -L + 1.5, tip, prof), (L - 1.5, L, prof, tip)):
            m += mk.loft(a, b, (), y0, y1).map([[1, 0, 0], [0, 0, 1], [0, 1, 0]])
    return m


# ============================================================== shaft retainer
def slider_device():
    """Flat slide; stands on the bottom cover and blocks the left shaft end."""
    z0, z1 = COVER_TOP + 0.05, SLIDER_TOP - 0.2
    w = SLIDER_W / 2
    prof = np.array([(-w + 1.5, z0), (w - 1.5, z0), (w, z0 + 1.5), (w, z1), (-w, z1), (-w, z0 + 1.5)])
    return prism_x(prof, (), IX0 + 0.2, IX0 + 0.2 + SLIDER_T)


# ====================================================================== column
def octagon(w, h, c):
    """Rectangle w x h (centred) with 45° chamfers c on all four corners."""
    x, y = w / 2, h / 2
    return np.array([(-x + c, -y), (x - c, -y), (x, -y + c), (x, y - c),
                     (x - c, y), (-x + c, y), (-x, y - c), (-x, -y + c)])


COL_CH = 1.0              # chamfer on the long edges of the column


def column_device():
    """Column in device position, centred at X = Y = 0. Long edges chamfered, both ends with lead-in taper."""
    sq_ = octagon(COL, COL, COL_CH)
    tip = octagon(COL - 1.6, COL - 1.6, COL_CH - 0.8 + 0.2)
    m = mk.loft(tip, sq_, (), COL_BOT, COL_BOT + 0.8)
    m += prism_z(sq_, (), COL_BOT + 0.8 - 0.01, COL_TOP - 0.8 + 0.01)
    m += mk.loft(sq_, tip, (), COL_TOP - 0.8, COL_TOP)
    return m


def column_print():
    # lying down: device Y becomes print Z (one chamfered long side on the bed)
    return column_device().map([[1, 0, 0], [0, 0, 1], [0, 1, 0]], (0, 0, COL / 2))


# ======================================================================== rack
def rack_profile():
    """Profile in (v = device Y, u = height above the platform underside)."""
    p = math.pi * MOD
    tan = math.tan(math.radians(20))
    half_tip = p / 4 - MOD * tan - BACKLASH / 4
    half_root = p / 4 + 1.25 * MOD * tan - BACKLASH / 4
    # head: 45° dovetail, as wide as the back at the bottom, + 2 x platform thickness at the top
    # shoulder (carries the platform) below u = 0, the head above it (keeps it from lifting off)
    fy0, fy1, ft = RACK_BACK_Y - SHOULDER_W, RACK_TIP_Y + SHOULDER_W, SHOULDER_T
    pts = [(RACK_BACK_Y, U_BOTTOM), (RACK_BACK_Y, -ft - SHOULDER_W), (fy0, -ft), (fy0, 0.0),
           (RACK_BACK_Y, 0.0), (RACK_BACK_Y - RACK_HEAD, RACK_HEAD), (RACK_BACK_Y - RACK_HEAD, PLAT_T),
           (RACK_ROOT_Y + RACK_HEAD, PLAT_T), (RACK_ROOT_Y + RACK_HEAD, RACK_HEAD), (RACK_ROOT_Y, 0.0), (fy1, 0.0), (fy1, -ft), (RACK_ROOT_Y, -ft - (fy1 - RACK_ROOT_Y))]
    # teeth from top to bottom
    u = U_TEETH_TOP
    pts.append((RACK_ROOT_Y, u))
    uc = u - p / 2
    while uc - half_root > U_BOTTOM + 0.3:
        pts += [(RACK_ROOT_Y, uc + half_root), (RACK_TIP_Y, uc + half_tip),
                (RACK_TIP_Y, uc - half_tip), (RACK_ROOT_Y, uc - half_root)]
        uc -= p
    pts.append((RACK_ROOT_Y, U_BOTTOM))
    return np.array(pts)


def rack_print():
    return mk.extrude(rack_profile(), (), 0.0, RACK_T)


# =============================================================== pinion, shaft
def pinion_print(n=1440):
    gear = mk.radial_resample(mk.involute_gear(MOD, ZT, BACKLASH), n)
    bore = mk.radial_resample(mk.d_shape(SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR), n)
    return mk.ring(gear, bore, 0.0, PIN_W)


def shaft_print():
    prof = mk.d_shape(SHAFT_R, SHAFT_FLAT, 64)      # flat at Z = -3 -> lies on the bed
    return prism_x(prof, (), 0.0, SHAFT_X1 - SHAFT_X0)


def coupling_print(n=720):
    outer = mk.radial_resample(mk.circle(0, 0, COUPLING_D / 2, 180), n)
    dbore = mk.radial_resample(mk.d_shape(SHAFT_R + BORE_CLR, SHAFT_FLAT + BORE_CLR), n)
    mbore = mk.radial_resample(mk.two_flat(2.6, 1.6), n)
    # shaft side 9.5 deep (shaft sits 8 mm in it -> 1.5 mm axial play), motor side 7 deep
    m = mk.ring(outer, dbore, 0.0, 9.5)
    m += mk.extrude(mk.circle(0, 0, COUPLING_D / 2, 180), (), 9.5 - 0.01, 11.0)
    m += mk.ring(outer, mbore, 11.0 - 0.01, COUPLING_L)
    return m


# ==================================================================== assembly
def assembly(z_plat=ZP0, extras=True):
    """All parts in device coordinates (for previews / collision checks)."""
    parts = {}
    parts["housing"] = housing()
    parts["cover"] = cover()
    parts["carrier"] = carrier_device()
    parts["platform"] = platform().move(0, 0, z_plat)
    for i, (x, y) in enumerate(COL_XY):
        parts[f"column{i}"] = column_device().move(x, y, 0)
    for sx in (-1, 1):
        r = rack_print().map([[0, 0, 1], [1, 0, 0], [0, 1, 0]],
                             (sx * RACK_X - RACK_T / 2, 0, z_plat))
        parts[f"rack{sx}"] = r
        pin = pinion_print(360).map([[0, 0, 1], [1, 0, 0], [0, 1, 0]],
                                    (sx * RACK_X - PIN_W / 2, 0, SHAFT_Z))
        parts[f"pinion{sx}"] = pin
    parts["shaft"] = shaft_print().move(SHAFT_X0, 0, SHAFT_Z)
    parts["slider"] = slider_device()
    parts["coupling"] = coupling_print(180).map([[0, 0, 1], [1, 0, 0], [0, 1, 0]],
                                                (COUPLING_X0, 0, SHAFT_Z))
    if extras:
        motor = mk.extrude(mk.circle(0, MOTOR_HOLE_Z, 14, 48), (), XM, XM + 19)
        parts["motor_dummy"] = motor.map([[0, 0, 1], [1, 0, 0], [0, 1, 0]])
        parts["pcb_dummy"] = box(PCB_X0, PCB_X1, PCB_Y0, PCB_Y1, PCB_BOT, PCB_BOT + PCB_T)
        parts["esp_dummy"] = box(SUPERMINI_X[0], SUPERMINI_X[1], PCB_Y1 - 22.5, PCB_Y1,
                                 PCB_BOT + PCB_T + 2.5, PCB_BOT + PCB_T + 3.5)
        parts["antenna_dummy"] = box(-40, 40, -45, 45, CARR_T, READER_H)
    return parts


PRINT_PARTS = {
    # name: (function, quantity, print orientation)
    "01_base": (lambda: housing().map(np.diag([1, -1, -1])), 1,
                "upside down, deck plate on the bed"),
    "02_bottom_cover": (cover, 1, "flat, underside on the bed (chamfers down)"),
    "03_platform": (lambda: platform().map(np.diag([1, -1, -1])), 1, "upside down, top side on the bed"),
    "04_column": (column_print, 4, "lying on a side"),
    "05_rack": (rack_print, 2, "lying, tooth profile on the bed"),
    "06_pinion": (pinion_print, 2, "flat"),
    "07_shaft": (shaft_print, 1, "lying on the flat"),
    "08_coupling": (coupling_print, 1, "upright, motor side up"),
    "09_carrier_plate": (lambda: carrier_device().map(np.diag([1, -1, -1])), 1,
                         "upside down, smooth top on the bed"),
    "10_shaft_retainer": (lambda: slider_device().map([[0, 0, 1], [0, 1, 0], [-1, 0, 0]]), 1, "flat"),
}


def save_3mf(mesh, path, name):
    """3MF: every sub-shell becomes its own component of one object -> slicers merge them reliably."""
    import zipfile
    objs = []
    oid = 1
    comp = []
    for s in mesh.shells:
        pts = s.reshape(-1, 3)
        uniq, inv = np.unique(np.round(pts, 5), axis=0, return_inverse=True)
        tri = inv.reshape(-1, 3)
        v = "".join(f'<vertex x="{x:.5f}" y="{y:.5f}" z="{z:.5f}"/>' for x, y, z in uniq)
        t = "".join(f'<triangle v1="{a}" v2="{b}" v3="{c}"/>' for a, b, c in tri if len({a, b, c}) == 3)
        objs.append(f'<object id="{oid}" type="model"><mesh><vertices>{v}</vertices>'
                    f'<triangles>{t}</triangles></mesh></object>')
        comp.append(f'<component objectid="{oid}"/>')
        oid += 1
    objs.append(f'<object id="{oid}" type="model" name="{name}"><components>{"".join(comp)}'
                f'</components></object>')
    model = ('<?xml version="1.0" encoding="UTF-8"?>'
             '<model unit="millimeter" xml:lang="en-US" '
             'xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">'
             f'<resources>{"".join(objs)}</resources><build><item objectid="{oid}"/></build></model>')
    ct = ('<?xml version="1.0" encoding="UTF-8"?><Types xmlns="http://schemas.openxmlformats.org/'
          'package/2006/content-types"><Default Extension="rels" ContentType="application/'
          'vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" '
          'ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>')
    rels = ('<?xml version="1.0" encoding="UTF-8"?><Relationships xmlns="http://schemas.'
            'openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" '
            'Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>'
            '</Relationships>')
    with zipfile.ZipFile(path, "w", zipfile.ZIP_DEFLATED) as z:
        z.writestr("[Content_Types].xml", ct)
        z.writestr("_rels/.rels", rels)
        z.writestr("3D/3dmodel.model", model)


HERE = os.path.dirname(os.path.abspath(__file__))


def main(out=os.path.join(HERE, "..", "print", "stl"), out3mf=os.path.join(HERE, "..", "print", "3mf")):
    os.makedirs(out, exist_ok=True)
    os.makedirs(out3mf, exist_ok=True)
    report = []
    for name, (fn, qty, orient) in PRINT_PARTS.items():
        m = fn().on_bed()
        lo, hi = m.bounds()
        bad = 0
        vol = 0.0
        for s in m.shells:
            b, v = mk.check_shell(s)
            bad += b
            vol += v
        m.save_stl(os.path.join(out, f"{name}.stl"), name)
        save_3mf(m, os.path.join(out3mf, f"{name}.3mf"), name)
        size = hi - lo
        report.append((name, qty, orient, size, len(m.shells), bad, vol))
    return report


if __name__ == "__main__":
    for name, qty, orient, size, nsh, bad, vol in main():
        print(f"{name:18s} {qty}x  {size[0]:6.1f} x {size[1]:6.1f} x {size[2]:5.1f} mm  "
              f"shells={nsh:2d} open_edges={bad}  ({orient})")
