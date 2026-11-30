"""Small helper for writing SolidCraft command scripts from Python.

A `Script` collects SolidCraft commands (the JSON that `solidcraft-cli run` executes).
Profiles are given as `Path`s made of straight lines and circular arcs; every profile
is drawn on an arbitrary plane given by an origin and two in-plane axes, so prisms can be
built along X, Y or Z directly in assembly coordinates.
"""
from __future__ import annotations

import json
import math

Vec = tuple[float, float, float]


def r6(v: float) -> float:
    """Round to 1 nm so the JSON stays short and coincident points match exactly."""
    v = round(float(v), 6)
    return 0.0 if v == 0 else v


def p2(p) -> list[float]:
    return [r6(p[0]), r6(p[1])]


def p3(p) -> list[float]:
    return [r6(p[0]), r6(p[1]), r6(p[2])]


# ---------------------------------------------------------------------------- planes
# (origin, x_dir, y_dir); the extrusion direction is x_dir x y_dir
def plane_z(z: float = 0.0):
    """Sketch (x, y) = world (X, Y), extrudes towards +Z."""
    return ((0.0, 0.0, z), (1, 0, 0), (0, 1, 0))


def plane_x(x: float = 0.0):
    """Sketch (x, y) = world (Y, Z), extrudes towards +X."""
    return ((x, 0.0, 0.0), (0, 1, 0), (0, 0, 1))


def plane_y(y: float = 0.0):
    """Sketch (x, y) = world (X, Z), extrudes towards -Y (start at the larger Y)."""
    return ((0.0, y, 0.0), (1, 0, 0), (0, 0, 1))


# ---------------------------------------------------------------------------- paths
class Path:
    """Closed 2D outline made of lines and arcs.

    Start with `Path(x, y)`, then `.line(x, y)` / `.arc(cx, cy, x, y, cw=False)`; the outline is
    closed back to the start automatically (with a line if needed).
    """

    def __init__(self, x: float, y: float):
        self.start = (x, y)
        self.segs: list[tuple] = []          # ("L", end) | ("A", centre, end, cw)
        self.cur = (x, y)

    def line(self, x: float, y: float) -> "Path":
        if (r6(x), r6(y)) != (r6(self.cur[0]), r6(self.cur[1])):
            self.segs.append(("L", (x, y)))
            self.cur = (x, y)
        return self

    def lines(self, pts) -> "Path":
        for x, y in pts:
            self.line(x, y)
        return self

    def arc(self, cx: float, cy: float, x: float, y: float, cw: bool = False) -> "Path":
        self.segs.append(("A", (cx, cy), (x, y), cw))
        self.cur = (x, y)
        return self

    def arc_to_angle(self, cx: float, cy: float, r: float, a_deg: float, cw: bool = False) -> "Path":
        a = math.radians(a_deg)
        return self.arc(cx, cy, cx + r * math.cos(a), cy + r * math.sin(a), cw)

    def mapped(self, fn, mirror: bool = False) -> "Path":
        """Copy with every point transformed by fn((x, y)) -> (x, y); mirror=True for reflections."""
        p = Path(*fn(self.start))
        for s in self.segs:
            if s[0] == "L":
                p.segs.append(("L", fn(s[1])))
            else:
                p.segs.append(("A", fn(s[1]), fn(s[2]), s[3] != mirror))
        p.cur = fn(self.cur)
        return p

    def commands(self) -> list[dict]:
        segs = list(self.segs)
        if (r6(self.cur[0]), r6(self.cur[1])) != (r6(self.start[0]), r6(self.start[1])):
            segs.append(("L", self.start))
        out, run, prev = [], [self.start], self.start
        for s in segs:
            if s[0] == "L":
                run.append(s[1])
            else:
                if len(run) > 1:
                    out.append({"command": "sketch.line", "params": {"points": [p2(q) for q in run]}})
                _, c, end, cw = s
                prm = {"center": p2(c), "start": p2(prev), "end": p2(end)}
                if cw:
                    prm["clockwise"] = True
                out.append({"command": "sketch.arc.center_point", "params": prm})
                run = [end]
            prev = s[1] if s[0] == "L" else s[2]
        if len(run) > 1:
            out.append({"command": "sketch.line", "params": {"points": [p2(q) for q in run]}})
        return out


def poly(pts) -> Path:
    p = Path(*pts[0])
    p.lines(pts[1:])
    return p


def rect(x0, y0, x1, y1) -> Path:
    return poly([(x0, y0), (x1, y0), (x1, y1), (x0, y1)])


def rrect(x0, y0, x1, y1, r) -> Path:
    """Rounded rectangle, counter-clockwise."""
    p = Path(x0 + r, y0)
    p.line(x1 - r, y0).arc(x1 - r, y0 + r, x1, y0 + r)
    p.line(x1, y1 - r).arc(x1 - r, y1 - r, x1 - r, y1)
    p.line(x0 + r, y1).arc(x0 + r, y1 - r, x0, y1 - r)
    p.line(x0, y0 + r).arc(x0 + r, y0 + r, x0 + r, y0)
    return p


def sq(cx, cy, s) -> Path:
    return rect(cx - s / 2, cy - s / 2, cx + s / 2, cy + s / 2)


def circle(cx, cy, r) -> dict:
    return {"command": "sketch.circle.center", "params": {"center": p2((cx, cy)), "diameter": r6(2 * r)}}


def teardrop(cx, cy, r, up=(0.0, 1.0)) -> Path:
    """Round hole with a 45° tip pointing `up` (the print direction) - prints without support."""
    a_up = math.atan2(up[1], up[0])
    a0, a1 = a_up + math.radians(45), a_up - math.radians(45)
    s = (cx + r * math.cos(a0), cy + r * math.sin(a0))
    e = (cx + r * math.cos(a1), cy + r * math.sin(a1))
    tip = (cx + r * math.sqrt(2) * up[0], cy + r * math.sqrt(2) * up[1])
    return Path(*s).arc(cx, cy, *e).line(*tip)


def d_shape(cx, cy, r, flat) -> Path:
    """Circle of radius r with a flat at y = cy - flat."""
    xs =math.sqrt(r * r - flat * flat)
    return Path(cx + xs, cy - flat).arc(cx, cy, cx - xs, cy - flat).line(cx + xs, cy - flat)


def two_flat(cx, cy, r, half) -> Path:
    """Circle with two parallel flats at x = cx ± half."""
    ys = math.sqrt(r * r - half * half)
    p = Path(cx + half, cy - ys).line(cx + half, cy + ys).arc(cx, cy, cx - half, cy + ys)
    p.line(cx - half, cy - ys).arc(cx, cy, cx + half, cy - ys)
    return p


# ---------------------------------------------------------------------------- script
class Script:
    def __init__(self, name: str):
        self.name = name
        self.cmds: list[dict] = []
        self.n = 0
        self.body: str | None = None      # body that join/cut/chamfer steps act on

    def add(self, command: str, **params) -> dict:
        c = {"command": command, "params": params}
        self.cmds.append(c)
        return c

    def _id(self, kind: str) -> str:
        self.n += 1
        return f"{kind}{self.n}"

    def sketch(self, plane, loops, name: str | None = None) -> str:
        """Draws closed loops (Paths or circle dicts) on a plane; returns the sketch name."""
        name = name or self._id("Sk")
        o, xd, yd = plane
        self.add("sketch.create", plane={"origin": p3(o), "x_dir": list(xd), "y_dir": list(yd)}, name=name)
        for lp in loops:
            if isinstance(lp, dict):
                self.cmds.append(lp)
            else:
                self.cmds.extend(lp.commands())
        self.add("sketch.finish")
        return name

    def prism(self, plane, loops, dist: float, op: str = "join", body: str | None = None,
              taper: float | None = None, name: str | None = None, targets=None, profiles=None) -> str:
        """Sketch + extrude. op: new | join | cut | intersect."""
        sk = self.sketch(plane, loops)
        prm = {"sketch": sk, "distance": r6(dist), "operation": op, "name": name or self._id("F")}
        if body:
            prm["body_name"] = body
        if op == "new":
            self.body = body
        elif targets is None and self.body:
            targets = [self.body]
        if taper is not None:
            prm["taper"] = f"{taper} deg"
        if targets:
            prm["targets"] = targets
        if profiles is not None:
            prm["profiles"] = profiles
        self.cmds.append({"command": "solid.extrude", "params": prm})
        return prm["name"]

    # convenience prisms in world directions --------------------------------------
    def prism_z(self, loops, z0, z1, op="join", **kw):
        return self.prism(plane_z(z0), loops, z1 - z0, op, **kw)

    def prism_x(self, loops_yz, x0, x1, op="join", **kw):
        return self.prism(plane_x(x0), loops_yz, x1 - x0, op, **kw)

    def prism_y(self, loops_xz, y0, y1, op="join", **kw):
        return self.prism(plane_y(y1), loops_xz, y1 - y0, op, **kw)

    def box(self, x0, x1, y0, y1, z0, z1, op="join", **kw):
        return self.prism_z([rect(x0, y0, x1, y1)], z0, z1, op, **kw)

    def chamfer(self, edges, d, body=None, d2=None, tangent_chain=True):
        prm = {"edges": [p3(e) for e in edges], "distance": r6(d), "name": self._id("Ch")}
        body = body or self.body
        if d2 is not None:
            prm["distance2"] = r6(d2)
        if body:
            prm["body"] = body
        if not tangent_chain:
            prm["tangent_chain"] = False
        self.cmds.append({"command": "solid.chamfer", "params": prm})

    def fillet(self, edges, r, body=None):
        prm = {"edges": [p3(e) for e in edges], "radius": r6(r), "name": self._id("Fi")}
        body = body or self.body
        if body:
            prm["body"] = body
        self.cmds.append({"command": "solid.fillet", "params": prm})

    def rotate(self, bodies, axis, origin, angle_deg):
        self.add("solid.move", bodies=list(bodies), axis=list(axis), origin=p3(origin), angle=f"{r6(angle_deg)} deg")

    def json(self) -> str:
        """One command per line - readable and diff-friendly."""
        body = ",\n".join("  " + json.dumps(c, separators=(", ", ": ")) for c in self.cmds)
        return '{"commands": [\n' + body + "\n]}\n"
