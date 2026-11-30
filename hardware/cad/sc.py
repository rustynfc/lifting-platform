"""Small helper for writing SolidCraft command scripts from Python.

A `Script` collects SolidCraft commands (the JSON that `solidcraft-cli run` executes). Simple
shapes use SolidCraft's own primitives (box, cylinder) and features (fillet, chamfer, pattern,
mirror); only profiles that need it are sketched, as `Path`s of lines and arcs on the standard
planes XY, YZ and XZ. Every step gets a readable name, so the timeline in the app is legible.
"""
from __future__ import annotations

import json
import math


def r6(v: float) -> float:
    """Round to 1 nm so the JSON stays short and coincident points match exactly."""
    v = round(float(v), 6)
    return 0.0 if v == 0 else v


def p2(p) -> list[float]:
    return [r6(p[0]), r6(p[1])]


def p3(p) -> list[float]:
    return [r6(p[0]), r6(p[1]), r6(p[2])]


# ---------------------------------------------------------------------------- paths
class Path:
    """Closed 2D outline made of lines and arcs.

    Start with `Path(x, y)`, then `.line(x, y)` / `.arc(cx, cy, x, y, cw=False)`; the outline is
    closed back to the start automatically (with a line if needed).
    """

    def __init__(self, x: float, y: float):
        self.start = (x, y)
        self.segs: list[tuple] = []          # ("L", end) | ("A", centre, end, cw) | ("S", [points])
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

    def spline(self, pts) -> "Path":
        """Spline through the current point and pts."""
        self.segs.append(("S", list(pts)))
        self.cur = pts[-1]
        return self

    def mapped(self, fn, mirror: bool = False) -> "Path":
        """Copy with every point transformed by fn((x, y)) -> (x, y); mirror=True for reflections."""
        p = Path(*fn(self.start))
        for s in self.segs:
            if s[0] == "L":
                p.segs.append(("L", fn(s[1])))
            elif s[0] == "A":
                p.segs.append(("A", fn(s[1]), fn(s[2]), s[3] != mirror))
            else:
                p.segs.append(("S", [fn(q) for q in s[1]]))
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
                prev = s[1]
                continue
            if len(run) > 1:
                out.append({"command": "sketch.line", "params": {"points": [p2(q) for q in run]}})
            if s[0] == "A":
                _, c, end, cw = s
                prm = {"center": p2(c), "start": p2(prev), "end": p2(end)}
                if cw:
                    prm["clockwise"] = True
                out.append({"command": "sketch.arc.center_point", "params": prm})
            else:
                end = s[1][-1]
                out.append({"command": "sketch.spline.fit_point",
                            "params": {"points": [p2(prev)] + [p2(q) for q in s[1]]}})
            run, prev = [end], end
        if len(run) > 1:
            out.append({"command": "sketch.line", "params": {"points": [p2(q) for q in run]}})
        return out


def poly(pts) -> Path:
    p = Path(*pts[0])
    p.lines(pts[1:])
    return p


def rect(x0, y0, x1, y1) -> dict:
    return {"command": "sketch.rectangle.two_point", "params": {"p0": p2((x0, y0)), "p1": p2((x1, y1))}}


def rrect(x0, y0, x1, y1, r) -> Path:
    """Rounded rectangle, counter-clockwise."""
    p = Path(x0 + r, y0)
    p.line(x1 - r, y0).arc(x1 - r, y0 + r, x1, y0 + r)
    p.line(x1, y1 - r).arc(x1 - r, y1 - r, x1 - r, y1)
    p.line(x0 + r, y1).arc(x0 + r, y1 - r, x0, y1 - r)
    p.line(x0, y0 + r).arc(x0 + r, y0 + r, x0 + r, y0)
    return p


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
    xs = math.sqrt(r * r - flat * flat)
    return Path(cx + xs, cy - flat).arc(cx, cy, cx - xs, cy - flat).line(cx + xs, cy - flat)


def two_flat(cx, cy, r, half) -> Path:
    """Circle with two parallel flats at x = cx ± half."""
    ys = math.sqrt(r * r - half * half)
    p = Path(cx + half, cy - ys).line(cx + half, cy + ys).arc(cx, cy, cx - half, cy + ys)
    p.line(cx - half, cy - ys).arc(cx, cy, cx + half, cy - ys)
    return p


def _map_loop(lp, fn, mirror):
    if isinstance(lp, Path):
        return lp.mapped(fn, mirror)
    c = json.loads(json.dumps(lp))
    prm = c["params"]
    for k in ("center", "p0", "p1"):
        if k in prm:
            prm[k] = p2(fn(prm[k]))
    return c


# ---------------------------------------------------------------------------- script
class Script:
    """Collects the commands of one SolidCraft design."""

    def __init__(self, name: str):
        self.name = name
        self.cmds: list[dict] = []
        self.body: str | None = None      # body that join/cut/fillet/chamfer steps act on
        self.names: set[str] = set()

    def add(self, command: str, **params) -> dict:
        c = {"command": command, "params": params}
        self.cmds.append(c)
        return c

    def _name(self, name: str) -> str:
        base, i = name, 2
        while name in self.names:
            name = f"{base} {i}"
            i += 1
        self.names.add(name)
        return name

    def _op(self, prm: dict, op: str, body: str | None):
        prm["operation"] = op
        if op == "new":
            prm["body_name"] = body
            self.body = body
        elif self.body:
            prm["targets"] = [self.body]

    # sketches ------------------------------------------------------------------
    def sketch(self, plane: str, offset: float, loops, name: str) -> str:
        """Closed loops on a standard plane.

        plane "XY": sketch (x, y) = world (X, Y), normal +Z
        plane "YZ": sketch (x, y) = world (Y, Z), normal +X
        plane "XZ": loops are given in world (X, Z); SolidCraft's XZ sketch has y = -Z, normal +Y
        """
        name = self._name(name)
        self.add("sketch.create", plane=plane, offset=r6(offset), name=name)
        for lp in loops:
            if plane == "XZ":
                lp = _map_loop(lp, lambda q: (q[0], -q[1]), True)
            self.cmds.extend([lp] if isinstance(lp, dict) else lp.commands())
        self.add("sketch.finish")
        return name

    def extrude(self, name, plane, a0, a1, loops, op="join", body=None):
        """Sketch on `plane` at a0 and extrude to a1 (along the plane normal)."""
        name = self._name(name)
        sk = self.sketch(plane, a0, loops, f"{name} sketch")
        prm = {"sketch": sk, "distance": r6(a1 - a0), "name": name}
        self._op(prm, op, body)
        self.cmds.append({"command": "solid.extrude", "params": prm})
        return name

    def extrude_z(self, name, loops, z0, z1, op="join", **kw):
        return self.extrude(name, "XY", z0, z1, loops, op, **kw)

    def extrude_x(self, name, loops_yz, x0, x1, op="join", **kw):
        return self.extrude(name, "YZ", x0, x1, loops_yz, op, **kw)

    def extrude_y(self, name, loops_xz, y0, y1, op="join", **kw):
        return self.extrude(name, "XZ", y0, y1, loops_xz, op, **kw)

    # primitives ----------------------------------------------------------------
    def box(self, name, x0, x1, y0, y1, z0, z1, op="join", body=None):
        name = self._name(name)
        prm = {"length": r6(x1 - x0), "width": r6(y1 - y0), "height": r6(z1 - z0),
               "center": p3(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2)), "name": name}
        self._op(prm, op, body)
        self.cmds.append({"command": "solid.box", "params": prm})
        return name

    def cylinder(self, name, base, r, h, axis="Z", op="join", body=None):
        name = self._name(name)
        prm = {"diameter": r6(2 * r), "height": r6(h), "base": p3(base), "axis": axis, "name": name}
        self._op(prm, op, body)
        self.cmds.append({"command": "solid.cylinder", "params": prm})
        return name

    # features ------------------------------------------------------------------
    def fillet(self, name, edges, r, tangent_chain=True):
        name = self._name(name)
        prm = {"edges": [p3(e) for e in edges], "radius": r6(r), "name": name, "body": self.body}
        if not tangent_chain:
            prm["tangent_chain"] = False
        self.cmds.append({"command": "solid.fillet", "params": prm})
        return name

    def chamfer(self, name, edges, d, tangent_chain=True):
        name = self._name(name)
        prm = {"edges": [p3(e) for e in edges], "distance": r6(d), "name": name, "body": self.body}
        if not tangent_chain:
            prm["tangent_chain"] = False
        self.cmds.append({"command": "solid.chamfer", "params": prm})
        return name

    def mirror(self, name, features, plane):
        """Mirror features at a world plane (XY, YZ or XZ through the origin)."""
        name = self._name(name)
        self.add("solid.mirror", features=list(features), plane=plane, name=name)
        return name

    def pattern(self, name, features, dir1, count1, spacing1, dir2=None, count2=None, spacing2=None):
        name = self._name(name)
        prm = {"features": list(features), "dir1": list(dir1), "count1": count1, "spacing1": r6(spacing1),
               "name": name}
        if dir2:
            prm.update(dir2=list(dir2), count2=count2, spacing2=r6(spacing2))
        self.cmds.append({"command": "solid.pattern.rectangular", "params": prm})
        return name

    def circular_pattern(self, name, features, origin, direction, count):
        name = self._name(name)
        self.add("solid.pattern.circular", features=list(features),
                 axis={"origin": p3(origin), "dir": list(direction)}, count=count, name=name)
        return name

    def print_face(self, point):
        self.add("body.print_face", body=self.body, point=p3(point))

    def json(self) -> str:
        """One command per line - readable and diff-friendly."""
        body = ",\n".join("  " + json.dumps(c, separators=(", ", ": ")) for c in self.cmds)
        return '{"commands": [\n' + body + "\n]}\n"
