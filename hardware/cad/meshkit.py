"""Minimal mesh toolkit: extrusion of 2D polygons (with holes), lofts, rings,
gear profiles, STL export. Requires only numpy.

Every primitive is a closed, consistently oriented solid on its own.
Several solids of one part may overlap; slicers (Bambu Studio, PrusaSlicer,
Orca) merge overlapping shells when slicing.
"""
from __future__ import annotations

import math
import struct

import numpy as np


# --------------------------------------------------------------------------- 2D
def area(p) -> float:
    p = np.asarray(p, float)
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.sum(x * np.roll(y, -1) - np.roll(x, -1) * y))


def ccw(p):
    p = np.asarray(p, float)
    return p if area(p) > 0 else p[::-1].copy()


def cw(p):
    p = np.asarray(p, float)
    return p if area(p) < 0 else p[::-1].copy()


def rect(x0, y0, x1, y1):
    return np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]], float)


def rrect(x0, y0, x1, y1, r, seg=8):
    """Rectangle with rounded corners."""
    if r <= 0:
        return rect(x0, y0, x1, y1)
    pts = []
    for cx, cy, a0 in ((x1 - r, y0 + r, -90), (x1 - r, y1 - r, 0),
                       (x0 + r, y1 - r, 90), (x0 + r, y0 + r, 180)):
        for i in range(seg + 1):
            a = math.radians(a0 + 90 * i / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return np.array(pts, float)


def circle(cx, cy, r, n=48):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    return np.stack([cx + r * np.cos(a), cy + r * np.sin(a)], 1)


def teardrop(cx, cy, r, up=(0.0, 1.0), n=48):
    """Round hole with a 45° tip pointing 'up' (print direction) - prints without support."""
    ux, uy = up
    a_up = math.atan2(uy, ux)
    pts = []
    for i in range(n + 1):
        a = a_up + math.radians(45) + i * math.radians(270) / n
        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    pts.append((cx + r * math.sqrt(2) * ux, cy + r * math.sqrt(2) * uy))
    return np.array(pts, float)


def d_shape(r, flat, n=96):
    """Circle of radius r with a flat at y = -flat (D profile), centred at 0,0."""
    pts = []
    a0 = math.asin(-flat / r)          # angle where the circle meets the flat
    a1 = math.pi - a0
    # arc from a0 counter-clockwise to a1 (over the top)
    for i in range(n + 1):
        a = a0 + (a1 - a0 + 2 * math.pi) % (2 * math.pi) * i / n
        pts.append((r * math.cos(a), r * math.sin(a)))
    return np.array(pts, float)


def two_flat(r, half, n=96):
    """Circle with two parallel flats at x = ±half (28BYJ-48 motor shaft)."""
    pts = []
    b = math.acos(half / r)
    for s in (0, 1):
        c = 0 if s == 0 else math.pi
        for i in range(n // 2 + 1):
            a = c + b + (math.pi - 2 * b) * i / (n // 2)
            pts.append((r * math.cos(a), r * math.sin(a)))
    return np.array(pts, float)


# ------------------------------------------------------------ triangulation
def _cross(o, a, b):
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _in_tri(p, a, b, c, eps=1e-12):
    d1 = _cross(a, b, p)
    d2 = _cross(b, c, p)
    d3 = _cross(c, a, p)
    return d1 >= -eps and d2 >= -eps and d3 >= -eps


def _same(p, q, eps=1e-9):
    return abs(p[0] - q[0]) < eps and abs(p[1] - q[1]) < eps


def _seg_cross(p1, p2, q1, q2, eps=1e-12):
    """Proper intersection of two segments (touching at end points does not count)."""
    d1 = _cross(q1, q2, p1)
    d2 = _cross(q1, q2, p2)
    d3 = _cross(p1, p2, q1)
    d4 = _cross(p1, p2, q2)
    return ((d1 > eps and d2 < -eps) or (d1 < -eps and d2 > eps)) and \
           ((d3 > eps and d4 < -eps) or (d3 < -eps and d4 > eps))


def _in_sector(A, Q, B, M):
    """Is direction Q->M inside the interior angle at vertex Q (CCW polygon, A before Q, B after Q)?"""
    if _cross(A, Q, B) >= 0:
        return _cross(A, Q, M) > 0 and _cross(Q, B, M) > 0
    return _cross(A, Q, M) > 0 or _cross(Q, B, M) > 0


def triangulate(outer, holes=()):
    """Ear clipping; holes are connected through visible bridges. Returns (V, T), T counter-clockwise."""
    outer = ccw(outer)
    holes = [cw(h) for h in holes]
    V = [tuple(p) for p in outer]
    poly = list(range(len(V)))
    hl = []
    for h in holes:
        base = len(V)
        V.extend(tuple(p) for p in h)
        hl.append(list(range(base, base + len(h))))
    hl.sort(key=lambda idx: -max(V[i][0] for i in idx))
    for hn, hidx in enumerate(hl):
        others = hl[hn + 1:]
        best = None
        for mloc, mi in enumerate(hidx):
            M = V[mi]
            n = len(poly)
            order = sorted(range(n), key=lambda k: (V[poly[k]][0] - M[0]) ** 2 + (V[poly[k]][1] - M[1]) ** 2)
            for k in order:
                Q = V[poly[k]]
                d2 = (Q[0] - M[0]) ** 2 + (Q[1] - M[1]) ** 2
                if best is not None and d2 >= best[0]:
                    break
                if not _in_sector(V[poly[k - 1]], Q, V[poly[(k + 1) % n]], M):
                    continue
                # sector at hole vertex M (hole is CW, material outside)
                hm = len(hidx)
                Ah, Bh = V[hidx[mloc - 1]], V[hidx[(mloc + 1) % hm]]
                if not _in_sector(Ah, M, Bh, Q):
                    continue
                ok = True
                for j in range(n):
                    a, b = V[poly[j]], V[poly[(j + 1) % n]]
                    if _seg_cross(M, Q, a, b):
                        ok = False
                        break
                if ok:
                    for L in [hidx] + others:
                        m_ = len(L)
                        for j in range(m_):
                            if _seg_cross(M, Q, V[L[j]], V[L[(j + 1) % m_]]):
                                ok = False
                                break
                        if not ok:
                            break
                if ok:
                    best = (d2, mloc, k)
                    break
        if best is None:
            raise ValueError("no bridge to hole found")
        _, mloc, k = best
        ring = hidx[mloc:] + hidx[:mloc]
        V.append(V[ring[0]])
        m_dup = len(V) - 1
        V.append(V[poly[k]])
        p_dup = len(V) - 1
        poly = poly[:k + 1] + ring + [m_dup, p_dup] + poly[k + 1:]

    T = []
    idx = poly[:]
    forced = 0
    while len(idx) > 3:
        n = len(idx)
        clipped = False
        for i in range(n):
            ia, ib, ic = idx[i - 1], idx[i], idx[(i + 1) % n]
            a, b, c = V[ia], V[ib], V[ic]
            if _cross(a, b, c) <= 1e-12:
                continue
            ok = True
            for j in idx:
                if j in (ia, ib, ic):
                    continue
                q = V[j]
                if _same(q, a) or _same(q, b) or _same(q, c):
                    continue
                if _in_tri(q, a, b, c):
                    ok = False
                    break
            if ok:
                T.append((ia, ib, ic))
                del idx[i]
                clipped = True
                break
        if not clipped:
            n = len(idx)
            k = min(range(n), key=lambda i: abs(_cross(V[idx[i - 1]], V[idx[i]], V[idx[(i + 1) % n]])))
            if abs(_cross(V[idx[k - 1]], V[idx[k]], V[idx[(k + 1) % n]])) > 1e-9:
                forced += 1
                if forced > 3:
                    raise RuntimeError("triangulation failed")
                T.append((idx[k - 1], idx[k], idx[(k + 1) % n]))
            del idx[k]
    if len(idx) == 3 and _cross(V[idx[0]], V[idx[1]], V[idx[2]]) > 1e-12:
        T.append(tuple(idx))
    # area check
    Vn = np.array(V, float)
    got = sum(_cross(Vn[a], Vn[b], Vn[c]) / 2 for a, b, c in T)
    exp = area(outer) - sum(abs(area(h)) for h in holes)
    if abs(got - exp) > 1e-6 * max(1.0, abs(exp)):
        raise RuntimeError(f"triangulation incomplete: {got} instead of {exp}")
    return Vn, T


# --------------------------------------------------------------------- 3D Mesh
class Mesh:
    def __init__(self, tris=None):
        self.shells: list[np.ndarray] = []
        if tris is not None:
            self.shells.append(np.asarray(tris, float))

    def add(self, other: "Mesh"):
        self.shells.extend(other.shells)
        return self

    def __iadd__(self, other):
        return self.add(other)

    def __add__(self, other):
        m = Mesh()
        m.shells = self.shells + other.shells
        return m

    def copy(self):
        m = Mesh()
        m.shells = [s.copy() for s in self.shells]
        return m

    def map(self, M, t=(0, 0, 0)):
        """Linear map p' = M p + t; reflections flip the triangle winding."""
        M = np.asarray(M, float)
        t = np.asarray(t, float)
        flip = np.linalg.det(M) < 0
        out = Mesh()
        for s in self.shells:
            q = s @ M.T + t
            if flip:
                q = q[:, ::-1, :]
            out.shells.append(q)
        return out

    def move(self, dx=0, dy=0, dz=0):
        return self.map(np.eye(3), (dx, dy, dz))

    def rot_x(self, deg):
        a = math.radians(deg)
        c, s = math.cos(a), math.sin(a)
        return self.map([[1, 0, 0], [0, c, -s], [0, s, c]])

    def rot_y(self, deg):
        a = math.radians(deg)
        c, s = math.cos(a), math.sin(a)
        return self.map([[c, 0, s], [0, 1, 0], [-s, 0, c]])

    def rot_z(self, deg):
        a = math.radians(deg)
        c, s = math.cos(a), math.sin(a)
        return self.map([[c, -s, 0], [s, c, 0], [0, 0, 1]])

    def all(self):
        return np.concatenate(self.shells) if self.shells else np.zeros((0, 3, 3))

    def bounds(self):
        a = self.all().reshape(-1, 3)
        return a.min(0), a.max(0)

    def on_bed(self):
        """Centred in x/y, bottom at z = 0."""
        lo, hi = self.bounds()
        return self.move(-(lo[0] + hi[0]) / 2, -(lo[1] + hi[1]) / 2, -lo[2])

    def save_stl(self, path, name="part"):
        tris = self.all()
        with open(path, "wb") as f:
            f.write(name.encode()[:80].ljust(80, b" "))
            f.write(struct.pack("<I", len(tris)))
            for t in tris:
                n = np.cross(t[1] - t[0], t[2] - t[0])
                ln = np.linalg.norm(n)
                n = n / ln if ln > 0 else n
                f.write(struct.pack("<12fH", *n, *t[0], *t[1], *t[2], 0))


def extrude(outer, holes=(), z0=0.0, z1=1.0):
    """Prism from a polygon (with holes) between z0 and z1 along z."""
    V, T = triangulate(outer, holes)
    tris = []
    for a, b, c in T:
        tris.append([[*V[a], z1], [*V[b], z1], [*V[c], z1]])
        tris.append([[*V[a], z0], [*V[c], z0], [*V[b], z0]])
    loops = [ccw(outer)] + [cw(h) for h in holes]
    for L in loops:
        n = len(L)
        for i in range(n):
            p, q = L[i], L[(i + 1) % n]
            tris.append([[*p, z0], [*q, z0], [*q, z1]])
            tris.append([[*p, z0], [*q, z1], [*p, z1]])
    return Mesh(np.array(tris, float))


def loft(outer0, outer1, holes=(), z0=0.0, z1=1.0):
    """Like extrude, but the outline blends linearly from outer0 (z0) to outer1 (z1) (chamfers).
    outer0/outer1 must have the same number of corresponding points."""
    o0, o1 = np.asarray(outer0, float), np.asarray(outer1, float)
    if area(o0) < 0:
        o0, o1 = o0[::-1].copy(), o1[::-1].copy()
    V0, T0 = triangulate(o0, holes)
    V1, T1 = triangulate(o1, holes)
    tris = []
    for a, b, c in T1:
        tris.append([[*V1[a], z1], [*V1[b], z1], [*V1[c], z1]])
    for a, b, c in T0:
        tris.append([[*V0[a], z0], [*V0[c], z0], [*V0[b], z0]])
    n = len(o0)
    for i in range(n):
        j = (i + 1) % n
        tris.append([[*o0[i], z0], [*o0[j], z0], [*o1[j], z1]])
        tris.append([[*o0[i], z0], [*o1[j], z1], [*o1[i], z1]])
    for h in holes:
        L = cw(h)
        m = len(L)
        for i in range(m):
            p, q = L[i], L[(i + 1) % m]
            tris.append([[*p, z0], [*q, z0], [*q, z1]])
            tris.append([[*p, z0], [*q, z1], [*p, z1]])
    return Mesh(np.array(tris, float))


def loft2(outer0, outer1, holes0=(), holes1=(), z0=0.0, z1=1.0):
    """Loft in which the holes may change as well (chamfered holes).
    Corresponding contours must have the same number of points."""
    o0, o1 = np.asarray(outer0, float), np.asarray(outer1, float)
    if area(o0) < 0:
        o0, o1 = o0[::-1].copy(), o1[::-1].copy()
    h0 = [np.asarray(h, float) for h in holes0]
    h1 = [np.asarray(h, float) for h in holes1]
    h0n, h1n = [], []
    for a, b in zip(h0, h1):
        if area(a) > 0:
            a, b = a[::-1].copy(), b[::-1].copy()
        h0n.append(a)
        h1n.append(b)
    V0, T0 = triangulate(o0, h0n)
    V1, T1 = triangulate(o1, h1n)
    tris = []
    for a, b, c in T1:
        tris.append([[*V1[a], z1], [*V1[b], z1], [*V1[c], z1]])
    for a, b, c in T0:
        tris.append([[*V0[a], z0], [*V0[c], z0], [*V0[b], z0]])
    for L0, L1 in [(o0, o1)] + list(zip(h0n, h1n)):
        n = len(L0)
        for i in range(n):
            j = (i + 1) % n
            tris.append([[*L0[i], z0], [*L0[j], z0], [*L1[j], z1]])
            tris.append([[*L0[i], z0], [*L1[j], z1], [*L1[i], z1]])
    return Mesh(np.array(tris, float))


def ring(outer, inner, z0, z1):
    """Prism between two loops with the same point count (both CCW, angle-aligned)."""
    o = np.asarray(outer, float)
    i_ = np.asarray(inner, float)
    n = len(o)
    tris = []
    for k in range(n):
        k2 = (k + 1) % n
        o0, o1, i0, i1 = o[k], o[k2], i_[k], i_[k2]
        # top
        tris.append([[*i0, z1], [*o0, z1], [*o1, z1]])
        tris.append([[*i0, z1], [*o1, z1], [*i1, z1]])
        # bottom
        tris.append([[*i0, z0], [*o1, z0], [*o0, z0]])
        tris.append([[*i0, z0], [*i1, z0], [*o1, z0]])
        # outside
        tris.append([[*o0, z0], [*o1, z0], [*o1, z1]])
        tris.append([[*o0, z0], [*o1, z1], [*o0, z1]])
        # inside
        tris.append([[*i1, z0], [*i0, z0], [*i0, z1]])
        tris.append([[*i1, z0], [*i0, z1], [*i1, z1]])
    return Mesh(np.array(tris, float))


def radial_resample(poly, n=1440):
    """Resample a star-shaped polygon (around 0,0) at n evenly spaced angles (CCW)."""
    P = np.asarray(poly, float)
    A = P
    B = np.roll(P, -1, axis=0)
    th = np.linspace(0, 2 * math.pi, n, endpoint=False)
    d = np.stack([np.cos(th), np.sin(th)], 1)           # n x 2
    e = B - A                                            # m x 2
    # ray t*d = A + s*e  ->  solve for t, s
    den = d[:, None, 0] * e[None, :, 1] - d[:, None, 1] * e[None, :, 0]
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (A[None, :, 0] * e[None, :, 1] - A[None, :, 1] * e[None, :, 0]) / den
        s = (A[None, :, 0] * d[:, None, 1] - A[None, :, 1] * d[:, None, 0]) / den
    ok = (np.abs(den) > 1e-12) & (s >= -1e-9) & (s <= 1 + 1e-9) & (t > 0)
    t = np.where(ok, t, np.inf)
    r = t.min(axis=1)
    if not np.all(np.isfinite(r)):
        raise ValueError("polygon is not star-shaped")
    return d * r[:, None]


def involute_gear(module, z, backlash=0.1, pa=20.0, steps=12):
    """Outline of a spur gear (involute), centred at 0,0."""
    r = module * z / 2
    ra = r + module
    rf = r - 1.25 * module
    rb = r * math.cos(math.radians(pa))
    inv = lambda a: math.tan(a) - a
    a_p = math.acos(rb / r)
    half = (math.pi * module / 2 - backlash) / (2 * r) + inv(a_p)

    def psi(rr):
        rr = max(rr, rb)
        return half - inv(math.acos(rb / rr))

    pts = []
    r_start = max(rb, rf)
    for i in range(z):
        c = 2 * math.pi * i / z
        flank = [r_start + (ra - r_start) * k / steps for k in range(steps + 1)]
        right = [(rr, c - psi(rr)) for rr in flank]
        left = [(rr, c + psi(rr)) for rr in reversed(flank)]
        if rf < rb:
            right = [(rf, c - psi(rb))] + right
            left = left + [(rf, c + psi(rb))]
        for rr, a in right + left:
            pts.append((rr * math.cos(a), rr * math.sin(a)))
    return np.array(pts, float)


# ---------------------------------------------------------------------- checks
def check_shell(tris, tol=1e-6):
    """Every edge exactly twice in opposite directions -> closed and oriented. Returns (open edges, volume)."""
    q = np.round(tris / tol).astype(np.int64)
    edges = {}
    for t in q:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            ka, kb = tuple(t[a]), tuple(t[b])
            if ka == kb:
                continue
            edges[(ka, kb)] = edges.get((ka, kb), 0) + 1
    bad = 0
    for (ka, kb), cnt in edges.items():
        if edges.get((kb, ka), 0) != cnt:
            bad += 1
    v = float(np.sum(np.einsum("ij,ij->i", tris[:, 0], np.cross(tris[:, 1], tris[:, 2])))) / 6
    return bad, v
