"""Simple orthographic z-buffer renderer for clean preview images (numpy + Pillow)."""
import numpy as np
from PIL import Image
import matplotlib.colors as mc


def view_matrix(elev, azim):
    e, a = np.radians(elev), np.radians(azim)
    # camera direction (towards the viewer)
    d = np.array([np.cos(e) * np.cos(a), np.cos(e) * np.sin(a), np.sin(e)])
    up = np.array([0, 0, 1.0])
    right = np.cross(up, d); right /= np.linalg.norm(right)
    up2 = np.cross(d, right)
    return np.stack([right, up2, d])   # rows: x, y, depth (larger = closer)


def render(items, elev=25, azim=-60, size=(1100, 850), light=(0.35, -0.55, 0.75), bg=(255, 255, 255), margin=0.06):
    R = view_matrix(elev, azim)
    T_all, C_all = [], []
    L = np.array(light, float); L /= np.linalg.norm(L)
    for color, mesh in items:
        t = mesh.all()
        if len(t) == 0:
            continue
        n = np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0])
        ln = np.linalg.norm(n, axis=1, keepdims=True)
        n = np.divide(n, ln, out=np.zeros_like(n), where=ln > 0)
        shade = 0.42 + 0.58 * np.abs(n @ L)
        base = np.array(mc.to_rgb(color))
        T_all.append(t @ R.T)
        C_all.append(np.clip(base[None] * shade[:, None], 0, 1))
    T = np.concatenate(T_all); C = np.concatenate(C_all)
    W, Hh = size
    pts = T.reshape(-1, 3)
    lo, hi = pts[:, :2].min(0), pts[:, :2].max(0)
    scale = min(W * (1 - 2 * margin) / (hi[0] - lo[0]), Hh * (1 - 2 * margin) / (hi[1] - lo[1]))
    off = np.array([W / 2, Hh / 2]) - scale * (lo + hi) / 2
    P = T.copy()
    P[:, :, 0] = T[:, :, 0] * scale + off[0]
    P[:, :, 1] = Hh - (T[:, :, 1] * scale + off[1])
    zbuf = np.full((Hh, W), -np.inf)
    img = np.ones((Hh, W, 3)) * np.array(bg) / 255.0
    for k in range(len(P)):
        tri = P[k]
        x0 = max(int(np.floor(tri[:, 0].min())), 0); x1 = min(int(np.ceil(tri[:, 0].max())), W - 1)
        y0 = max(int(np.floor(tri[:, 1].min())), 0); y1 = min(int(np.ceil(tri[:, 1].max())), Hh - 1)
        if x1 < x0 or y1 < y0:
            continue
        xs, ys = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
        (ax, ay, az), (bx, by, bz), (cx, cy, cz) = tri
        den = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy)
        if abs(den) < 1e-12:
            continue
        w0 = ((by - cy) * (xs - cx) + (cx - bx) * (ys - cy)) / den
        w1 = ((cy - ay) * (xs - cx) + (ax - cx) * (ys - cy)) / den
        w2 = 1 - w0 - w1
        m = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
        if not m.any():
            continue
        z = w0 * az + w1 * bz + w2 * cz
        sub = zbuf[y0:y1 + 1, x0:x1 + 1]
        upd = m & (z > sub)
        sub[upd] = z[upd]
        img[y0:y1 + 1, x0:x1 + 1][upd] = C[k]
    # highlight edges (depth discontinuities)
    zb = np.where(np.isfinite(zbuf), zbuf, np.nan)
    gx = np.abs(np.diff(np.nan_to_num(zb, nan=-1e3), axis=1, prepend=0))
    gy = np.abs(np.diff(np.nan_to_num(zb, nan=-1e3), axis=0, prepend=0))
    edge = (gx > 1.5 / 1) | (gy > 1.5 / 1)
    img[edge] *= 0.55
    return Image.fromarray((img * 255).astype(np.uint8))
