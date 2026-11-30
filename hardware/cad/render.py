"""Preview images of the assembly and a sheet of all printed parts.

Usage:  python render.py [output_dir]      (default: ../images)
Requires numpy and Pillow.
"""
import os
import sys

from PIL import Image, ImageDraw, ImageFont

import lifting_platform as lp
import meshkit as mk
from raster import render

ASSEMBLY_COLORS = {
    "housing": "#C9C7BE", "cover": "#8F8D86", "platform": "#5DCAA5", "column": "#E2E0D8",
    "rack": "#1D9E75", "pinion": "#EF9F27", "shaft": "#BA7517", "coupling": "#FAC775",
    "carrier": "#F5C4B3", "slider": "#AFA9EC", "motor_dummy": "#85B7EB",
    "pcb_dummy": "#97C459", "esp_dummy": "#7F77DD", "antenna_dummy": "#378ADD",
}
PART_COLORS = {
    "01": "#C9C7BE", "02": "#8F8D86", "03": "#5DCAA5", "04": "#E2E0D8", "05": "#1D9E75",
    "06": "#EF9F27", "07": "#BA7517", "08": "#FAC775", "09": "#F5C4B3", "10": "#AFA9EC",
}
FONT = "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"


def color_for(name):
    for key, c in ASSEMBLY_COLORS.items():
        if name.startswith(key):
            return c
    return "#CCCCCC"


def font(size):
    try:
        return ImageFont.truetype(FONT, size)
    except OSError:
        return ImageFont.load_default()


def keep_shells(mesh, pred):
    """New mesh with only the shells for which pred(shell) is true."""
    out = mk.Mesh()
    out.shells = [s for s in mesh.shells if pred(s)]
    return out


def cut_front(mesh, y):
    """Remove all triangles whose centroid lies in front of y (section view)."""
    out = mk.Mesh()
    for s in mesh.shells:
        keep = s[:, :, 1].mean(1) > y
        if keep.any():
            out.shells.append(s[keep])
    return out


def assembly_views(out):
    parts = lp.assembly(z_plat=lp.ZP0 + lp.STROKE / 2)
    hidden = ("pcb_dummy", "esp_dummy", "motor_dummy")
    render([(color_for(k), v) for k, v in parts.items() if k not in hidden], 24, -58) \
        .save(os.path.join(out, "assembly.png"))

    # inside view: front wall and cover removed, seen from the front, below
    housing = keep_shells(parts["housing"], lambda s: s[:, :, 1].mean() > -72.0)
    items = [(color_for(k), housing if k == "housing" else v) for k, v in parts.items() if k != "cover"]
    render(items, -18, -70).save(os.path.join(out, "inside_from_below.png"))

    # section at y = -12.5, seen from the front
    sectioned = ("housing", "cover", "platform", "carrier", "antenna_dummy")
    items = [(color_for(k), cut_front(v, -12.5) if k in sectioned or k.startswith("column") else v)
             for k, v in parts.items()]
    render(items, 8, -90).save(os.path.join(out, "section_front.png"))


def parts_sheet(out, tile=(520, 400)):
    tiles = []
    for name, (fn, qty, orient) in lp.PRINT_PARTS.items():
        m = fn().on_bed()
        img = render([(PART_COLORS[name[:2]], m)], 32, -55, size=tile)
        d = ImageDraw.Draw(img)
        lo, hi = m.bounds()
        sz = hi - lo
        d.text((10, 8), f"{name}  ({qty}x)", fill=(20, 20, 20), font=font(17))
        d.text((10, 32), f"{sz[0]:.0f} x {sz[1]:.0f} x {sz[2]:.0f} mm, {orient}",
               fill=(90, 90, 90), font=font(13))
        tiles.append(img)
    w, h = tile
    sheet = Image.new("RGB", (w * 2, h * ((len(tiles) + 1) // 2)), "white")
    for i, t in enumerate(tiles):
        sheet.paste(t, ((i % 2) * w, (i // 2) * h))
    sheet.save(os.path.join(out, "print_parts.png"))


if __name__ == "__main__":
    here = os.path.dirname(os.path.abspath(__file__))
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(here, "..", "images")
    os.makedirs(out, exist_ok=True)
    assembly_views(out)
    parts_sheet(out)
    print("images written to", os.path.abspath(out))
