"""
Build the three hazard cans from the Fusion can body: re-origin it on its centre and
add a sticker (coloured) and a raised symbol + word (black) on the front and back.
The jaws close along Y, so the stickers sit on +X and -X, clear of the jaws.

    python cad/make_cans.py 2.0      # 2.0 = can scale (same as the gripper scale)

Writes matlab/scene/can{1,2,3}_{body,sticker,symbol}.stl in metres.
Needs: pip install trimesh shapely mapbox_earcut matplotlib
"""
import os, sys, numpy as np, trimesh
from shapely.geometry import Point, Polygon, box, MultiPolygon
from shapely.ops import unary_union
from shapely import affinity
from matplotlib.textpath import TextPath
from matplotlib.font_manager import FontProperties

here = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(here, "cans", "Radioactive_Can_fusion.stl")
OUT = os.path.join(here, "..", "matlab", "scene")
NAMES = ["flammable", "radioactive", "toxic"]
WORDS = ["FLAMMABLE", "RADIOACTIVE", "TOXIC"]

R_LABEL = 25.5          # radius of the can's label band (mm)
Z_BAND = (25.0, 65.0)   # label band, measured from the can bottom
STICK_T, SYM_T = 0.3, 0.45   # sticker and symbol thickness (stay inside the 26.5 rib radius)
HALF_ANGLE = np.radians(62)   # each sticker spans +-62 deg around +X / -X


def trefoil(r=10.0):
    blades = []
    for a in (90, 210, 330):
        ang = np.radians(np.linspace(a - 30, a + 30, 25))
        outer = [(r * np.cos(t), r * np.sin(t)) for t in ang]
        inner = [(0.3 * r * np.cos(t), 0.3 * r * np.sin(t)) for t in ang[::-1]]
        blades.append(Polygon(outer + inner))
    return unary_union(blades + [Point(0, 0).buffer(0.2 * r, 32)])


def flame(r=10.0):
    s = r / 15
    outer = Polygon([(0, 15), (4, 8), (9, 4), (8, -4), (6, -10), (0, -12), (-6, -10), (-8, -4),
                     (-7, 3), (-4, 6), (-4, 1), (-1, 4)]).buffer(0.8).buffer(-0.4)
    inner = Polygon([(0, 4), (3, -2), (2, -8), (0, -9), (-2, -8), (-3, -3)])
    base = box(-11, -15, 11, -13)
    return affinity.scale(unary_union([outer.difference(inner), base]), s, s, origin=(0, 0))


def skull(r=10.0):
    s = r / 15
    head = unary_union([Point(0, 4).buffer(8.5, 48), box(-5, -6, 5, 0)])
    holes = unary_union([Point(-3.6, 4).buffer(2.6, 24), Point(3.6, 4).buffer(2.6, 24),
                         Polygon([(0, 0.5), (-1.3, -2), (1.3, -2)]),
                         box(-3.0, -6, -2.2, -3), box(-0.4, -6, 0.4, -3), box(2.2, -6, 3.0, -3)])
    bones = []
    for a in (35, -35):
        bar = affinity.rotate(box(-15, -1.2, 15, 1.2), a, origin=(0, 0))
        t = np.radians(a)
        ends = [Point(sx * 15 * np.cos(t), sx * 15 * np.sin(t)).buffer(1.9, 16) for sx in (-1, 1)]
        bones.append(affinity.translate(unary_union([bar] + ends), 0, -6))
    shape = unary_union([head.difference(holes)] + [b.difference(head.buffer(0.8)) for b in bones])
    return affinity.scale(shape, s, s, origin=(0, 0))


def word(text, height=4.2):
    tp = TextPath((0, 0), text, size=height, prop=FontProperties(family="DejaVu Sans", weight="bold"))
    polys = []
    for ring in tp.to_polygons(closed_only=True):
        if len(ring) >= 3:
            polys.append(Polygon(ring).buffer(0))
    # letters with holes: even-odd fill
    shape = Polygon()
    for p in polys:
        shape = shape.symmetric_difference(p)
    minx, miny, maxx, maxy = shape.bounds
    return affinity.translate(shape, -(minx + maxx) / 2, -(miny + maxy) / 2)


def wrap(poly2d, r0, t, centre_angle, edge=2.5):
    """Extrude a 2D shape (u = arc length mm, v = height mm) by t and wrap it on a cylinder."""
    geoms = poly2d.geoms if isinstance(poly2d, MultiPolygon) else [poly2d]
    meshes = []
    for g in geoms:
        if g.is_empty or g.area < 1e-3:
            continue
        m = trimesh.creation.extrude_polygon(g, t)
        m = m.subdivide_to_size(max_edge=edge, max_iter=12)
        v = m.vertices.copy(); u, z, h = v[:, 0], v[:, 1], v[:, 2]
        ang = centre_angle + u / r0
        rr = r0 + h
        m.vertices = np.c_[rr * np.cos(ang), rr * np.sin(ang), z]
        m.fix_normals()
        meshes.append(m)
    return trimesh.util.concatenate(meshes)


def build(scale):
    body = trimesh.load(SRC)
    c = (body.bounds[0] + body.bounds[1]) / 2
    body.apply_translation(-c)                   # origin on the can centre, Z up
    zc = (Z_BAND[0] + Z_BAND[1]) / 2 - 45.0     # band centre, measured from the can centre
    band_h = Z_BAND[1] - Z_BAND[0] - 4           # sticker 2 mm in from the band edges
    arc = 2 * HALF_ANGLE * R_LABEL
    sticker2d = box(-arc / 2, -band_h / 2, arc / 2, band_h / 2).buffer(-2).buffer(2)
    symbols = [flame, trefoil, skull]
    os.makedirs(OUT, exist_ok=True)
    for i, name in enumerate(NAMES):
        sym = affinity.translate(symbols[i](10.5), 0, 4.5)
        txt = word(WORDS[i], 4.0 if len(WORDS[i]) < 10 else 3.6)
        txt = affinity.translate(txt, 0, -11.5)
        art = unary_union([sym, txt])
        stick, symm = [], []
        for side in (0.0, np.pi):                 # front (+X) and back (-X)
            st = wrap(sticker2d, R_LABEL + 0.05, STICK_T, side, edge=4.0); st.apply_translation([0, 0, zc])
            sy = wrap(art, R_LABEL + 0.05 + STICK_T + 0.02, SYM_T, side); sy.apply_translation([0, 0, zc])
            stick.append(st); symm.append(sy)
        parts = {"body": body, "sticker": trimesh.util.concatenate(stick),
                 "symbol": trimesh.util.concatenate(symm)}
        for k, m in parts.items():
            m = m.copy(); m.apply_scale(scale * 0.001)
            m.export(os.path.join(OUT, f"can{i+1}_{k}.stl"))
    print(f"cans written at scale {scale}: diameter {53*scale:.0f} mm, height {90*scale:.0f} mm")


if __name__ == "__main__":
    build(float(sys.argv[1]) if len(sys.argv) > 1 else 2.0)
