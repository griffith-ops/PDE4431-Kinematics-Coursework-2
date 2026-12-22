"""
scene.py - The work cell: the three objects, where they are picked from, the three
shelf stations, the gripper jaws, and simple mesh builders for drawing them.

Everything here is my own design (the brief only asks for three objects on the floor
and three shelves at different heights and locations): three hazard cans (flammable,
radioactive, toxic), each put in its own cubby of the shelf on a different level.

Units: metres and radians.
"""
import numpy as np
import robot

# ---------------------------------------------------------------------------
# Objects: three hazard cans built from my Fusion can body (Ø53 x 90 mm), scaled up
# by CAN_SCALE together with the gripper so they read well next to the arm.
# "width" is the size the jaws close on, "height" is vertical. The object's centre is
# the grip point (the IK puts the grip centre on it). The detailed can meshes with
# stickers are made by cad/make_cans.py; the Python view draws a plain cylinder.
# ---------------------------------------------------------------------------
CAN_SCALE = robot.GRIPPER_SCALE
CAN_W, CAN_H = 0.053 * CAN_SCALE, 0.090 * CAN_SCALE
OBJECTS_SPEC = [
    {"name": "Flammable Can",   "shape": "cylinder", "width": CAN_W, "height": CAN_H,
     "colour": "#d62728", "pick": (1.18, -0.55)},
    {"name": "Radioactive Can", "shape": "cylinder", "width": CAN_W, "height": CAN_H,
     "colour": "#ffd21a", "pick": (1.30,  0.00)},
    {"name": "Toxic Can",       "shape": "cylinder", "width": CAN_W, "height": CAN_H,
     "colour": "#7ccc2e", "pick": (1.18,  0.55)},
]

# Shelf: my Fusion 360 bookcase (cad/shelf/Shelf_fusion.stl, mm) - a 3 x 3 cubby frame
# with a sign plate on top. It is scaled by the same factor as the cans and gripper and
# stands on the floor on the -X side of the robot, open front facing the robot (+X).
# The cubbies have roofs, so the cans are put in from the side: the gripper stays
# level (pitch 0) and slides straight in, instead of coming down from above.
SHELF_STL = "cad/shelf/Shelf_fusion.stl"
SHELF_SCALE = robot.GRIPPER_SCALE
SHELF_FRONT_X = -1.00                       # world x of the shelf's open front face
SHELF_ORIGIN_MM = np.array([-425.97, -3500.0, 3124.28])   # front-bottom-centre in the STL
CUBBY_X_MM = [-725.0, -425.0, -125.0]       # cubby centres (left, middle, right in the STL)
CUBBY_FLOOR_MM = [3140.0, 3440.0, 3740.0]   # top of the bottom, 2nd and 3rd boards
CAN_DEPTH = 0.13                            # front face -> can centre [m]
# Solid boxes of the frame in the STL (x0, x1, z0, z1), full 200 mm depth:
# 4 boards and 4 upright walls. Used by the collision test.
SHELF_BOXES_MM = [(-877.9, 26.0, 3124.28, 3140.0), (-877.9, 26.0, 3410.0, 3440.0),
                  (-877.9, 26.0, 3710.0, 3740.0), (-877.9, 26.0, 4010.0, 4026.4),
                  (-877.9, -860.0, 3124.28, 4026.4), (-590.0, -560.0, 3124.28, 4026.4),
                  (-290.0, -260.0, 3124.28, 4026.4), (10.0, 26.0, 3124.28, 4026.4)]
SHELF_DEPTH_MM = 200.0
# Colours copied from my Fusion appearance: dark brown front edges, orange-wood cubby
# sides, light tan cubby floors and outer panels, grey sign plate with red lettering.
SHELF_COLOURS = {"front": "#6b4318", "sides": "#a96b2d", "floors": "#b89a85",
                 "outer": "#c49a6c", "sign": "#6e7070", "letters": "#b8323a"}


def shelf_to_world(V_mm):
    """STL (mm) -> world (m): scale, then turn -90 deg about Z so the front faces +X."""
    L = (np.asarray(V_mm, float) - SHELF_ORIGIN_MM) * SHELF_SCALE / 1000.0
    return np.c_[SHELF_FRONT_X + L[:, 1], -L[:, 0], L[:, 2]]


def _cubby(name, col, level, colour):
    c = shelf_to_world([[CUBBY_X_MM[col], SHELF_ORIGIN_MM[1], CUBBY_FLOOR_MM[level]]])[0]
    return {"name": name, "centre": np.array([c[0] - CAN_DEPTH, c[1]]), "height": c[2],
            "colour": colour}


# One cubby per can, each on a different level (bottom / middle / top) and column.
SHELVES = [
    _cubby("Bottom Shelf", 2, 0, "#d62728"),   # flammable: bottom, left column seen from the front (-Y)
    _cubby("Middle Shelf", 1, 1, "#ffd21a"),   # radioactive: middle, centre column
    _cubby("Top Shelf",    0, 2, "#7ccc2e"),   # toxic: top, right column seen from the front (+Y)
]


def shelf_boxes():
    """World-space axis-aligned boxes (min xyz, max xyz) of the shelf frame."""
    out = []
    for x0, x1, z0, z1 in SHELF_BOXES_MM:
        c = shelf_to_world([[x0, SHELF_ORIGIN_MM[1], z0], [x1, SHELF_ORIGIN_MM[1] - SHELF_DEPTH_MM, z1]])
        out.append((c.min(0), c.max(0)))
    return out


def read_stl(path):
    """Binary STL reader (no extra packages). Returns (V, F) with V repeated per face."""
    with open(path, "rb") as f:
        f.read(80); n = int(np.frombuffer(f.read(4), "<u4")[0])
        rec = np.frombuffer(f.read(50 * n), dtype=[("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    V = rec["v"].reshape(-1, 3).astype(float)
    return V, np.arange(len(V)).reshape(-1, 3)


def shelf_parts():
    """The placed shelf split into (name, V, F) parts by colour (see SHELF_COLOURS).
    The frame is split by which way each face points: front/back edges, cubby side
    walls, cubby floors and ceilings, and the outside panels (two ends and the top)."""
    import os
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), SHELF_STL)
    V, F = read_stl(path)
    W = shelf_to_world(V)
    tri = V[F]
    top = tri[:, :, 2].mean(1) > 4027.0          # above the frame: sign plate + letters
    proud = tri[:, :, 1].max(1) > -3546.6       # letters stand proud of the plate's face
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    c = tri.mean(1)
    frame = ~top
    face_y = np.abs(n[:, 1]) > 0.9                               # front and back edges
    face_x = np.abs(n[:, 0]) > 0.9                               # vertical side faces
    end = (c[:, 0] < -877.0) | (c[:, 0] > 25.0)                  # outer end panels
    roof = (n[:, 2] > 0.9) & (c[:, 2] > 4026.0)                  # top of the frame
    parts = {"front": frame & face_y,
             "sides": frame & face_x & ~end,
             "floors": frame & ~face_y & ~face_x & ~roof,
             "outer": frame & ((face_x & end) | roof),
             "sign": top & ~proud, "letters": top & proud}
    return [(k, W, F[m]) for k, m in parts.items()]


# Pick pad: a dark mat on the floor that the three objects stand on.
PICK_PAD = {"centre": (1.24, 0.0), "size": (0.35, 1.40), "colour": "#4d4d4d"}

# ---------------------------------------------------------------------------
# Gripper jaws (split out of the Fusion Wrist part). Each jaw turns about its own
# pin, parallel to the wrist's local Y axis. Angles are the opening angle phi:
# 0 = jaws touching at the tip (as modelled in Fusion), larger = wider open.
# JAW_CLOSED[i] is where the jaws close around object i (from its outer width).
# ---------------------------------------------------------------------------
# Jaw angles do not change with scale when the cans scale by the same factor.
# The jaws are centred on the arm plane by cad/scale_gripper.py (y = -13 mm x scale).
JAW_PIVOT_L = np.array([-0.0738, -0.013, 0.03976]) * robot.GRIPPER_SCALE   # Wrist frame
JAW_PIVOT_R = np.array([-0.0738, -0.013, -0.04001]) * robot.GRIPPER_SCALE
JAW_OPEN = np.radians(32.0)
JAW_CLOSED = np.radians([15.8, 15.8, 15.8])   # level grasp on the round can


def jaw_angle(grip, obj):
    """Opening angle for a grip value 0 (open) .. 1 (closed on object obj)."""
    if obj is None:
        return JAW_OPEN
    return JAW_OPEN + grip * (JAW_CLOSED[obj] - JAW_OPEN)


def pick_point(i):
    s = OBJECTS_SPEC[i]
    return np.array([s["pick"][0], s["pick"][1], s["height"] / 2])


def place_point(i):
    """Where the centre of object i ends up in its cubby (standing on the cubby floor)."""
    s, o = SHELVES[i], OBJECTS_SPEC[i]
    return np.array([s["centre"][0], s["centre"][1], s["height"] + o["height"] / 2])


# ---------------------------------------------------------------------------
# Mesh builders (vertices N x 3, faces M x 3 triangles)
# ---------------------------------------------------------------------------
def prism(poly, z0, z1):
    """Extrude a convex polygon (K x 2, counter-clockwise) from z0 to z1."""
    poly = np.asarray(poly, float); k = len(poly)
    V = np.vstack([np.c_[poly, np.full(k, z0)], np.c_[poly, np.full(k, z1)]])
    F = []
    for i in range(1, k - 1):
        F.append([0, i + 1, i]); F.append([k, k + i, k + i + 1])
    for i in range(k):
        j = (i + 1) % k
        F.append([i, j, k + j]); F.append([i, k + j, k + i])
    return V, np.array(F)


def circle(r, n=32, cx=0.0, cy=0.0):
    a = np.linspace(0, 2 * np.pi, n, endpoint=False)
    return np.c_[cx + r * np.cos(a), cy + r * np.sin(a)]


def merge(*meshes):
    V, F, off = [], [], 0
    for v, f in meshes:
        V.append(v); F.append(f + off); off += len(v)
    return np.vstack(V), np.vstack(F)


def object_mesh(i):
    """Mesh of object i in its own frame: centred on the origin, Z up, jaws close along Y."""
    s = OBJECTS_SPEC[i]; w, h = s["width"], s["height"]
    if s["shape"] == "cylinder":
        return prism(circle(w / 2, 32), -h / 2, h / 2)
    if s["shape"] == "hex":            # flats face +-Y, across flats = w
        R = w / 2 / np.cos(np.pi / 6)
        return prism(circle(R, 6), -h / 2, h / 2)
    return prism(np.array([[-w, -w], [w, -w], [w, w], [-w, w]]) / 2, -h / 2, h / 2)


def object_pose(p, yaw):
    """4x4 pose of an object with centre p, turned by yaw about the vertical."""
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4); T[:3, :3] = [[c, -s, 0], [s, c, 0], [0, 0, 1]]; T[:3, 3] = p
    return T


def transform(V, T):
    return V @ T[:3, :3].T + T[:3, 3]


def write_stl(path, V, F, scale=1.0):
    """Binary STL writer (no extra packages)."""
    V = np.asarray(V, float) * scale
    tri = V[F]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    rec = np.zeros(len(F), dtype=[("n", "<3f4"), ("v", "<9f4"), ("a", "<u2")])
    rec["n"] = n; rec["v"] = tri.reshape(-1, 9)
    with open(path, "wb") as f:
        f.write(b"PDE4431 CW2 scene".ljust(80, b" "))
        f.write(np.uint32(len(F)).tobytes()); f.write(rec.tobytes())


def export_scene_stls(folder):
    """Write the placed shelf (metres, world frame) for the MATLAB animation, one STL per
    colour (cans: cad/make_cans.py)."""
    import os
    os.makedirs(folder, exist_ok=True)
    for name, V, F in shelf_parts():
        write_stl(os.path.join(folder, f"shelf_{name}.stl"), V, F)


if __name__ == "__main__":
    import os
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "matlab", "scene")
    export_scene_stls(out)
    print("Wrote", out)
