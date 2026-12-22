"""
Scale the whole gripper (wrist neck, palm, jaw pins and jaws) about the wrist pin,
and centre the jaws on the arm's plane.

    python cad/scale_gripper.py 2.0

Reads cad/gripper_unscaled/{Wrist,Jaw_L,Jaw_R}.stl (mm, Wrist origin on the grip
centre, jaw origins on their pins) and writes matlab/meshes_mm and matlab/meshes_m.

Two things happen:
  1. Everything is scaled by `scale` about the wrist pin (150 mm behind the grip
     centre), so the neck between forearm and palm grows with the gripper and
     the tool length becomes A5 = 150 * scale mm.
  2. In the Fusion part the jaws sit on top of the palm plate, 13 mm to one side of
     the arm's centre plane (Wrist frame +Y). The palm, pins and jaws are moved back
     by 13 * scale mm so the jaws close exactly on the grip centre. The neck stays
     on the arm's centre plane, in line with the forearm.
Needs: pip install trimesh
"""
import os, sys, numpy as np, trimesh

PIN_X = -150.0          # mm, wrist pin in the unscaled grip-centre frame
HUB_END = -81.0         # mm, where the palm meets the neck
JAW_Y_OFFSET = 13.0     # mm, jaw layer centre (y 3..23) above the arm plane
here = os.path.dirname(os.path.abspath(__file__))
src = os.path.join(here, "gripper_unscaled")
out_mm = os.path.join(here, "..", "matlab", "meshes_mm")
out_m = os.path.join(here, "..", "matlab", "meshes_m")


def scaled(s):
    """Meshes in the new grip-centre frame (grip centre = old one scaled about the pin)."""
    def about_pin(m):
        m.apply_translation([-PIN_X, 0, 0]); m.apply_scale(s)
        m.apply_translation([PIN_X * s, 0, 0])      # pin now 150 s mm behind the grip
        return m
    wrist = trimesh.load(os.path.join(src, "Wrist.stl"))
    parts = []
    for p in wrist.split(only_watertight=False):
        neck = p.bounds[1][0] <= HUB_END + 0.01
        about_pin(p)
        if not neck:
            p.apply_translation([0, -JAW_Y_OFFSET * s, 0])
        parts.append(p)
    meshes = {"Wrist": trimesh.util.concatenate(parts)}
    for n in ("Jaw_L", "Jaw_R"):                     # jaw meshes stay on their own pin
        j = trimesh.load(os.path.join(src, n + ".stl")); j.apply_scale(s); meshes[n] = j
    return meshes


if __name__ == "__main__":
    s = float(sys.argv[1]) if len(sys.argv) > 1 else 2.0
    for n, m in scaled(s).items():
        m.export(os.path.join(out_mm, n + ".stl"))
        mm = m.copy(); mm.apply_scale(0.001); mm.export(os.path.join(out_m, n + ".stl"))
    print(f"gripper scale {s}: A5 = {150 * s:.1f} mm, jaw pivots at "
          f"x = {-73.8 * s:.1f}, y = {-JAW_Y_OFFSET * s:.1f}, z = +-{40 * s:.0f} mm")
