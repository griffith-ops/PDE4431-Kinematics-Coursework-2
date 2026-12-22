"""
Prepare the new Fusion parts (cad/fusion_v2) for the 6-joint arm:

  * Column.stl  - the column, and Column_Cap.stl - its new top cap. Same frame as before: D-H frame {1}.
  * Forearm.stl - the telescopic forearm, exported as one STL with two bodies:
        sleeve (elbow fork + block + tube)  -> matlab/meshes_*/Forearm.stl, frame {4}
        boom   (rod carrying the wrist pin) -> matlab/meshes_*/Boom.stl,    frame {5}

D-H frames used (see robot.py):
  {4} origin on the ELBOW pin, z4 along the forearm (the telescope axis), x4 at
      right angles to the forearm in the arm's plane (up when the arm is level).
  {5} origin on the WRIST pin, z5 along the wrist pin axis, x5 = x4.
In the Fusion export the arm lies along world -Y with the pins along world X, so
  frame {4}: x4 = +Z, y4 = -X, z4 = -Y      frame {5}: x5 = +Z, y5 = +Y, z5 = -X
The pin centres were found from the pin holes in the forearm STL (mm):
  elbow pin (0, -948.6, 944.8), wrist pin (0, -1318.8, 944.7)
so the boom is fully retracted in the export: elbow -> wrist = 370.2 mm.

    python cad/split_forearm_boom.py
Needs: pip install trimesh
"""
import os, numpy as np, trimesh

here = os.path.dirname(os.path.abspath(__file__))
src = os.path.join(here, "fusion_v2")
out_mm = os.path.join(here, "..", "matlab", "meshes_mm")
out_m = os.path.join(here, "..", "matlab", "meshes_m")

ELBOW_PIN = np.array([0.0, -948.6, 944.8])
WRIST_PIN = np.array([0.0, -1318.8, 944.7])
R_col = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]], float)   # rows = frame axes in world
R_4 = np.array([[0, 0, 1], [-1, 0, 0], [0, -1, 0]], float)
R_5 = np.array([[0, 0, 1], [0, 1, 0], [-1, 0, 0]], float)


def to_frame(mesh, R, origin):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = -R @ np.asarray(origin, float)
    m = mesh.copy(); m.apply_transform(T); return m


def save(mesh, name):
    mesh.export(os.path.join(out_mm, name + ".stl"))
    m = mesh.copy(); m.apply_scale(0.001)
    m.export(os.path.join(out_m, name + ".stl"))
    b = mesh.bounds.round(1)
    print(f"{name:8s} min {b[0]} max {b[1]}")


if __name__ == "__main__":
    col = trimesh.load(os.path.join(src, "Column.stl"))
    col = to_frame(col, R_col, (0, 0, 250))
    # The cap on top (z 950-980 mm in frame {1}) is its own body: save it separately
    # so it can be drawn yellow while the column stays black.
    bodies = col.split(only_watertight=False)
    cap = [b for b in bodies if b.bounds[0][2] >= 949.0]
    rest = [b for b in bodies if b.bounds[0][2] < 949.0]
    save(trimesh.util.concatenate(rest), "Column")
    save(trimesh.util.concatenate(cap), "Column_Cap")

    fore = trimesh.load(os.path.join(src, "Forearm.stl"))
    bodies = fore.split(only_watertight=False)
    # the boom is the round rod that reaches the wrist end (most negative Y)
    boom_i = int(np.argmin([b.bounds[0, 1] for b in bodies]))
    boom = bodies[boom_i]
    sleeve = trimesh.util.concatenate([b for i, b in enumerate(bodies) if i != boom_i])
    save(to_frame(sleeve, R_4, ELBOW_PIN), "Forearm")
    save(to_frame(boom, R_5, WRIST_PIN), "Boom")
