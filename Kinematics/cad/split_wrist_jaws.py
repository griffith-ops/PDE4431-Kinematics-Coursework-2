# Usage: python cad/split_wrist_jaws.py matlab/meshes_mm matlab/meshes_mm
# Run after reorigin_fusion_stls.py. Splits Wrist.stl into Wrist + Jaw_L + Jaw_R so the jaws can move.
# Split Wrist.stl (origin on grip centre) into Wrist (hub+palm+pins), Jaw_L (+Z side), Jaw_R (-Z side).
# Jaw meshes are re-origined on their own pivot pin, pivot axis = local +Y.
import sys, numpy as np, trimesh
src, dst = sys.argv[1], sys.argv[2]
m = trimesh.load(f'{src}/Wrist.stl')
P = m.split(only_watertight=False)
body = max(P, key=lambda p: np.ptp(p.vertices[:,2]))          # palm + jaws
rest = [p for p in P if p is not body]
c = body.triangles.mean(1); n = body.face_normals
is_palm = (c[:,1] < 2.99) | ((np.abs(c[:,1]-3) < 0.01) & (n[:,1] > 0))
jawL = ~is_palm & (c[:,2] > 0); jawR = ~is_palm & (c[:,2] < 0)
palm = body.submesh([np.where(is_palm)[0]], append=True)
wrist = trimesh.util.concatenate(rest + [palm])
wrist.export(f'{dst}/Wrist.stl')
# pivot centres from the pin bodies
pins = [p for p in rest if np.ptp(p.vertices[:,2]) < 12]
for name, mask, sgn in [('Jaw_L', jawL, 1), ('Jaw_R', jawR, -1)]:
    pin = [p for p in pins if np.sign(p.centroid[2]) == sgn][0]
    pv = pin.bounds.mean(0); pivot = np.array([pv[0], 0.0, pv[2]])
    j = body.submesh([np.where(mask)[0]], append=True)
    j.apply_translation(-pivot)
    j.export(f'{dst}/{name}.stl')
    print(name, 'pivot (mm, wrist frame)', pivot.round(2), 'bounds', j.bounds.round(1).tolist())
print('Wrist bounds', wrist.bounds.round(1).tolist())
