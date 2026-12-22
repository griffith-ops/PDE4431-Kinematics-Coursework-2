# Usage: python cad/reorigin_fusion_stls.py cad/fusion_original matlab/meshes_mm
# Needs: pip install trimesh. Make metre copies for older MATLAB by scaling by 0.001.
# The numbers below are pin centres measured from the Fusion assembly export (mm).
# Move each Fusion STL so its origin/axes are its standard D-H frame {i} (mm kept).
import sys, numpy as np, trimesh
src, dst = sys.argv[1], sys.argv[2]
A6 = 150.0    # tool length: wrist pin -> grip centre (unscaled)
WRIST_PIN_Y = -1318.7957
# Assembly export: arm points along world -Y, pins along world X, all joints at 0.
# For parts 2..5: part X = world -Y, part Y = world +Z, part Z = world -X.
R_arm = np.array([[0,-1,0],[0,0,1],[-1,0,0]], float)   # rows = part axes in world
R_col = np.array([[0,-1,0],[1,0,0],[0,0,1]], float)    # x1=-Y, y1=+X, z1=+Z
parts = {  # file: (rotation, origin in assembly mm, output name)
 'Base':      (np.eye(3), (0,0,0),                       'Base'),
 'Column':    (R_col,     (0,0,250),                     'Column'),
 'Carriage':  (R_arm,     (0,-221.5,1125),               'Carriage'),
 'Upper_Arm': (R_arm,     (0,-818.7015,945),             'Upper_Arm'),
 'Forearm':   (R_arm,     (0,WRIST_PIN_Y,945),           'Forearm'),
 'Wrist':     (R_arm,     (0,WRIST_PIN_Y-A6,945),        'Wrist'),
}
for f,(R,o,out) in parts.items():
    m = trimesh.load(f'{src}/{f}.stl')
    T = np.eye(4); T[:3,:3] = R; T[:3,3] = -R @ np.array(o,float)
    m.apply_transform(T)
    m.export(f'{dst}/{out}.stl')   # binary STL, mm
    b = m.bounds.round(1)
    print(f'{out:10s} min {b[0]} max {b[1]}')
