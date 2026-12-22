# MATLAB version (Fusion 360 parts, 6-joint R-P-R-R-P-R arm with telescopic forearm)

1. Install MATLAB R2020b or newer with the **Robotics System Toolbox**
   (Home > Add-Ons > Get Add-Ons > search "Robotics System Toolbox").
2. Open `run_arm_animation.m` and press **Run** (F5). If MATLAB asks to *Change Folder*, click it.
3. The arm does the whole task: the 3 hazard cans from the pick pad onto the shelf with the
   matching colour (jaws open and close), then home. A second window then plots all
   joint values and the jaw opening over time. Arm colours need R2025a or newer.

Settings at the top of the script: `FRAME_STEP` (2 = draw every 2nd frame),
`RECORD_VIDEO` (true saves `arm_task.mp4`), `SHOW_FRAMES` ('on' shows the D-H frames),
`PLAYBACK_SPEED` (1 = real time). Colours of the arm, objects and shelves are in `arm_params.m`.

| File | What it does |
|---|---|
| `arm_params.m` | D-H table, joint limits, home pose, objects, shelves, jaw angles, colours |
| `arm_fk.m` | Forward kinematics from the D-H matrices |
| `arm_ik.m` | Inverse kinematics (closed form + search over lift and telescope, best posture score) |
| `arm_manipulability.m`, `arm_wrap.m`, `arm_within_limits.m` | Small helpers |
| `arm_build_task.m` | Full pick-and-place trajectory (quintic joint moves, straight-line approaches) |
| `run_arm_animation.m` | Builds the rigidBodyTree, attaches the STLs, animates |
| `meshes_mm/` | Fusion parts in mm, each with its origin on its D-H frame (scaled by 0.001 on R2024b+) |
| `meshes_m/` | Same parts already in metres (used automatically on older MATLAB) |
| `scene/` | Cans (body, sticker, symbol; made by `python cad/make_cans.py 2`) and shelf stations (`python scene.py`), in metres |

If something goes wrong, the most likely messages are:
* `Undefined function 'rigidBodyTree'`: the Robotics System Toolbox is not installed.
* `Unable to find file ... .stl`: run the script from this folder (click *Change Folder*).
