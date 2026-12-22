# Code guide: what you can change, and where

There are two copies of the robot, and they must hold the same numbers:

* **Python** (`robot.py`, `task.py`, `scene.py`, `simulation.py`): the stick-figure simulator, the tests and the maths.
* **MATLAB** (`matlab/` folder): the animation with your Fusion 360 parts.

**Rule:** if you change a number in one, change it in the other too. Then run `python test_kinematics.py`, and run `run_arm_animation.m` in MATLAB. The first line MATLAB prints must stay at about `worst difference 0.00e+00 m`.

Line numbers below are for the current zip.

---

## 1. The D-H table (link lengths and twists)

The arm uses **standard D-H**, with A_i = Rot_z(θ) · Trans_z(d) · Trans_x(a) · Rot_x(α). It has 6 joints (R-P-R-R-P-R) and 7 links.

| Joint | Type | θ | d | a | α | What it is |
|---|---|---|---|---|---|---|
| 1 | R | **q1** | 0.25 | 0 | 0 | waist, turns the whole arm |
| 2 | P | 0 | **d2** | 0.2215 | 90° | lift column (slides up and down) |
| 3 | R | **q3** | 0 | 0.5972 | 0 | shoulder |
| 4 | R | **q4** + 90° | 0 | 0 | 90° | elbow (also turns z along the forearm) |
| 5 | P | 0 | **d5** | 0 | −90° | telescope: the boom slides out of the forearm, 0.370 to 0.470 m |
| 6 | R | **q6** − 90° | 0 | 0.30 | 0 | wrist (keeps the gripper level) |

Bold values are the joint variables. The +90° and −90° in the θ column are fixed offsets that are always added to the joint value.

| What | Python | MATLAB |
|---|---|---|
| Link lengths D1, A2, A3 and the telescope range D5_MIN, D5_MAX | `robot.py` lines 30–36 | `matlab/arm_params.m` lines 5–9 |
| Gripper scale and tool length A6 | `robot.py` lines 39–40 | `arm_params.m` lines 10–11 |
| **The D-H table itself** | `robot.py` lines 42–50. Row order: `type, theta, d, a, alpha` | `arm_params.m` lines 17–22. Row order: `[a alpha d theta]` (MATLAB's order) |
| α2 = 90° (the twist that turns the arm from the column into a vertical plane) | `robot.py` line 45, `np.pi / 2` | `arm_params.m` line 18, `pi/2` |
| How each D-H matrix is built | `robot.py` line 71 (`dh_matrix`) | `matlab/arm_fk.m` line 14 |
| Forward kinematics (multiplies the matrices) | `robot.py` lines 83–98 | `arm_fk.m` lines 1–12. MATLAB also builds a `rigidBodyTree` from the same table in `run_arm_animation.m` line 81 (`setFixedTransform(jnt, dhRow, 'dh')`) |

**MATLAB detail:** MATLAB's `'dh'` option ignores the θ column for revolute joints, so for rows 4 and 6 `run_arm_animation.m` (lines 66–72) adds a small fixed "offset" body that turns by the +90° or −90° first.

**Important:** the link lengths are measured from your Fusion parts. If you change A3, say, the maths and the stick figure change. But the Fusion meshes don't stretch, so in MATLAB the parts would no longer meet at the pins. To really change a length, change the part in Fusion, export the STL again, and send it to me (or run `cad/reorigin_fusion_stls.py` and `cad/split_forearm_boom.py`).

## 2. Joint types (revolute or prismatic)

| What | Python | MATLAB |
|---|---|---|
| Type of each joint | `robot.py` lines 44–49, first column: `"R"` = revolute, `"P"` = prismatic | `arm_params.m` line 23: `P.types = {'revolute','prismatic','revolute','revolute','prismatic','revolute'}` |
| Where the type is used | `robot.py` lines 91–95: for R, the joint value is added to θ; for P, it is added to d | `arm_fk.m` line 8 (same rule) and `run_arm_animation.m` line 76 (`rigidBodyJoint(..., P.types{i})`) |
| Joint names | `robot.py` line 53 | `run_arm_animation.m` line 53 (body names) |

**Warning:** the inverse kinematics (`robot.py` lines 164–255, `matlab/arm_ik.m`) is solved by hand for exactly this R-P-R-R-P-R layout. Changing a joint type makes the forward kinematics follow automatically, but the IK and the task would then need rewriting. Changing lengths and limits is safe.

## 3. Joint limits and the home pose

| What | Python | MATLAB |
|---|---|---|
| Limits (rad for R, m for P) | `robot.py` lines 59–66 | `arm_params.m` lines 26–31 |
| Home pose [q1 d2 q3 q4 d5 q6] | `robot.py` line 68 | `arm_params.m` line 32 |

The lift stroke is d2 = 0.08 to 0.875 m and the telescope is d5 = 0.3702 to 0.4702 m. The shoulder is −90° to 150°, the elbow ±160°, and the waist and wrist ±180°.

## 4. Inverse kinematics settings

| What | Python | MATLAB |
|---|---|---|
| Closed-form IK for a fixed lift height and forearm length | `robot.py` line 164 (`ik_given_prismatics`) | `arm_ik.m` line 57 |
| Elbow and wrist must stay above the floor (0.30 m and 0.05 m) | `robot.py` lines 190–197 (`clear_of_floor`) | `arm_params.m` lines 37–38 |
| Posture score: manipulability, minus penalties for slides near their end stops (`STROKE_WEIGHT = 0.2`) and for a sharp bend at the wrist (`BEND_WEIGHT = 0.6`) | `robot.py` line 204 (`posture_cost`) | `arm_ik.m` line 48, weights in `arm_params.m` lines 35–36 |
| Search over d2 and d5, picking the best score | `robot.py` line 216 (`inverse_kinematics`). `n_samples=81` lift heights × `n5_samples=11` forearm lengths | `arm_ik.m` lines 1–38 |
| Manipulability and Jacobian | `robot.py` lines 135 and 155 | `arm_manipulability.m` |

## 5. The task (how it moves)

| What | Python | MATLAB |
|---|---|---|
| Approach / retreat distance at the shelf (0.25 m) | `task.py` line 10 `CLEARANCE` | `arm_params.m` line 41 |
| How far in front of a can on the floor the open jaws stop (0.15 m) | `task.py` line 13 `PICK_CLEARANCE` | `arm_params.m` line 44 |
| How high above the can the arm gets into its pick-up shape before the column lowers it (0.25 m) | `task.py` line 14 `PICK_DESCENT` | `arm_params.m` line 45 |
| Near the shelf, the waist turns last (or first) on its own for this angle (35°), so the gripper can't swing into the shelf front | `task.py` line 83 `SWING_TURN` (`shelf_move`, line 86) | `arm_build_task.m` line 131 (`shelf_move`) |
| Gripper pitch while grasping (0 = level; −π/2 = pointing down) | `task.py` line 11 `GRASP_PITCH` | `arm_params.m` line 42 |
| How high the can is carried in the cubby before set-down (3 cm) | `task.py` line 12 `SHELF_LIFT` | `arm_params.m` line 43 |
| Step-by-step sequence for each can | `task.py` lines 120 onwards (`build_full_task`) | `matlab/arm_build_task.m` lines 17–60 |
| Smooth (quintic) speed profile | `task.py` line 32 | `arm_build_task.m` line 95 |
| Max joint speed (~40°/s, slides ~0.23 m/s) | `task.py` line 75 (`move_frames`) | `arm_build_task.m` line 152 (`move_frames`) |

**Do not set `GRASP_PITCH` back to −π/2 (top-down).** The cubbies have roofs, so a gripper coming down from above hits them.

## 6. The scene: cans, pick spots, shelf, gripper jaws

| What | Python | MATLAB |
|---|---|---|
| Can names, size, colours and pick spots on the floor | `scene.py` lines 21–33 | `arm_params.m` lines 47–54 (pick spots: line 53) |
| Shelf position (front face at x = −1.00 m) and scale | `scene.py` lines 38–39 | Hard-coded results in `arm_params.m` lines 61–62 (see note below) |
| Which can goes in which cubby (column, level) | `scene.py` lines 70–74 | `arm_params.m` lines 60–62 |
| How deep in the cubby the can goes (0.13 m) | `scene.py` line 43 | included in `arm_params.m` line 61 (x = −1.13) |
| Shelf colours (front edges, cubby sides, cubby floors, outer panels, sign, letters) | `scene.py` lines 51–55 | `arm_params.m` lines 64–69 |
| Pick pad (dark mat) | `scene.py` line 123 | `arm_params.m` line 70 |
| Jaw pins, open angle (32°), closed angle (15.8°) | `scene.py` lines 133–136 | `arm_params.m` lines 75–78 |
| Arm colours (yellow and black, warm grey base, yellow column cap) | `simulation.py` (stick figure) | `arm_params.m` lines 81–84 |

**Note on moving the shelf:** if you move the shelf or change cubbies in `scene.py`, run `python scene.py` to re-export `matlab/scene/shelf_*.stl`. Then copy the new numbers into `arm_params.m` lines 61–62. This prints them:
`python -c "import scene; [print(s['centre'], s['height']) for s in scene.SHELVES]"`

## 7. Display settings (safe to play with)

| What | Where |
|---|---|
| MATLAB: draw every Nth frame, save video, show D-H frames, playback speed | `matlab/run_arm_animation.m` lines 35–38 |
| MATLAB: axis limits of the 3D view | `run_arm_animation.m` line 123 (`LIMS`) |
| Python: animation frame rate and speed | `simulation.py` lines 30 and 32 (or `python simulation.py --speed 0.5`) |

---

## What every file in the zip is

**Top folder (Python)**

* `robot.py`: the robot itself. D-H table, joint types, limits, forward kinematics, Jacobian, manipulability and inverse kinematics.
* `task.py`: the pick-and-place sequence. Waypoints, straight-line moves and smooth joint moves.
* `scene.py`: the work cell. Cans, pick spots, your shelf placed in the world, jaw angles, and the STL export for MATLAB.
* `simulation.py`: the interactive Python window. Stick-figure arm, buttons (Home, Floor, Shelf 1–3, Full task…), D-H read-out and joint graph.
* `test_kinematics.py`: 8 automatic checks. FK/IK round trip, Jacobian, every target reachable, joint limits, no collisions with the shelf or floor, telescope range and wrist bend, gripper opening and closing, scene layout.
* `requirements.txt`: Python packages to install (`pip install -r requirements.txt`).
* `README.md`: the write-up (design, D-H table, results). `VIDEO_SCRIPT.md`: what to say in the demo video. `CODE_GUIDE.md`: this file.
* `.gitignore`: tells git to skip Python cache files. You can ignore it.

**`matlab/`**

* `run_arm_animation.m`: **the one you run**. Builds the arm and animates the whole task.
* `arm_params.m`: all the numbers (the MATLAB copy of `robot.py`, `task.py` and `scene.py` settings).
* `arm_fk.m`, `arm_ik.m`: forward and inverse kinematics.
* `arm_build_task.m`: makes the joint trajectory and jaw angles for every frame.
* `arm_manipulability.m`, `arm_within_limits.m`, `arm_wrap.m`: small helpers (dexterity score, limit check, keep angles in ±180°).
* `meshes_mm/`: your Fusion arm parts in mm, each moved so its origin sits on its D-H frame. The Forearm is split into the sleeve (Forearm) and the sliding Boom. The Wrist is split into Wrist + Jaw_L + Jaw_R so the jaws can move, and the gripper is scaled 2×.
* `meshes_m/`: the same parts in metres, for older MATLAB versions.
* `scene/`: the cans (body, sticker, symbol for each) and your shelf (one file per colour: front, sides, floors, outer, sign, letters), already in metres and in place.
* `README.md`: how to run the MATLAB part.

**`cad/`** (the tools that made the meshes; you only need them if a part changes)

* `fusion_original/`: your 6 arm STLs exactly as exported from Fusion (first version).
* `fusion_v2/`: your new Column (with the cap) and telescopic Forearm (sleeve + boom).
* `reorigin_fusion_stls.py`: moves each part onto its D-H frame.
* `split_forearm_boom.py`: re-origins the new Column and splits the Forearm into the sleeve and the Boom, each on its D-H frame.
* `split_wrist_jaws.py`: cuts the jaws out of the Wrist. Its output is in `gripper_unscaled/`.
* `scale_gripper.py`: scales the gripper 2× and centres the jaws.
* `cans/Radioactive_Can_fusion.stl`: your can body. `make_cans.py` adds the stickers and symbols.
* `shelf/Shelf_fusion.stl`: your shelf as exported from Fusion.

**`media/`**: `screenshot.png` (Python simulator), `shelf_task_poses.png` (the arm with your parts at key moments), `pick_motion.png` (the arm shaped above a can, then lowered by the column), `hazard_cans_3d.png` (the three cans).
