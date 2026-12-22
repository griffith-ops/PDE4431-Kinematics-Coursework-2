<div align="center">

<a href="https://youtu.be/jWMLlBI1WI4"><img src="Kinematics/media/animated_banner.gif" width="100%" alt="Industrial Manipulator Kinematics Modelling: The robot moving three cans from the floor to the shelf"></a>

# Industrial Manipulator Kinematics Modelling

**Griffith Arambhan** · M01144663 · PDE4431 Coursework 2 · Middlesex University Dubai

A 6-joint robot arm that picks three hazard cans off the floor and places them on three shelves at different heights.<br>Designed in <a href="https://www.autodesk.com/products/fusion-360"><img src="Kinematics/media/logos/fusion360.svg" height="18" align="absmiddle" alt="Fusion 360 logo"></a> Fusion 360, with the kinematics modelled in <a href="https://www.python.org"><img src="Kinematics/media/logos/python.svg" height="18" align="absmiddle" alt="Python logo"></a> Python and <a href="https://www.mathworks.com/products/matlab.html"><img src="Kinematics/media/logos/matlab.svg" height="18" align="absmiddle" alt="MATLAB logo"></a> MATLAB.

### Watch the demonstration video

<a href="https://youtu.be/jWMLlBI1WI4"><img src="Kinematics/media/logos/youtube.svg" height="18" align="absmiddle" alt="YouTube logo"></a> **[YouTube](https://youtu.be/jWMLlBI1WI4)** &nbsp;&nbsp;·&nbsp;&nbsp; <a href="https://drive.google.com/file/d/1q6OmbZuZ42gEZxuC_Qxfz05sApXEmfrg/view?usp=sharing"><img src="Kinematics/media/logos/google_drive.svg" height="18" align="absmiddle" alt="Google Drive logo"></a> **[Google Drive](https://drive.google.com/file/d/1q6OmbZuZ42gEZxuC_Qxfz05sApXEmfrg/view?usp=sharing)**

<a href="Kinematics/media/key_figures.png"><img src="Kinematics/media/key_figures.png" width="100%" alt="6 joints, 7 links, 1.59 m reach, 3 cans on 3 shelves, 57 second task"></a>

[Robot](#1-the-robot) · [D-H parameters](#2-denavithartenberg-parameters) · [Cans and shelf](#3-the-cans-and-the-shelf) · [Simulation](#4-simulation) · [Joint motion](#5-joint-motion) · [How it works](#6-how-it-works) · [Run it](#7-how-to-run) · [Files](#8-files) · [AI declaration](#9-ai-declaration)

<sub>Click any image to open it full size. The animation above opens the video.</sub>

</div>

---

## 1. The robot

The arm combines a lifting column, an articulated arm and a telescopic forearm. It has **6 joints and 7 links** in an **R-P-R-R-P-R** layout, with 4 revolute joints and 2 prismatic joints.

<p align="center">
<a href="Kinematics/media/manipulator_links_joints.png"><img src="Kinematics/media/manipulator_links_joints.png" width="900" alt="The manipulator with its 7 links and 6 joints labelled"></a>
</p>

### Joints

| Joint | Name | Type | Variable | Range | What it does |
|:---:|---|:---:|:---:|:---:|---|
| **J1** | Waist | Revolute | q1 | −180° to +180° | Turns the whole arm to face a can or a shelf |
| **J2** | Lift | **Prismatic** | d2 | 0.08 to 0.875 m | Slides the carriage up and down the column |
| **J3** | Shoulder | Revolute | q3 | −90° to +150° | Tilts the upper arm |
| **J4** | Elbow | Revolute | q4 | −160° to +160° | Tilts the forearm |
| **J5** | Telescope | **Prismatic** | d5 | 0.370 to 0.470 m | Slides the boom out of the forearm |
| **J6** | Wrist | Revolute | q6 | −180° to +180° | Keeps the gripper level |

### Links

| Link | Name | Key length | Moves with |
|:---:|---|---|:---:|
| **L0** | Base | 250 mm, floor to waist joint | Fixed |
| **L1** | Column | Top at 1.20 m above the floor, 1.23 m with its cap | J1 |
| **L2** | Carriage | 221.5 mm, column axis to shoulder pin | J2 |
| **L3** | Upper arm | 597.2 mm, shoulder pin to elbow pin | J3 |
| **L4** | Forearm sleeve | 370 to 470 mm, elbow pin to wrist pin, together with the boom | J4 |
| **L5** | Boom | Slides out by up to 100 mm in the simulation (the Fusion 360 joint allows about 125 mm) | J5 |
| **L6** | Gripper | 300 mm, wrist pin to grip centre | J6 |

### <a href="https://www.autodesk.com/products/fusion-360"><img src="Kinematics/media/logos/fusion360.svg" height="18" align="absmiddle" alt="Fusion 360 logo"></a> Fusion 360 design

I modelled the arm, the can and the shelf in Fusion 360. The same parts are used in the MATLAB animation.

<p align="center">
<a href="Kinematics/media/fusion_design.png"><img src="Kinematics/media/fusion_design.png" width="900" alt="The manipulator, a can and the shelf in Fusion 360"></a>
</p>

---

## 2. Denavit–Hartenberg parameters

The D-H table defines the whole robot. Every arm position in the simulation is calculated from these six rows.

<p align="center">
<a href="Kinematics/media/dh_frames.png"><img src="Kinematics/media/dh_frames.png" width="860" alt="The seven D-H coordinate frames and link lengths drawn on the robot"></a>
</p>

### D-H table

| Joint | Name | Type | θ | d (m) | a (m) | α |
|:---:|---|:---:|:---:|:---:|:---:|:---:|
| **1** | Waist | Revolute | **q1** | 0.25 | 0 | 0° |
| **2** | Lift | Prismatic | 0° | **d2** | 0.2215 | +90° |
| **3** | Shoulder | Revolute | **q3** | 0 | 0.5972 | 0° |
| **4** | Elbow | Revolute | **q4** + 90° | 0 | 0 | +90° |
| **5** | Telescope | Prismatic | 0° | **d5** | 0 | −90° |
| **6** | Wrist | Revolute | **q6** − 90° | 0 | 0.30 | 0° |

The joint variables are in bold. The table uses the standard convention:

`A_i = Rot_z(θ_i) · Trans_z(d_i) · Trans_x(a_i) · Rot_x(α_i)`

### <a href="https://www.mathworks.com/products/matlab.html"><img src="Kinematics/media/logos/matlab.svg" height="18" align="absmiddle" alt="MATLAB logo"></a> The same table in MATLAB

This is the code in [`arm_params.m`](Kinematics/matlab/arm_params.m) that builds the robot. Each row is written in the order `[a α d θ]`. The 0 in each joint variable's place is filled in as the joint moves.

<p align="center">
<a href="Kinematics/media/dh_matlab_code.png"><img src="Kinematics/media/dh_matlab_code.png" width="780" alt="The D-H lengths and table in the MATLAB code"></a>
</p>

### Reading the table

- **Base frame:** It sits on the floor at the centre of the base. The z axis points up and the x axis points towards the cans.
- **Row 2:** The +90° in α turns the z axis horizontal, so the shoulder, elbow and wrist all move in one vertical plane.
- **Rows 4 and 5:** A prismatic joint slides along z. Row 4 turns z along the forearm so joint 5 can extend it, and row 5 turns z back.
- **Row 6:** The −90° offset makes q6 = 0 mean that the gripper is in line with the forearm.
- **Maximum reach:** 0.2215 + 0.5972 + 0.4702 + 0.30 = **1.59 m** from the column axis.

---

## 3. The cans and the shelf

### Can measurements

All three cans share the same body. Only the sticker is different.

<p align="center">
<a href="Kinematics/media/can_dimensions.png"><img src="Kinematics/media/can_dimensions.png" width="620" alt="Can dimensions: 106 mm diameter and 180 mm height"></a>
</p>

| Measurement | In the simulation | Original Fusion 360 part |
|---|:---:|:---:|
| Height | **180 mm** | 90 mm |
| Diameter at the rims and ribs | **106 mm** | 53 mm |
| Diameter of the label band | **102 mm** | 51 mm |
| Diameter of the body wall | **98 mm** | 49 mm |
| Height of the label band | **80 mm** | 40 mm |

The cans, the gripper and the shelf are all drawn at twice their Fusion 360 size, so they suit an arm with a 1.59 m reach. The jaws open to 32° on approach and close to 15.8° around the label band, on the plain sides between the stickers.

### Where each can goes

| | Can | Picked up from (x, y) | Placed on | Shelf floor | Can centre | Top of can |
|:---:|---|:---:|---|:---:|:---:|:---:|
| <a href="Kinematics/media/can_flammable.png"><img src="Kinematics/media/can_flammable.png" width="90" alt="Flammable can"></a> | **Flammable**<br>Red sticker, flame | (1.18, −0.55) m | **Bottom shelf**, left column | 0.03 m | 0.12 m | 0.21 m |
| <a href="Kinematics/media/can_radioactive.png"><img src="Kinematics/media/can_radioactive.png" width="90" alt="Radioactive can"></a> | **Radioactive**<br>Yellow sticker, trefoil | (1.30, 0.00) m | **Middle shelf**, centre column | 0.63 m | 0.72 m | 0.81 m |
| <a href="Kinematics/media/can_toxic.png"><img src="Kinematics/media/can_toxic.png" width="90" alt="Toxic can"></a> | **Toxic**<br>Green sticker, skull and crossbones | (1.18, +0.55) m | **Top shelf**, right column | 1.23 m | 1.32 m | 1.41 m |

Columns are named as you face the open front of the shelf. Heights are measured from the floor.

<p align="center">
<a href="Kinematics/media/cans_on_shelf.png"><img src="Kinematics/media/cans_on_shelf.png" width="820" alt="The final position of each can on the shelf"></a>
</p>

The shelf is a 3 × 3 unit, 1.81 m wide, 2.0 m tall including the sign and 0.40 m deep, with 540 mm openings. Its front is 1.0 m behind the centre of the robot's base. Each opening has a roof, so the gripper stays level and slides the can straight in.

---

## 4. Simulation

### <a href="https://www.mathworks.com/products/matlab.html"><img src="Kinematics/media/logos/matlab.svg" height="18" align="absmiddle" alt="MATLAB logo"></a> MATLAB version

The MATLAB version uses the Robotics System Toolbox and my Fusion 360 parts to animate the whole task.

| Start: Cans on the floor | End: Cans on the shelf |
|:---:|:---:|
| <a href="Kinematics/media/matlab_start.png"><img src="Kinematics/media/matlab_start.png" width="440" alt="Start position with the three cans on the floor"></a> | <a href="Kinematics/media/matlab_end.png"><img src="Kinematics/media/matlab_end.png" width="440" alt="End position with the three cans on the shelf"></a> |

**For each can, the arm:**

1. Moves into shape above the can, then lowers on the column
2. Moves in a straight line to the can and closes the gripper
3. Lifts the can 25 cm using only the lift joint
4. Turns to the shelf and slides the can straight into its opening
5. Sets it down, opens the gripper and backs out

After the third can, the arm returns home.

### <a href="https://www.python.org"><img src="Kinematics/media/logos/python.svg" height="18" align="absmiddle" alt="Python logo"></a> Python version

The Python simulator draws the arm as a stick figure, with buttons for the floor and each shelf, a full-task button, a speed slider and live joint values.

<p align="center">
<a href="Kinematics/media/screenshot.png"><img src="Kinematics/media/screenshot.png" width="820" alt="The Python simulator"></a>
</p>

---

## 5. Joint motion

This graph shows all six joints and the gripper during the full 57-second task. It is plotted from the simulation's trajectory data.

<p align="center">
<a href="Kinematics/media/joint_motion_graph.png"><img src="Kinematics/media/joint_motion_graph.png" width="900" alt="Joint angles, slide positions and jaw opening over time"></a>
</p>

- **The waist (q1)** makes the three large swings from the floor to the shelf.
- **The lift (d2)** does the vertical moves at each can by itself, so those moves are exactly straight.
- **The telescope (d5)** uses its full 100 mm of travel during the task.
- **The curves are smooth** between waypoints because each joint move starts and ends with zero velocity and acceleration.

---

## 6. How it works

- **Forward kinematics:** The six D-H matrices are multiplied to find the position of every joint and the gripper.
- **Inverse kinematics:** Solved in closed form. The `atan2` function gives the waist angle, the cosine rule gives the shoulder and elbow, and the wrist satisfies `q3 + q4 + q6 = 0°` so the gripper stays level.
- **Choosing between solutions (independent study):** Reaching a point with a level gripper needs only 4 joints, so this arm has 2 spare. The program searches over the lift and telescope positions and picks the best posture using the **Yoshikawa manipulability index**, `w = √det(J·Jᵀ)`. It also avoids joint limits and sharp wrist bends.
- **Trajectories:** Quintic time scaling for joint moves, and straight-line paths for each approach and retreat.

### Results

| Check | Result |
|---|---|
| Floor positions and all three shelves reachable | ✅ Position error below 10⁻¹⁵ m |
| Joint limits over the full task (1,705 frames) | ✅ Always inside the limits |
| Arm links against the shelf frame and floor | ✅ No collisions |
| Sharpest bend between forearm and gripper | 34° |

These checks are automated in `test_kinematics.py`.

---

## 7. How to run

<a href="https://www.python.org"><img src="Kinematics/media/logos/python.svg" height="18" align="absmiddle" alt="Python logo"></a> **Python** (3.11 or newer):

```bash
cd Kinematics
pip install -r requirements.txt
python simulation.py               # Simulator with buttons
python simulation.py --speed 0.5   # The same at half speed
python test_kinematics.py          # Automated checks
```

<a href="https://www.mathworks.com/products/matlab.html"><img src="Kinematics/media/logos/matlab.svg" height="18" align="absmiddle" alt="MATLAB logo"></a> **MATLAB** (R2020b or newer, with the Robotics System Toolbox): Open `Kinematics/matlab/run_arm_animation.m` and press **Run**. The arm's colours need R2025a or newer.

---

## 8. Files

| Path | Contents |
|---|---|
| [`Kinematics/robot.py`](Kinematics/robot.py) | D-H table, forward and inverse kinematics, Jacobian |
| [`Kinematics/task.py`](Kinematics/task.py) | Trajectories and the pick-and-place sequence |
| [`Kinematics/scene.py`](Kinematics/scene.py) | Cans, shelf and gripper jaws |
| [`Kinematics/simulation.py`](Kinematics/simulation.py) | Python simulator |
| [`Kinematics/test_kinematics.py`](Kinematics/test_kinematics.py) | Automated checks |
| [`Kinematics/matlab/`](Kinematics/matlab) | MATLAB model and animation |
| [`Kinematics/cad/`](Kinematics/cad) | Fusion 360 parts and the scripts that prepare them |
| [`Kinematics/CODE_GUIDE.md`](Kinematics/CODE_GUIDE.md) | Guide to the code |
| [`Kinematics/media/`](Kinematics/media) | Images used on this page |

---

## 9. AI Declaration

I used Claude (Anthropic) as an AI tool in this coursework, for these purposes:

- **Code:** To write, troubleshoot and debug the Python and MATLAB code, including the kinematics and the automated checks.
- **Design support:** To suggest design options and draft the dimensioned blueprints that I modelled from.
- **Documentation:** To draft the video script, the graphics and this README.

I reviewed the results and take responsibility for the submission.

**My own work**

- I modelled the robot parts, the shelf and the can in Fusion 360, including the telescopic boom.
- I chose the hazard-can task and the 6-joint design with the telescopic forearm.
- I directed how the arm should move, and ran and reviewed the MATLAB simulation.
- I recorded the demonstration video.
