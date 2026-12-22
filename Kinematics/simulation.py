"""
simulation.py - Interactive 3D simulation of the PDE4431 CW2 manipulator.

Run:
    python simulation.py                 # interactive window with buttons
    python simulation.py --save demo.mp4 # render the full task to a video file (needs ffmpeg)
    python simulation.py --speed 0.5     # start at half speed (any value 0.1 - 4)

Speed can also be changed while running with the "Speed" slider under the buttons
(0.1x = very slow, 1x = normal, 4x = fast).

Buttons:
    Home / Floor / Shelf 1 / Shelf 2 / Shelf 3  -> animate the arm to that position
    Full task                                   -> complete pick-and-place of all 3 objects
    Reset                                       -> put objects back on the floor
    Frames                                      -> show / hide the D-H coordinate frames
Drag inside the 3D view with the mouse to rotate the camera.
"""
import argparse
import numpy as np
import matplotlib
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider, TextBox
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

import robot
import scene
import task

FPS = 30
COLUMN_TOP = 1.20   # top of the lift column (the yellow cap sits on it) [m]
SPEED = 1.0        # default animation speed multiplier (1.0 = normal). Change here or use --speed


# ---------------------------------------------------------------------------
# Geometry helpers
# ---------------------------------------------------------------------------
def box_faces(centre, size):
    """Six faces of an axis-aligned box (for Poly3DCollection)."""
    cx, cy, cz = centre
    sx, sy, sz = np.asarray(size) / 2
    v = np.array([[cx + dx * sx, cy + dy * sy, cz + dz * sz]
                  for dx in (-1, 1) for dy in (-1, 1) for dz in (-1, 1)])
    idx = [(0, 1, 3, 2), (4, 5, 7, 6), (0, 1, 5, 4), (2, 3, 7, 6), (0, 2, 6, 4), (1, 3, 7, 5)]
    return [[v[i] for i in f] for f in idx]


class Simulator:
    def __init__(self, interactive=True, speed=SPEED):
        self.speed = speed
        self._acc = 0.0                 # fractional-frame accumulator for the speed control
        self.q = robot.Q_HOME.copy()
        self.obj_pos = [p.copy() for p in task.OBJECTS]
        self.obj_yaw = [np.arctan2(p[1], p[0]) for p in task.OBJECTS]   # faces turned to the arm
        self.grip, self.grip_obj = 0.0, None
        self.carry = None
        self.placed = [False] * 3
        self.queue = []                 # frames waiting to be played
        self.show_frames = True
        self.floor_idx = 0
        self.trace = []
        self.history = []               # joint history for the plot
        self.label = "Home position"

        self.fig = plt.figure(figsize=(15, 8.4))
        self.fig.canvas.manager.set_window_title("PDE4431 CW2 - R-P-R-R-P-R manipulator")
        self.ax = self.fig.add_axes([0.0, 0.0, 0.62, 1.0], projection="3d")
        self.ax_joint = self.fig.add_axes([0.665, 0.335, 0.31, 0.22])
        self.ax_info = self.fig.add_axes([0.64, 0.60, 0.35, 0.38]); self.ax_info.axis("off")

        self._build_scene()
        if interactive:
            self._build_buttons()
            self.timer = self.fig.canvas.new_timer(interval=int(1000 / FPS))
            self.timer.add_callback(self._tick)
            self.timer.start()
        self.render()

    # ------------------------------------------------------------------ scene
    def _build_scene(self):
        ax = self.ax
        ax.set_xlim(-1.3, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_zlim(0, 2.1)
        ax.set_box_aspect((2.5, 2.4, 2.1))
        ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]"); ax.set_zlabel("Z [m]")
        ax.view_init(elev=24, azim=-60)
        ax.computed_zorder = False       # draw robot & objects on top of the shelves
        ax.set_title("Industrial Manipulator Kinematics Modelling", fontsize=13, weight="bold")

        # floor
        g = np.linspace(-1.2, 1.2, 13)
        for v in g:
            ax.plot([v, v], [-1.2, 1.2], [0, 0], color="0.85", lw=0.6)
            ax.plot([-1.2, 1.2], [v, v], [0, 0], color="0.85", lw=0.6)
        # base plate
        ax.add_collection3d(Poly3DCollection(box_faces((0, 0, 0.01), (0.28, 0.28, 0.02)),
                                             facecolor="#66615a", edgecolor="0.25", alpha=0.9))
        # pick pad on the floor
        pc, ps = scene.PICK_PAD["centre"], scene.PICK_PAD["size"]
        ax.add_collection3d(Poly3DCollection(box_faces((pc[0], pc[1], 0.001), (ps[0], ps[1], 0.002)),
                                             facecolor=scene.PICK_PAD["colour"], edgecolor="gold", alpha=0.6))
        # the shelf: my Fusion 360 bookcase, placed by scene.py
        # one collection for the whole shelf so matplotlib depth-sorts its faces together
        parts = scene.shelf_parts()
        for n, V, F in parts[4:]:                      # sign plate and letters on top
            ax.add_collection3d(Poly3DCollection(V[F], facecolor=scene.SHELF_COLOURS[n],
                                                 edgecolor="none", zorder=2))
        parts = parts[:4]                              # the wooden frame
        tris = np.vstack([V[F] for _, V, F in parts])
        cols = np.vstack([np.tile(matplotlib.colors.to_rgba(scene.SHELF_COLOURS[n]), (len(F), 1))
                          for n, _, F in parts])
        ax.add_collection3d(Poly3DCollection(tris, facecolors=cols, edgecolor="none", zorder=1))
        for s in task.SHELVES:
            cx, cy = s["centre"]; h = s["height"]
            ax.text(cx + scene.CAN_DEPTH + 0.01, cy, h + 0.45, f"{s['name']} ({h:.2f} m)", ha="center", fontsize=9,
                    weight="bold", zorder=8)
        # target markers on the floor
        for k, p in enumerate(task.OBJECTS):
            ax.scatter(p[0], p[1], 0.003, marker="o", facecolors="none",
                       edgecolors=task.OBJECT_COLOURS[k], s=60)

        # objects (scene.py meshes)
        self.obj_mesh = [scene.object_mesh(k) for k in range(3)]
        self.cube_art = []
        for k in range(3):
            c = Poly3DCollection(self._object_tris(k), facecolor=task.OBJECT_COLOURS[k],
                                 edgecolor="none", alpha=0.95, zorder=5)
            ax.add_collection3d(c); self.cube_art.append(c)

        # robot artists
        self.pedestal, = ax.plot([], [], [], color="#66615a", lw=14, solid_capstyle="butt", zorder=6)
        self.column, = ax.plot([], [], [], color="0.1", lw=9, solid_capstyle="butt", zorder=6)
        ax.plot([0, 0], [0, 0], [COLUMN_TOP, COLUMN_TOP + 0.03], color="gold", lw=12,
                solid_capstyle="butt", zorder=6)                      # yellow cap on the column
        self.links, = ax.plot([], [], [], color="gold", lw=6, solid_capstyle="round", zorder=6)
        self.joints = ax.scatter([], [], [], s=70, color="k", depthshade=False, zorder=7)
        self.gripper, = ax.plot([], [], [], color="k", lw=3, zorder=7)
        self.trace_line, = ax.plot([], [], [], color="magenta", lw=1.2, alpha=0.7)
        self.frame_art = [[ax.plot([], [], [], color=c, lw=1.5)[0] for c in ("r", "g", "b")]
                          for _ in range(robot.N + 1)]
        self.status = self.fig.text(0.02, 0.02, "", fontsize=12, weight="bold", color="navy")

        # joint plot
        self.ax_joint.set_title("Joint values (last 8 s)", fontsize=9)
        self.ax_joint.set_xlabel("frame", fontsize=8); self.ax_joint.tick_params(labelsize=7)
        self.ax_joint.set_ylabel("deg  (d2, d5 in cm)", fontsize=8)
        self.joint_lines = [self.ax_joint.plot([], [], lw=1.4, label=n)[0] for n in robot.JOINT_NAMES]
        self.ax_joint.legend(fontsize=7, loc="upper left", ncol=3)
        self.ax_joint.set_ylim(-200, 200); self.ax_joint.grid(alpha=0.3)

    def _build_buttons(self):
        specs = [("Home", self.go_home), ("Floor", self.go_floor), ("Shelf 1", lambda e: self.go_shelf(0)),
                 ("Shelf 2", lambda e: self.go_shelf(1)), ("Shelf 3", lambda e: self.go_shelf(2)),
                 ("Full task", self.full_task), ("Reset", self.reset), ("Frames", self.toggle_frames),
                 ("Workspace", self.toggle_workspace), ("Analysis", self.show_analysis),
                 ("Jog joints", self.open_jog), ("Stop", self.stop)]
        colours = {"Full task": "khaki", "Workspace": "honeydew", "Analysis": "honeydew",
                   "Jog joints": "honeydew", "Stop": "mistyrose"}
        self.buttons = []
        for k, (name, cb) in enumerate(specs):
            col, row = k % 4, k // 4
            bax = self.fig.add_axes([0.655 + col * 0.083, 0.185 - row * 0.058, 0.077, 0.048])
            b = Button(bax, name, color=colours.get(name, "lightsteelblue"), hovercolor="lightskyblue")
            b.label.set_fontsize(9)
            b.on_clicked(cb); self.buttons.append(b)
        tax = self.fig.add_axes([0.715, 0.012, 0.10, 0.038])
        self.target_box = TextBox(tax, "IK target x,y,z ", initial="0.4,-0.4,0.6")
        self.target_box.label.set_fontsize(8)
        self.target_box.on_submit(self.go_custom)
        sax = self.fig.add_axes([0.865, 0.017, 0.09, 0.028])
        self.speed_slider = Slider(sax, "Speed", 0.1, 4.0, valinit=self.speed, valfmt="%.1fx")
        self.speed_slider.label.set_fontsize(8)
        self.speed_slider.on_changed(self._set_speed)
        self.jog_fig = None
        self.ws_art = None

    def _set_speed(self, val):
        self.speed = float(val)

    # ---------------------------------------------------------------- actions
    def _move_to(self, p, label):
        q_goal = robot.inverse_kinematics(p, task.GRASP_PITCH, q_prev=self.q, continuity_weight=0.3)
        if q_goal is None:
            self.label = f"UNREACHABLE: {np.round(p, 2)}"; return
        start = self.queue[-1]["q"] if self.queue else self.q
        for qi in task.joint_move(start.copy(), q_goal, int(2.0 * FPS)):
            self.queue.append({"q": qi, "carry": self.carry, "placed": tuple(self.placed), "label": label})

    def go_home(self, event=None):
        start = self.queue[-1]["q"] if self.queue else self.q
        for qi in task.joint_move(start.copy(), robot.Q_HOME.copy(), int(2.0 * FPS)):
            self.queue.append({"q": qi, "carry": self.carry, "placed": tuple(self.placed),
                               "label": "Moving to home position"})

    def go_floor(self, event=None):
        k = self.floor_idx; self.floor_idx = (k + 1) % 3
        self._move_to(task.OBJECTS[k], f"Reaching floor position {k + 1}")

    def go_shelf(self, k):
        self._move_to(task.place_point(k), f"Reaching {task.SHELVES[k]['name']}")

    def full_task(self, event=None):
        self.reset()
        self.label = "Planning trajectory (inverse kinematics)..."
        self.render(); self.fig.canvas.draw_idle(); plt.pause(0.01)
        self.queue = task.build_full_task(self.q.copy(), fps=FPS)

    def reset(self, event=None):
        self.queue = []; self.carry = None; self.placed = [False] * 3
        self.obj_pos = [p.copy() for p in task.OBJECTS]; self.trace = []
        self.obj_yaw = [np.arctan2(p[1], p[0]) for p in task.OBJECTS]
        self.grip, self.grip_obj = 0.0, None
        self.label = "Objects reset to the floor"

    def toggle_frames(self, event=None):
        self.show_frames = not self.show_frames

    def stop(self, event=None):
        self.queue = []; self.label = "Stopped"

    def go_custom(self, text):
        """Type any x,y,z (metres) and press Enter: the arm solves IK and moves there."""
        try:
            p = np.array([float(v) for v in text.replace(" ", "").split(",")])
            assert p.shape == (3,)
        except Exception:
            self.label = "Enter the target as x,y,z in metres, e.g. 0.4,-0.4,0.6"; return
        self._move_to(p, f"IK target {np.round(p, 2)}")

    # -------------------------------------------------- workspace visualisation
    def toggle_workspace(self, event=None):
        """Monte-Carlo workspace: sample random joint values inside the limits, run forward
        kinematics and plot where the gripper tip can go (coloured by height)."""
        if self.ws_art is not None:
            self.ws_art.remove(); self.ws_art = None
            self.label = "Workspace hidden"; return
        rng = np.random.default_rng(0)
        Q = rng.uniform(robot.LIMITS[:, 0], robot.LIMITS[:, 1], size=(4000, robot.N))
        P = np.array([robot.end_effector(q) for q in Q])
        P = P[P[:, 2] >= 0]                                   # ignore points below the floor
        self.ws_art = self.ax.scatter(P[:, 0], P[:, 1], P[:, 2], c=P[:, 2], cmap="viridis",
                                      s=2, alpha=0.25, depthshade=False, zorder=2)
        self.label = f"Reachable workspace: {len(P)} random FK samples (colour = height)"

    # -------------------------------------------------- trajectory analysis
    def show_analysis(self, event=None):
        """Plot joint position, velocity and acceleration plus gripper speed for the
        whole task, showing that the quintic profiles start and stop smoothly."""
        frames = task.build_full_task(robot.Q_HOME.copy(), fps=FPS)
        Q = np.unwrap(np.array([f["q"] for f in frames]), axis=0)
        t = np.arange(len(Q)) / FPS
        V = np.gradient(Q, t, axis=0); A = np.gradient(V, t, axis=0)
        P = np.array([robot.end_effector(q) for q in Q])
        speed = np.linalg.norm(np.gradient(P, t, axis=0), axis=1)
        fig, axs = plt.subplots(4, 1, figsize=(10, 9), sharex=True)
        fig.canvas.manager.set_window_title("Trajectory analysis - full task")
        units = ["cm" if t == "P" else "deg" for t in robot.JOINT_TYPES]
        for j in range(robot.N):
            k = 100 if robot.JOINT_TYPES[j] == "P" else np.degrees(1)
            lab = f"{robot.JOINT_NAMES[j]} [{units[j]}]"
            axs[0].plot(t, Q[:, j] * k, label=lab)
            axs[1].plot(t, V[:, j] * k)
            axs[2].plot(t, A[:, j] * k)
        axs[3].plot(t, speed, color="k")
        axs[0].set_ylabel("position"); axs[1].set_ylabel("velocity /s"); axs[2].set_ylabel("accel. /s$^2$")
        axs[3].set_ylabel("gripper speed [m/s]"); axs[3].set_xlabel("time [s]")
        axs[0].legend(fontsize=8, ncol=6, loc="upper center", bbox_to_anchor=(0.5, 1.35))
        for a in axs: a.grid(alpha=0.3)
        # shade the phases where an object is carried
        carry = np.array([f["carry"] is not None for f in frames])
        for a in axs:
            a.fill_between(t, 0, 1, where=carry, color="orange", alpha=0.12,
                           transform=a.get_xaxis_transform(), label="carrying object")
        axs[3].legend(fontsize=8, loc="upper right")
        fig.suptitle("Full pick-and-place task: smooth quintic joint moves + straight-line approaches", y=0.995)
        fig.tight_layout(); fig.show()
        self.label = f"Analysis: task takes {t[-1]:.1f} s, peak gripper speed {speed.max():.2f} m/s"

    # -------------------------------------------------- manual jog (forward kinematics)
    def open_jog(self, event=None):
        """Separate window with one slider per joint: drag to drive the robot directly
        (forward kinematics, the D-H table and read-outs update live)."""
        if self.jog_fig is not None and plt.fignum_exists(self.jog_fig.number):
            return
        self.queue = []
        self.jog_fig = plt.figure(figsize=(6, 3.8))
        self.jog_fig.canvas.manager.set_window_title("Jog joints (forward kinematics)")
        self.jog_sliders = []
        for i in range(robot.N):
            lo, hi = robot.LIMITS[i]
            prismatic = robot.JOINT_TYPES[i] == "P"
            k = 1.0 if prismatic else np.degrees(1)
            ax = self.jog_fig.add_axes([0.25, 0.84 - i * 0.145, 0.6, 0.08])
            sl = Slider(ax, robot.JOINT_NAMES[i] + (" [m]" if prismatic else " [deg]"),
                        lo * k, hi * k, valinit=self.q[i] * k)
            sl.on_changed(lambda v, i=i, k=k: self._jog(i, v / k))
            self.jog_sliders.append(sl)
        self.jog_fig.show()
        self.label = "Jog mode: drag the sliders to move each joint"

    def _jog(self, i, value):
        self.queue = []
        q = self.q.copy(); q[i] = value; self.q = q
        if self.carry is not None:
            self.carry = None
        self.label = f"Jog: {robot.JOINT_NAMES[i]} = " + (f"{value:.3f} m" if i == 1 else f"{np.degrees(value):.1f} deg")
        self.render(); self.fig.canvas.draw_idle()

    def _object_tris(self, k):
        V, Fc = self.obj_mesh[k]
        return scene.transform(V, scene.object_pose(self.obj_pos[k], self.obj_yaw[k]))[Fc]

    # ---------------------------------------------------------------- update
    def apply_frame(self, fr):
        self.q = fr["q"]; self.label = fr["label"]
        self.carry = fr["carry"]
        self.grip, self.grip_obj = fr.get("grip", 0.0), fr.get("obj")
        for k in range(3):
            if fr["placed"][k] and self.carry != k:
                self.obj_pos[k] = task.place_point(k)
        self.placed = list(fr["placed"])

    def _tick(self):
        """Called by the timer. At speed s it advances s frames per tick on average
        (e.g. 0.5x shows each frame twice, 2x skips every other frame)."""
        if not self.queue:
            self._acc = 0.0
            return
        self._acc += self.speed
        n = int(self._acc)
        if n == 0:
            return
        self._acc -= n
        fr = None
        for _ in range(min(n, len(self.queue))):
            fr = self.queue.pop(0)
            self.apply_frame(fr)
        self.render()
        self.fig.canvas.draw_idle()

    def render(self):
        q = self.q
        F = robot.forward_kinematics(q)
        P = np.array([T[:3, 3] for T in F])         # origins of frames 0..6
        ee = P[-1]
        if self.carry is not None:
            self.obj_pos[self.carry] = ee.copy()
            self.obj_yaw[self.carry] = q[0]

        # pedestal (frame0 -> frame1), lift column up to its yellow cap, arm from the carriage
        top = np.array([0, 0, robot.D1 + q[1]])
        self.pedestal.set_data_3d([0, 0], [0, 0], [0, robot.D1])
        self.column.set_data_3d([0, 0], [0, 0], [robot.D1, COLUMN_TOP])
        arm = np.vstack([top, P[2:]])
        self.links.set_data_3d(arm[:, 0], arm[:, 1], arm[:, 2])
        jp = np.vstack([P[1], top, P[2], P[3], P[5]])   # waist, lift, shoulder, elbow, wrist pins
        self.joints._offsets3d = (jp[:, 0], jp[:, 1], jp[:, 2])

        # simple two-finger gripper at the tip: opens and closes with the task's grip value
        R = F[-1][:3, :3]
        w_closed = 0.5 * (scene.OBJECTS_SPEC[self.grip_obj]["width"] if self.grip_obj is not None else 0.0)
        side = R[:, 2] * ((1 - self.grip) * 0.045 + self.grip * (w_closed + 0.003))
        back = -R[:, 0] * 0.04
        g = np.array([ee + side + back, ee + side, np.full(3, np.nan),
                      ee - side + back, ee - side, np.full(3, np.nan),
                      ee + side + back, ee - side + back])
        self.gripper.set_data_3d(g[:, 0], g[:, 1], g[:, 2])

        # D-H frames
        L = 0.08
        for i, art in enumerate(self.frame_art):
            o = F[i][:3, 3]
            for j in range(3):
                e = o + L * F[i][:3, j] if self.show_frames else o
                art[j].set_data_3d([o[0], e[0]], [o[1], e[1]], [o[2], e[2]])
                art[j].set_visible(self.show_frames)

        # objects
        for k in range(3):
            self.cube_art[k].set_verts(self._object_tris(k))

        # end-effector trace
        self.trace.append(ee.copy()); self.trace = self.trace[-400:]
        t = np.array(self.trace)
        self.trace_line.set_data_3d(t[:, 0], t[:, 1], t[:, 2])

        # joint history plot
        v = np.degrees(q).copy(); v[robot.PRISMATIC] = q[robot.PRISMATIC] * 100
        self.history.append(v); self.history = self.history[-8 * FPS:]
        h = np.array(self.history); x = np.arange(len(h))
        for j, ln in enumerate(self.joint_lines):
            ln.set_data(x, h[:, j])
        self.ax_joint.set_xlim(0, max(8 * FPS, len(h)))

        # info panel
        self.ax_info.clear(); self.ax_info.axis("off")
        J = robot.manipulability(q)
        txt = ("D-H parameters (standard convention)\n" + robot.dh_table_string() +
               "\n\nCurrent joint values\n" + robot.dh_table_string(q).split("\n", 2)[2] +
               f"\n\nEnd effector  x={ee[0]:+.3f}  y={ee[1]:+.3f}  z={ee[2]:+.3f} m"
               f"\nTool pitch {np.degrees(robot.tool_pitch(q)):+.1f} deg   "
               f"Manipulability w = {J:.3f}")
        self.ax_info.text(0, 1, txt, family="monospace", fontsize=8.6, va="top")
        self.status.set_text(task.caps(self.label))


def save_video(path, azim_sweep=True, speed=SPEED):
    matplotlib.use("Agg")
    from matplotlib.animation import FFMpegWriter
    sim = Simulator(interactive=False)
    frames = ([{"q": robot.Q_HOME.copy(), "carry": None, "placed": (False,) * 3,
                "label": "R-P-R-R-P-R manipulator - home position"}] * FPS
              + task.build_full_task(robot.Q_HOME.copy(), fps=FPS, speed=speed))
    frames += [frames[-1]] * FPS
    writer = FFMpegWriter(fps=FPS, bitrate=4000)
    with writer.saving(sim.fig, path, dpi=100):
        for n, fr in enumerate(frames):
            sim.apply_frame(fr)
            if azim_sweep:
                sim.ax.view_init(elev=24, azim=-60 + 60 * np.sin(2 * np.pi * n / len(frames)))
            sim.render()
            writer.grab_frame()
    print(f"Saved {len(frames)} frames ({len(frames) / FPS:.1f} s) to {path}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--save", metavar="FILE.mp4", help="render the full task to a video and exit")
    ap.add_argument("--speed", type=float, default=SPEED,
                    help="animation speed multiplier, e.g. 0.5 = half speed, 2 = double (default 1)")
    args = ap.parse_args()
    if args.save:
        save_video(args.save, speed=args.speed)
    else:
        Simulator(interactive=True, speed=args.speed)
        plt.show()
