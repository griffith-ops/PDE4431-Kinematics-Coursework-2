"""
task.py - The pick-and-place task: where the objects and shelves are, and how the
robot moves between them (trajectory generation).
"""
import numpy as np
import robot

import scene

CLEARANCE = 0.25       # approach / retreat distance from a pick or place point [m] (tall cans)
GRASP_PITCH = 0.0      # tool pitch for every grasp: level, so the gripper can enter a cubby
SHELF_LIFT = 0.03      # the can is carried this far above the cubby floor, then set down
PICK_CLEARANCE = 0.15  # the open jaws stop this far in front of a can on the floor [m]
PICK_DESCENT = 0.25    # the arm is shaped this high above the can, then lowered by the lift only [m]

# The objects, pick spots and shelf stations are defined in scene.py.
SHELVES = scene.SHELVES
OBJECTS = [scene.pick_point(i) for i in range(3)]          # object centres on the floor
OBJECT_COLOURS = [o["colour"] for o in scene.OBJECTS_SPEC]
OBJECT_NAMES = [o["name"] for o in scene.OBJECTS_SPEC]
place_point = scene.place_point


# ---------------------------------------------------------------------------
# Trajectory generation
# ---------------------------------------------------------------------------
def caps(text):
    """Start every word with a capital letter (the rest is left as it is)."""
    return " ".join(w[:1].upper() + w[1:] for w in text.split(" "))


def quintic(n):
    """Quintic time-scaling s(t) in [0, 1]: zero velocity AND zero acceleration at both
    ends, so the motion starts and stops smoothly (no jerk spikes)."""
    t = np.linspace(0.0, 1.0, max(n, 2))
    return 10 * t**3 - 15 * t**4 + 6 * t**5


def joint_move(q0, q1, n):
    """Joint-space trajectory (each joint follows its own quintic profile)."""
    dq = q1 - q0        # no wrap-around: the waist and wrist stops are at +-180 deg
    return [q0 + s * dq for s in quintic(n)]


def cartesian_move(q0, p0, p1, n, pitch=GRASP_PITCH):
    """Straight-line Cartesian trajectory of the gripper tip.

    Special case - purely vertical moves (lifting and setting down): the prismatic
    lift is parallel to Z0, so moving ONLY d2 moves the gripper exactly straight up or
    down while every other joint stays still. This is exact, needs no IK, and is the
    main reason a prismatic joint was chosen for this robot.

    General case: IK is solved at every step, biased towards the previous posture so
    the joints move continuously."""
    dp = p1 - p0
    lift = np.zeros(robot.N); lift[1] = dp[2]          # move the lift d2 only
    if (np.allclose(dp[:2], 0) and robot.within_limits(q0 + lift)
            and robot.clear_of_floor(q0 + lift)):
        return [q0 + s * lift for s in quintic(n)]
    out, q = [], q0
    for s in quintic(n):
        p = p0 + s * (p1 - p0)
        qn = robot.inverse_kinematics(p, pitch, q_prev=q, continuity_weight=5.0,
                                      n_samples=21, n5_samples=9,
                                      d2_window=0.04, d5_window=0.02)
        if qn is None:   # fall back to a global search
            qn = robot.inverse_kinematics(p, pitch, q_prev=q, continuity_weight=5.0)
        if qn is None:
            raise RuntimeError(f"Point {p} is unreachable")
        out.append(qn)
        q = qn
    return out


def move_frames(q0, q1, fps, speed, max_rate=np.radians(40), t_min=1.5):
    """Duration of a joint move, scaled to the joint that has furthest to travel so that
    no revolute joint goes much faster than ~40 deg/s on average."""
    dq = np.abs(robot.joint_delta(q0, q1))
    dq[robot.PRISMATIC] *= 3                       # ~0.23 m/s for the two slides
    return int(max(t_min, dq.max() / max_rate) / speed * fps)


SWING_TURN = np.radians(35)   # last / first part of a shelf move is a pure waist turn


def shelf_move(q0, q1, fps, speed, into_shelf):
    """Joint move to (into_shelf=True) or away from (False) a pose in front of a cubby.
    The arm changes shape while still turned SWING_TURN away from the shelf, and only
    the waist turns for the last (or first) SWING_TURN. During that turn the gripper
    stays at the same distance from the column, so it cannot swing into the shelf front."""
    dq = q1 - q0        # same (unwrapped) direction as joint_move
    if abs(dq[0]) <= SWING_TURN:
        return joint_move(q0, q1, move_frames(q0, q1, fps, speed))
    turn = np.sign(dq[0]) * SWING_TURN
    if into_shelf:
        q_mid = q1.copy(); q_mid[0] = q1[0] - turn
    else:
        q_mid = q0.copy(); q_mid[0] = q0[0] + turn
    a = joint_move(q0, q_mid, move_frames(q0, q_mid, fps, speed))
    b = joint_move(q_mid, q1, move_frames(q_mid, q1, fps, speed))
    return a + b[1:]


def solve(p, q_prev=None, lift_margin=0.0, pitch=GRASP_PITCH, top_margin=0.0):
    """IK for a waypoint. lift_margin keeps d2 at least that far above the bottom of its
    stroke, so the following vertical move down can be done by the lift alone.
    top_margin keeps d2 at least that far below the top of its stroke, so the same
    posture can first be reached that much higher up."""
    if lift_margin > 0 or top_margin > 0:
        L = robot.LIMITS.copy(); L[1, 0] += lift_margin; L[1, 1] -= top_margin
        q = robot.inverse_kinematics(p, pitch, q_prev=q_prev, continuity_weight=0.05, limits=L)
        if q is not None:
            return q
    q = robot.inverse_kinematics(p, pitch, q_prev=q_prev, continuity_weight=0.05)
    if q is None:
        raise RuntimeError(f"Point {np.round(p, 3)} is unreachable")
    return q


def build_full_task(q_start, fps=30, speed=1.0):
    """
    Build the complete pick-and-place sequence.
    Returns a list of frames: dict(q, carry, placed, label, grip, obj)
        carry  : index of the object held by the gripper (or None)
        placed : tuple of booleans, True once object i sits on its shelf
        grip   : 0 = jaws open, 1 = jaws closed on object `obj` (ramps while gripping)
    """
    T_APPROACH, T_GRIP = 1.3 / speed, 0.6 / speed
    nA, nG = int(T_APPROACH * fps), int(T_GRIP * fps)
    up = np.array([0, 0, CLEARANCE])

    frames, q = [], q_start.copy()
    placed = [False, False, False]

    def add(qs, carry, label, grip=None, obj=None):
        """grip: None = open, a number = held at that value, 'close'/'open' = ramp."""
        n = len(qs)
        if grip == "close":
            g = quintic(n)
        elif grip == "open":
            g = 1.0 - quintic(n)
        else:
            g = np.full(n, 0.0 if grip is None else grip)
        for qi, gi in zip(qs, g):
            frames.append({"q": qi, "carry": carry, "placed": tuple(placed), "label": caps(label),
                           "grip": float(gi), "obj": obj})

    for i in range(3):
        pick, place = OBJECTS[i], place_point(i)
        tag, shelf = OBJECT_NAMES[i], SHELVES[i]["name"]
        # The gripper is level and always points straight away from the column
        # (radially), so every approach and retreat is a straight line along the radius.
        u_pick = np.r_[pick[:2] / np.linalg.norm(pick[:2]), 0.0]
        u_place = np.r_[place[:2] / np.linalg.norm(place[:2]), 0.0]
        pre_pick = pick - PICK_CLEARANCE * u_pick                # in front of the can
        lift = np.array([0, 0, SHELF_LIFT])
        pre_place = place + lift - CLEARANCE * u_place           # in front of the cubby

        # Choose the posture for can height first, then shape the shoulder, elbow,
        # telescope and wrist into it PICK_DESCENT higher up, where the arm is well
        # clear of the floor. The column then lowers the whole arm, which keeps its
        # shape, straight down to can height (a pure lift move).
        drop = np.array([0, 0, PICK_DESCENT])
        q_low = solve(pre_pick, q, top_margin=PICK_DESCENT)
        q_high = q_low.copy(); q_high[1] += PICK_DESCENT
        if i == 0:
            seg = joint_move(q, q_high, move_frames(q, q_high, fps, speed))
        else:    # leaving the previous cubby: turn the waist away first
            seg = shelf_move(q, q_high, fps, speed, into_shelf=False)
        add(seg, None, f"{tag}: shape arm above can")
        seg = cartesian_move(q_high, pre_pick + drop, pre_pick, nA)
        add(seg, None, f"{tag}: lower on column to can height"); q = seg[-1]
        seg = cartesian_move(q, pre_pick, pick, nA)
        add(seg, None, f"{tag}: straight-line approach to can"); q = seg[-1]
        add([q] * nG, None, f"{tag}: close gripper", "close", i)
        seg = cartesian_move(q, pick, pick + up, nA)
        add(seg, i, f"{tag}: lift can", 1.0, i); q = seg[-1]
        q_pre = solve(pre_place, q, lift_margin=SHELF_LIFT)
        add(shelf_move(q, q_pre, fps, speed, into_shelf=True), i, f"{tag}: carry to {shelf}", 1.0, i)
        q = q_pre
        seg = cartesian_move(q, pre_place, place + lift, nA)
        add(seg, i, f"{tag}: slide into {shelf}", 1.0, i); q = seg[-1]
        seg = cartesian_move(q, place + lift, place, nG)
        add(seg, i, f"{tag}: set down on {shelf}", 1.0, i); q = seg[-1]
        placed[i] = True
        add([q] * nG, None, f"{tag}: open gripper - placed", "open", i)
        seg = cartesian_move(q, place, place - CLEARANCE * u_place, nA)
        add(seg, None, f"{tag}: retreat out of {shelf}"); q = seg[-1]

    add(shelf_move(q, robot.Q_HOME.copy(), fps, speed, into_shelf=False), None, "Task complete - return home")
    return frames
