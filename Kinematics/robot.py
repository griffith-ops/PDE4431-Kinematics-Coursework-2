"""
robot.py - Kinematic model of the PDE4431 CW2 "Lift-Arm" manipulator, telescopic
version (Fusion 360 parts: link lengths measured from the CAD).

A 6-joint (R-P-R-R-P-R) industrial manipulator with 7 links (fixed base + 6 moving):
    J1  revolute  - waist, rotates the whole arm about the vertical axis
    J2  prismatic - vertical lifting column (raises/lowers the shoulder)
    J3  revolute  - shoulder pitch
    J4  revolute  - elbow pitch
    J5  prismatic - telescopic forearm: the boom slides in and out of the sleeve
    J6  revolute  - wrist pitch (keeps the gripper level for the side grasp)

All kinematics use the standard (distal) Denavit-Hartenberg convention:
    A_i = Rot_z(theta_i) * Trans_z(d_i) * Trans_x(a_i) * Rot_x(alpha_i)

A prismatic joint always slides along its z_{i-1} axis. To make the forearm slide
along its own length, the elbow frame {4} is turned so that Z4 points along the
forearm (theta offset +90 deg, alpha +90 deg). The telescope row then turns Z back to
the horizontal pin direction (alpha -90 deg), and the wrist row uses a theta offset of
-90 deg so that q6 = 0 means "gripper in line with the forearm".

Units: metres and radians (degrees only for display).
"""
import numpy as np

# ---------------------------------------------------------------------------
# Kinematic parameters (the "D-H table")
# ---------------------------------------------------------------------------
# Lengths measured pin-to-pin from the Fusion 360 parts.
D1 = 0.25     # top of the base turntable = waist joint height above the floor [m]
A2 = 0.2215   # column axis -> shoulder pin (carriage arm)                     [m]
A3 = 0.5972   # upper-arm length (shoulder pin -> elbow pin)                   [m]
# Telescopic forearm (cad/split_forearm_boom.py): elbow pin -> wrist pin distance.
# 0.3702 m with the boom fully in (as exported from Fusion); the boom can slide out
# 0.10 m and still keep 30 mm of overlap inside the sleeve tube.
D5_MIN, D5_MAX = 0.3702, 0.4702
# The whole gripper is scaled up by GRIPPER_SCALE about the wrist pin
# (cad/scale_gripper.py), so the tool length scales too: 150 mm in the Fusion part.
GRIPPER_SCALE = 2.0
A6 = 0.150 * GRIPPER_SCALE           # wrist pin -> grip centre (0.30 m)   [m]

DH = [
    # type, theta,        d,    a,    alpha
    ("R",   0.0,          D1,   0.0,  0.0),          # J1 waist
    ("P",   0.0,          0.0,  A2,   np.pi / 2),    # J2 lift column (d2 is variable)
    ("R",   0.0,          0.0,  A3,   0.0),          # J3 shoulder
    ("R",   np.pi / 2,    0.0,  0.0,  np.pi / 2),    # J4 elbow (turns Z4 along the forearm)
    ("P",   0.0,          0.0,  0.0, -np.pi / 2),    # J5 telescope (d5 is variable)
    ("R",  -np.pi / 2,    0.0,  A6,   0.0),          # J6 wrist pitch
]
N = len(DH)

JOINT_NAMES = ["q1 waist", "d2 lift", "q3 shoulder", "q4 elbow", "d5 telescope", "q6 wrist"]
JOINT_TYPES = [row[0] for row in DH]
PRISMATIC = [i for i, t in enumerate(JOINT_TYPES) if t == "P"]   # [1, 4]
REVOLUTE = [i for i, t in enumerate(JOINT_TYPES) if t == "R"]    # [0, 2, 3, 5]

# Joint limits (rad for revolute, m for prismatic)
LIMITS = np.array([
    [-np.pi,           np.pi],             # q1
    [0.08,             0.875],             # d2  (150 mm carriage on a 255-1200 mm column)
    [np.radians(-90),  np.radians(150)],   # q3
    [np.radians(-160), np.radians(160)],   # q4
    [D5_MIN,           D5_MAX],            # d5
    [-np.pi,           np.pi],             # q6
])

Q_HOME = np.array([0.0, 0.45, np.radians(60), np.radians(-120), D5_MIN, np.radians(-30)])


def dh_matrix(theta, d, a, alpha):
    """Homogeneous transform for one D-H row (standard convention)."""
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array([
        [ct, -st * ca,  st * sa, a * ct],
        [st,  ct * ca, -ct * sa, a * st],
        [0.0,      sa,       ca,      d],
        [0.0,     0.0,      0.0,    1.0],
    ])


def forward_kinematics(q):
    """
    Forward kinematics.
    Returns a list of 7 homogeneous transforms: T0 (base), T0_1, ..., T0_6.
    T0_6 is the pose of the grip centre (end effector).
    """
    T = np.eye(4)
    frames = [T.copy()]
    for qi, (jtype, theta, d, a, alpha) in zip(q, DH):
        if jtype == "R":
            A = dh_matrix(theta + qi, d, a, alpha)
        else:
            A = dh_matrix(theta, d + qi, a, alpha)
        T = T @ A
        frames.append(T.copy())
    return frames


def end_effector(q):
    """Position (x, y, z) of the grip centre."""
    return forward_kinematics(q)[-1][:3, 3]


def tool_pitch(q):
    """Pitch of the tool in the arm's vertical plane (0 = horizontal, -pi/2 = pointing down)."""
    return q[2] + q[3] + q[5]


def wrist_bend(q):
    """Angle between the forearm and the gripper (0 = straight in line)."""
    return abs(wrap(q[5]))


def within_limits(q, tol=1e-9, limits=None):
    L = LIMITS if limits is None else limits
    return bool(np.all(q >= L[:, 0] - tol) and np.all(q <= L[:, 1] + tol))


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def joint_delta(q0, q1):
    """q1 - q0, with revolute differences wrapped to [-pi, pi)."""
    dq = np.asarray(q1, float) - np.asarray(q0, float)
    dq[REVOLUTE] = wrap(dq[REVOLUTE])
    return dq


# ---------------------------------------------------------------------------
# Jacobian & manipulability
# ---------------------------------------------------------------------------
def jacobian(q):
    """
    Geometric Jacobian (6x6) built from the D-H frames.
      revolute  i: Jv = z_{i-1} x (p_e - p_{i-1}),  Jw = z_{i-1}
      prismatic i: Jv = z_{i-1},                    Jw = 0
    """
    frames = forward_kinematics(q)
    pe = frames[-1][:3, 3]
    J = np.zeros((6, N))
    for i in range(N):
        z = frames[i][:3, 2]
        p = frames[i][:3, 3]
        if JOINT_TYPES[i] == "R":
            J[:3, i] = np.cross(z, pe - p)
            J[3:, i] = z
        else:
            J[:3, i] = z
    return J


def manipulability(q):
    """Yoshikawa manipulability index of the translational Jacobian, sqrt(det(Jv Jv^T))."""
    Jv = jacobian(q)[:3, :]
    return float(np.sqrt(max(np.linalg.det(Jv @ Jv.T), 0.0)))


# ---------------------------------------------------------------------------
# Inverse kinematics (analytical + redundancy resolution)
# ---------------------------------------------------------------------------
def ik_given_prismatics(target, d2, d5, pitch=0.0, elbow_up=True):
    """
    Closed-form IK when BOTH sliding joints (lift d2 and telescope d5) are fixed.
    With d5 fixed the forearm is a link of length d5, so the shoulder and elbow are
    solved like a planar 2-link arm (law of cosines).
    target : (x, y, z) of the grip centre in the base frame
    pitch  : tool pitch (0 = level, -90 deg = pointing at the floor)
    Returns q (6,) or None if unreachable for this (d2, d5).
    """
    x, y, z = target
    q1 = np.arctan2(y, x)
    r = np.hypot(x, y) - A2                # radial distance from shoulder axis
    rw = r - A6 * np.cos(pitch)            # wrist pin (radial)
    zw = z - A6 * np.sin(pitch)            # wrist pin (height)
    h = zw - (D1 + d2)                     # height of wrist pin above shoulder
    c4 = (rw**2 + h**2 - A3**2 - d5**2) / (2 * A3 * d5)
    if abs(c4) > 1.0:
        return None
    q4 = np.arccos(np.clip(c4, -1, 1))
    if elbow_up:
        q4 = -q4
    q3 = np.arctan2(h, rw) - np.arctan2(d5 * np.sin(q4), A3 + d5 * np.cos(q4))
    q6 = wrap(pitch - q3 - q4)
    return np.array([q1, d2, wrap(q3), q4, d5, q6])


ELBOW_MIN_Z = 0.30    # elbow pin must stay this high above the floor [m] (keeps the arm off the floor)
WRIST_MIN_Z = 0.05    # wrist pin must stay this high above the floor [m]


def clear_of_floor(q):
    """True if the elbow and wrist pins (and so the whole forearm) stay above the floor."""
    F = forward_kinematics(q)
    return F[3][2, 3] >= ELBOW_MIN_Z and F[5][2, 3] >= WRIST_MIN_Z


STROKE_WEIGHT = 0.2   # keep both slides away from their end stops
BEND_WEIGHT = 0.6     # keep the gripper close to in line with the forearm


def posture_cost(q):
    """Score of a posture (bigger is better):
        manipulability                    - stay far from singularities (dexterity)
        - STROKE_WEIGHT * stroke term     - 0 at mid-stroke, 1 at an end stop
        - BEND_WEIGHT * (bend / 90 deg)^2 - avoid sharp folds between forearm and gripper
    """
    lo, hi = LIMITS[PRISMATIC, 0], LIMITS[PRISMATIC, 1]
    u = (q[PRISMATIC] - (lo + hi) / 2) / ((hi - lo) / 2)
    return (manipulability(q) - STROKE_WEIGHT * float(np.mean(u**2))
            - BEND_WEIGHT * (wrist_bend(q) / (np.pi / 2))**2)


def inverse_kinematics(target, pitch=0.0, q_prev=None, n_samples=81, n5_samples=11,
                       continuity_weight=0.0, d2_window=None, d5_window=None, limits=None):
    """
    Full IK for the redundant R-P-R-R-P-R arm.

    The arm has 6 joints but the task (x, y, z, tool pitch) only fixes 4, so there are
    TWO spare degrees of freedom: for any reachable target there is a whole family of
    solutions, one for each pair (lift height d2, forearm length d5). We sample a grid
    over (d2, d5), solve the other four joints in closed form, drop solutions outside
    the joint limits or with the elbow too close to the floor, and keep the one with
    the best

        posture_cost(q) - continuity_weight * |q - q_prev|

    d2_window / d5_window : only search that far either side of q_prev (fast local
                            search along a path).
    limits                : optional replacement joint-limit table.
    """
    L = LIMITS if limits is None else limits

    def grid(idx, n, window):
        lo, hi = L[idx]
        if window is not None and q_prev is not None:
            lo, hi = max(lo, q_prev[idx] - window), min(hi, q_prev[idx] + window)
        return np.linspace(lo, hi, n)

    best, best_cost = None, -np.inf
    for d2 in grid(1, n_samples, d2_window):
        for d5 in grid(4, n5_samples, d5_window):
            for elbow_up in (True, False):
                q = ik_given_prismatics(target, d2, d5, pitch, elbow_up)
                if q is None or not within_limits(q, limits=L) or not clear_of_floor(q):
                    continue
                cost = posture_cost(q)
                if q_prev is not None and continuity_weight > 0:
                    cost -= continuity_weight * np.linalg.norm(joint_delta(q_prev, q))
                if cost > best_cost:
                    best, best_cost = q, cost
    return best


def dh_table_string(q=None):
    """Human-readable D-H table (used by the GUI and README)."""
    lines = ["Joint | type |   theta   |    d     |   a   | alpha",
             "------+------+-----------+----------+-------+------"]
    for i, (jt, th, d, a, al) in enumerate(DH):
        if jt == "R":
            off = f"{np.degrees(th):+.0f}" if th else ""
            th_s = f"q{i+1}{off}" if q is None else f"{np.degrees(q[i] + th):7.1f}deg"
            d_s = f"{d:.2f}"
        else:
            th_s = f"{np.degrees(th):.0f}"
            d_s = f"d{i+1}" if q is None else f"{q[i] + d:.3f}m"
        lines.append(f"  {i+1}   |  {jt}   | {th_s:>9} | {d_s:>8} | {a:.4f}| {np.degrees(al):4.0f}")
    return "\n".join(lines)


if __name__ == "__main__":
    print(dh_table_string())
    print("\nHome pose EE:", np.round(end_effector(Q_HOME), 3))
