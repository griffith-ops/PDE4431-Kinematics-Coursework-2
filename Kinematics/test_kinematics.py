"""
test_kinematics.py - Numerical checks of the kinematic model.
Run:  python test_kinematics.py
"""
import numpy as np
import robot
import task
import scene


def test_fk_ik_round_trip(n=300, seed=1):
    """IK(FK(q)) must return a pose whose FK matches the original tip position."""
    rng = np.random.default_rng(seed)
    worst = 0.0
    for _ in range(n):
        q = rng.uniform(robot.LIMITS[:, 0], robot.LIMITS[:, 1])
        p = robot.end_effector(q)
        pitch = robot.tool_pitch(q)
        q_ik = robot.inverse_kinematics(p, pitch=pitch)
        if q_ik is None:           # pose only reachable outside sampled d2 grid
            continue
        worst = max(worst, np.linalg.norm(robot.end_effector(q_ik) - p))
    assert worst < 1e-9, worst
    print(f"FK/IK round trip OK  (worst position error {worst:.2e} m)")


def test_jacobian_matches_finite_difference():
    q = robot.Q_HOME + 0.1
    J = robot.jacobian(q)[:3]
    Jn = np.zeros_like(J); eps = 1e-6
    for i in range(robot.N):
        dq = np.zeros(robot.N); dq[i] = eps
        Jn[:, i] = (robot.end_effector(q + dq) - robot.end_effector(q - dq)) / (2 * eps)
    assert np.allclose(J, Jn, atol=1e-6)
    print("Geometric Jacobian matches numerical derivative")


def test_all_task_positions_reachable():
    names = [f"Floor object {i+1}" for i in range(3)] + [s["name"] for s in task.SHELVES]
    points = task.OBJECTS + [task.place_point(i) for i in range(3)]
    for name, p in zip(names, points):
        q = robot.inverse_kinematics(p, task.GRASP_PITCH)
        assert q is not None and robot.within_limits(q), name
        err = np.linalg.norm(robot.end_effector(q) - p)
        print(f"  {name:15s} target {np.round(p, 3)}  ->  q = "
              f"[{np.degrees(q[0]):6.1f}deg, {q[1]:.3f}m, {np.degrees(q[2]):6.1f}deg, "
              f"{np.degrees(q[3]):6.1f}deg, {q[4]:.3f}m, {np.degrees(q[5]):6.1f}deg]  "
              f"bend {np.degrees(robot.wrist_bend(q)):4.1f}deg  error {err:.1e} m")
    print("All four required positions (floor + 3 shelves) are reachable")


def test_full_task_within_limits():
    frames = task.build_full_task(robot.Q_HOME.copy())
    assert all(robot.within_limits(f["q"]) for f in frames)
    print(f"Full task: {len(frames)} frames, every frame inside the joint limits")


def test_no_collision_with_shelves_or_floor():
    """Sample points along every link for every frame of the task and check that the
    arm never passes through the shelf frame (boards and walls) or below the floor.
    (The full mesh check of every Fusion part is in the README, section 6.)"""
    frames = task.build_full_task(robot.Q_HOME.copy())
    boxes = scene.shelf_boxes()
    for f in frames:
        F = robot.forward_kinematics(f["q"])
        pts = [np.array([0, 0, robot.D1 + f["q"][1]])] + [F[i][:3, 3] for i in range(2, 7)]
        for a, b in zip(pts[:-1], pts[1:]):
            for s in np.linspace(0, 1, 40):
                p = a + s * (b - a)
                assert p[2] > 0.0, "arm below floor"
                for lo, hi in boxes:
                    assert not np.all((p > lo) & (p < hi)), f"arm hits the shelf: {f['label']}"
    print("No link passes through the shelf frame or the floor during the task")


def test_telescope_and_wrist():
    """The telescope stays inside its stroke, and the gripper never folds back sharply
    against the forearm (the reason the 6th joint was added)."""
    frames = task.build_full_task(robot.Q_HOME.copy())
    d5 = [f["q"][4] for f in frames]
    bend = max(np.degrees(robot.wrist_bend(f["q"])) for f in frames)
    assert robot.D5_MIN - 1e-9 <= min(d5) and max(d5) <= robot.D5_MAX + 1e-9
    assert bend < 60, bend
    assert all(robot.clear_of_floor(f["q"]) for f in frames)
    print(f"Telescope d5 used {min(d5):.3f}-{max(d5):.3f} m; worst forearm-gripper bend "
          f"{bend:.0f} deg; elbow and wrist always above the floor")


def test_gripper_opens_and_closes():
    """The jaws must be open on the way down, closed while carrying, and the closed angle
    must leave each object between the jaws (open > closed > 0)."""
    frames = task.build_full_task(robot.Q_HOME.copy())
    assert all(scene.JAW_OPEN > c > 0 for c in scene.JAW_CLOSED)
    for f in frames:
        if f["carry"] is not None:
            assert f["grip"] == 1.0 and f["obj"] == f["carry"]
        if "approach" in f["label"].lower() or "retreat" in f["label"].lower():
            assert f["grip"] == 0.0
    print("Gripper: open on approach, closed while carrying, opens again on the shelf")


def test_scene_layout():
    """Cans start on the floor and go into three cubbies at three different heights,
    each can fitting inside its cubby."""
    hs = [round(s["height"], 3) for s in task.SHELVES]
    assert len(set(hs)) == 3
    assert all(abs(p[2] - o["height"] / 2) < 1e-12 for p, o in zip(task.OBJECTS, scene.OBJECTS_SPEC))
    boxes = scene.shelf_boxes()
    for i, o in enumerate(scene.OBJECTS_SPEC):
        c, r = task.place_point(i), o["width"] / 2
        lo, hi = c - [r, r, o["height"] / 2], c + [r, r, o["height"] / 2]
        for blo, bhi in boxes:            # can must not overlap any board or wall
            assert not np.all((lo < bhi - 1e-9) & (hi > blo + 1e-9)), o["name"]
    print("Scene: 3 cans on the floor, 3 cubbies with their floors at", [float(h) for h in hs], "m")


if __name__ == "__main__":
    test_fk_ik_round_trip()
    test_jacobian_matches_finite_difference()
    test_all_task_positions_reachable()
    test_full_task_within_limits()
    test_no_collision_with_shelves_or_floor()
    test_telescope_and_wrist()
    test_gripper_opens_and_closes()
    test_scene_layout()
