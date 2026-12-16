"""Exercise MitTrajectory.run and the controller/driver on a fixed mock encoder."""
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import subprocess
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "ros2_ws/src/b601_demos"))
from b601_demos import mit_trajectory as mit
from b601_demos.trajectory_utils import make_trajectory

CONFIG = mit.load_project_config()
PERIOD = 1 / CONFIG["tools"]["dm_mit_move"]["rate"]
ARM = CONFIG["robot"]["arm_joints"]
GRIP = CONFIG["robot"]["gripper_joint"]
MEASURED = dict(zip([*ARM, GRIP], [.1, -.2, -.5, .4, .5, .6, .02]))


class Bench:
    """Run just the action's validation and sampling loop without a ROS node."""
    check_positions = mit.MitTrajectory.check_positions
    check_active = mit.MitTrajectory.check_active
    estopped = False
    period = PERIOD
    service_timeout = 1.0
    grip_refresh = .1
    gripper = GRIP
    execution = CONFIG["moveit"]["trajectory_execution"]
    limits = CONFIG["joints"]
    joints = list(MEASURED)

    def __init__(self):
        self.client = self
        self.status = {"session": "test"}
        self.samples = []
        self.tick = 0

    def now(self):
        return round(self.tick * PERIOD * 1e9) * 1e-9

    def advance(self, period):
        assert period == PERIOD
        self.tick += 1

    def measured(self, names):
        return mit.JointTrajectoryPoint(positions=[MEASURED[j] for j in names])

    def publish(self, msg):
        i = msg.name.index("joint3")
        self.samples.append((msg.position[i], msg.velocity[i]))

    def set_joints(self, positions, timeout, *, velocities, **kwargs):
        self.samples.append((positions["joint3"], velocities.get("joint3", 0.)))
        self.status["last_applied_id"] = "1"
        return 1

    def publish_feedback(self, *args):
        pass  # Test the outgoing reference, not the action's feedback transport.

    def sample(self, joint, points):
        times, values = zip(*points)
        request = mit.FollowJointTrajectory.Goal(
            trajectory=make_trajectory([joint], [[q] for q in values], times))
        handle = SimpleNamespace(request=request, is_cancel_requested=False)
        args = mit.MitTrajectory.validate(self, request)
        with patch.object(mit.rclpy, "ok", return_value=True), patch.object(mit, "sleep", self.advance):
            mit.MitTrajectory.run(self, handle, "test", *args, {}, {})
        return self.samples


def run(binary, yaml):
    assert PERIOD == .02
    # The same endpoint, comparing a continuous path across its middle knot
    # with two calls whose second request starts at a different encoder value.
    whole = Bench().sample("joint3", [(0., -.54), (.2, -.52), (.6, -.48)])
    assert len(whole) == 31
    assert all(abs(q - (-.54 + i * .002)) < 1e-8 for i, (q, _) in enumerate(whole))
    cases = {
        "whole": whole,
        "explicit_previous": Bench().sample("joint3", [(0., -.52), (.4, -.48)]),
        "explicit_measured": Bench().sample("joint3", [(0., -.50), (.2, -.49), (.4, -.48)]),
        "timed_single": Bench().sample("joint3", [(.4, -.48)]),
        "immediate_single": Bench().sample("joint3", [(0., -.48)]),
        "gripper_only": Bench().sample(GRIP, [(.4, .021)]),
    }
    assert cases["immediate_single"] == [(-.48, 0.)]
    assert all(q == -.50 and v == 0. for q, v in cases["gripper_only"])
    for a, b in [("whole", "explicit_previous"), ("timed_single", "explicit_measured")]:
        assert len(cases[b]) == 21
        assert all(abs(x - y) < 1e-8 for pair in zip(cases[a][-21:], cases[b])
                   for x, y in zip(*pair))
    # Same gripper command with no pre-existing error, and the opposite error.
    cases["zero_error"] = cases["gripper_only"]
    cases["reverse_error"] = cases["gripper_only"]
    initial = {"whole": -.54, "zero_error": -.50, "reverse_error": -.48}
    # Only the J3 samples cross the process boundary. Other axes are static.
    payload = ""
    for name, samples in cases.items():
        previous = initial.get(name, -.52)
        payload += f"{name} {previous} {len(samples)}\n"
        payload += "".join(f"{q} {v}\n" for q, v in samples)
    proc = subprocess.run([binary, yaml, "--trajectory-join"], input=payload,
                          text=True, stdout=subprocess.PIPE, check=True, timeout=30)
    traces = {name: {} for name in cases}
    for line in proc.stdout.splitlines():
        if line.startswith("TRACE "):
            _, name, ms, q, p, d = line.split()
            traces[name][int(ms)] = (float(q), float(p), float(d))
    for name, rows in traces.items():
        assert len(rows) == len(cases[name]) * 4 + 16
        previous = initial.get(name, -.52)
        for q, _, _ in rows.values():
            assert abs(q - previous) <= .002501
            previous = q
        print(name, "samples", len(cases[name]), "first", cases[name][0],
              "ms:(q,P,D)", {t: rows[t] for t in [5, 20, 40, 60] if t in rows})
    for ms, state in traces["explicit_previous"].items():
        assert traces["whole"][ms + 200] == state
    assert traces["timed_single"] == traces["explicit_measured"]
    assert traces["whole"][240][0] == -.518
    assert traces["timed_single"][40][0] == -.50
    assert traces["immediate_single"][5][0] == -.5175
    assert traces["immediate_single"][80][0] == -.48
    assert traces["timed_single"][40][2] == .25
    assert traces["gripper_only"][40][0] == -.50
    assert all(row == (-.50, 0., 0.) for row in traces["zero_error"].values())
    assert traces["reverse_error"][20][1] > 1.19
    assert traces["reverse_error"][40][1] == 0.


if __name__ == "__main__":
    run(*sys.argv[1:])
