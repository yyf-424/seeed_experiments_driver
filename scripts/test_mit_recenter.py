#!/usr/bin/env python3
"""Exercise the recorded J2 boundary feedback through the staged MIT recenter."""

from pathlib import Path
import unittest
from threading import Condition, Lock
from unittest.mock import Mock, patch

from std_srvs.srv import Trigger

from b601_description.project_config import load_project_config
from b601_demos.mit_recenter import MitRecenter
from b601_demos.trajectory_utils import mit_recenter_bounds


PROJECT = Path(__file__).resolve().parents[1] / "ros2_ws/src/b601_description/config/b601_project.yaml"
RECORDED = (-0.37500168, 0.000266658, -0.19171072, 0.76621988, -0.14423101, -0.24315917)


class RecenterBoundaryTest(unittest.TestCase):
    def fixture(self, positions):
        project = load_project_config(PROJECT)
        node = object.__new__(MitRecenter)
        names = project["robot"]["arm_joints"]
        node.joints = names
        park = project["recenter"]
        mit = park["mit"]
        node.j2, node.j4 = names.index("joint2"), names.index("joint4")
        node.other_axes = tuple(i for i in range(len(names)) if i != node.j4)
        node.home = tuple(park["joints"][name] for name in names)
        node.bounds = [(project["joints"][name]["min_pos"], project["joints"][name]["max_pos"])
                       for name in names]
        node.home_bounds = mit_recenter_bounds(project)
        node.lift_tracking_tolerance = mit["joint4_lift_tracking_tolerance_rad"]
        node.clearance = mit["joint4_clearance_rad"]
        node.minimum_lift = mit["joint4_minimum_lift_rad"]
        node.j2_feedback_upper = node.bounds[node.j2][1] + mit.get("joint2_feedback_upper_allowance_rad", 0.0)
        phases = []

        def move(label, goal, reached, *_):
            nonlocal positions
            if any(value != node.bounded(i, value) for i, value in enumerate(goal)):
                raise RuntimeError(f"{label}：归中目标超出整机关节限位")
            phases.append((label, tuple(goal)))
            positions = tuple(goal)
            self.assertTrue(reached(positions))
            return list(goal)

        node.feedback = lambda: (0.0, positions, 0.01)
        node.move = move
        return node, phases

    def test_recorded_feedback_allows_j4_clearance_without_a_positive_j2_command(self):
        node, phases = self.fixture(RECORDED)
        node.run_sequence()
        self.assertEqual([label for label, _ in phases], ["J4 上抬", "其余关节归中", "J4 回落"])
        self.assertEqual(phases[0][1][node.j2], 0.0)

    def test_staged_empty_park_reaches_original_bounds_after_unloading(self):
        for q2, good in [(-.02346, True), (-.02842, True), (-.02843, False), (.0011, False)]:
            q = [1.666, -1.54, -.297, -1.196, .32, 0.]
            node, _ = self.fixture(q)
            node.collision_client = Mock()
            node.feedback = lambda: (0., q, .034)
            goals = []
            def move(label, goal, reached, *_):
                goals.append(tuple(goal))
                q[:] = goal
                q[1] = q2 if len(goals) < 3 else -.017
                if not reached(q):
                    raise RuntimeError(label)
                return list(goal)
            node.move = move
            if good:
                node.run_sequence(staged=True)
                self.assertEqual([g[3] for g in goals], [-1.196, -.11, -.11, node.home[3]])
                self.assertTrue(node.at_home(q, range(6)))
                q[1] = -.02346
                self.assertFalse(node.at_home(q, range(6)))
            else:
                with self.assertRaises(RuntimeError):
                    node.run_sequence(staged=True)
                self.assertEqual(len(goals), 1)

    def test_staged_park_needs_moveit_and_original_final_j2(self):
        node, phases = self.fixture((0., -.02346, 0., -1.2, 0., 0.))
        node.collision_client = None
        with self.assertRaisesRegex(RuntimeError, "MoveIt"):
            node.run_sequence(staged=True)
        self.assertEqual(phases, [])
        node.collision_client = Mock()
        def move(label, goal, reached, *_):
            q = list(goal)
            q[1] = -.02346
            if not reached(q):
                raise RuntimeError(label)
            return list(goal)
        node.move = move
        with self.assertRaisesRegex(RuntimeError, "其余关节归中"):
            node.run_sequence(staged=True)

    def test_feedback_above_the_allowance_still_rejects_the_first_goal(self):
        pose = list(RECORDED)
        pose[1] = 0.0011
        node, phases = self.fixture(pose)
        with self.assertRaisesRegex(RuntimeError, "归中目标超出整机关节限位"):
            node.run_sequence()
        self.assertEqual(phases, [])

    def test_parking_feedback_uses_the_same_positive_boundary_as_the_disable_gate(self):
        node, _ = self.fixture(RECORDED)
        parked = list(node.home)
        parked[node.j2] = 0.001
        self.assertTrue(node.at_home(parked, range(len(parked))))
        parked[node.j2] = 0.0011
        self.assertFalse(node.at_home(parked, range(len(parked))))


class EmptyParkingTest(unittest.TestCase):
    def fixture(self):
        node = object.__new__(MitRecenter)
        node.joints = ("arm",)
        node.gripper = "finger_left"
        node.home_bounds = ((-.01, .01),)
        node.settle = .04
        node.phase_timeout, node.feedback_timeout, node.state_check_timeout = 1., .1, .1
        node.jaw_upper = .05
        node.closed, node.close_speed, node.jaw_tolerance = 0., .05, .002
        node.changed = Condition()
        node.running = Lock()
        node.get_logger = Mock()
        node.collision_client = node.startup_timer = None
        node.wait_for_start_feedback = Mock()
        node.feedback = Mock(return_value=(0., (0.,), .02))
        node.target_client = Mock()
        node.completed = Mock()
        node.run_sequence = Mock()
        node.last_dispatch = 123
        return node

    def test_legacy_and_automatic_paths(self):
        node = self.fixture()
        order = []
        node.run_sequence.side_effect = lambda: order.append("arm")
        node.close_empty_gripper = lambda: order.append("jaw")
        self.assertTrue(node.recenter(None, Trigger.Response()).success)
        self.assertEqual(order, ["arm"])
        for enabled in (True, False):
            order.clear()
            node.close_on_startup = enabled
            node.startup_timer = Mock()
            node.startup_recenter()
            self.assertEqual(order, ["arm", "jaw"] if enabled else ["arm"])
        order.clear()
        self.assertTrue(node.park_empty(None, Trigger.Response()).success)
        self.assertEqual(order, ["arm", "jaw"])

    def test_no_closure_after_unsuccessful_arm_or_missing_feedback(self):
        for failure in ("arm", "drift", "missing"):
            with self.subTest(failure=failure):
                node = self.fixture()
                if failure == "arm":
                    node.run_sequence.side_effect = RuntimeError("arm")
                else:
                    node.feedback.return_value = (0., (.1 if failure == "drift" else 0.,), None)
                self.assertFalse(node.park_empty(None, Trigger.Response()).success)
                node.target_client.set_joint.assert_not_called()
                self.assertTrue(node.target_client.release.call_args.kwargs["hold"])
                self.assertEqual(node.completed.publish.call_count, 1)
                self.assertEqual(node.completed.publish.call_args.args[0].data, 0)

    def test_blocked_jaw_never_confirms_or_ramps_past_feedback(self):
        node = self.fixture()
        t = [0.]
        def clock():
            t[0] += .005
            return t[0]
        node.feedback.side_effect = lambda: (clock(), (0.,), .02)
        with patch("b601_demos.mit_recenter.monotonic", clock):
            result = node.park_empty(None, Trigger.Response())
        self.assertFalse(result.success)
        goals = [c.args[1] for c in node.target_client.set_joint.call_args_list]
        self.assertTrue(goals)
        self.assertGreaterEqual(min(goals), .02 - node.jaw_tolerance)
        self.assertTrue(node.target_client.release.call_args.kwargs["hold"])


if __name__ == "__main__":
    unittest.main()
