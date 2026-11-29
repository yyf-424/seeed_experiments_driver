#!/usr/bin/env python3
"""Exercise the recorded J2 boundary feedback through the staged MIT recenter."""

from pathlib import Path
import unittest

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


if __name__ == "__main__":
    unittest.main()
