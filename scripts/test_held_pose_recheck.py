"""Tests for grasp retention and fresh RGB-D evidence during a held view change."""

from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

from b601_task_execution.container_motion import ContainerMotion, GeometryRejected


MODULE = "b601_task_execution.container_motion"
VIEWPOINT = {"xyz_m": [.3, .01, .12], "tcp_xyzw": [0., 1., 0., 0.], "duration_s": .5}


class HeldPoseRecheckTest(unittest.TestCase):
    def setUp(self):
        self.trial = ContainerMotion.__new__(ContainerMotion)
        self.reference = SimpleNamespace(capture_s=.8, arm_command=(0.,) * 6,
                                         tcp_xyz_m=(.3, 0., .12), tcp_xyzw=(0., 1., 0., 0.))
        self.trial.observation_attempts = []
        sample = SimpleNamespace(tcp_xyz_m=(.32, 0., .12), bilateral_contact=True)
        self.sensors = SimpleNamespace(held_pose_reference=self.reference, time=2.,
                                       last_arm_command=np.full(6, .1), last_grip_command=0.,
                                       kind="block", sample=Mock(return_value=sample), sync=Mock(),
                                       begin_phase=Mock(), step=Mock(), settle=Mock(), remember_held_pose=Mock())
        self.trial.sensors = self.sensors
        self.before = {"rgbd_capture_s": 1., "fused_sample_valid": False, "current_rgbd_obstacles": []}
        self.after = {**self.before, "rgbd_capture_s": 2.2, "fused_sample_valid": True}
        self.trial.evidence = Mock(side_effect=[self.before, self.after, self.after, self.after])
        self.trial.refresh_before_judgment = Mock()

    def test_carry_keeps_only_paired_held_viewpoints(self):
        self.trial.track_carry_view(dict(paired=False, held=True))
        self.trial.track_carry_view(dict(paired=True, held=False))
        self.sensors.remember_held_pose.assert_not_called()
        self.trial.track_carry_view(dict(paired=True, held=True))
        self.trial.observed_drop = True
        self.trial.track_carry_view(dict(paired=True, held=True))
        self.sensors.remember_held_pose.assert_called_once()

    def test_carry_recovered_at_rest_does_not_move(self):
        self.sensors.next_observation = Mock()
        self.sensors.sample.return_value.released = False
        self.trial.observe = Mock()
        self.trial.recover_carry_view()
        self.sensors.next_observation.assert_called_once_with(1.)
        self.trial.observe.assert_not_called()
        self.assertTrue(self.trial.view_receipt(self.trial.observation_attempts[0])["pose_available"])

    def test_lost_load_cancels_the_held_view_reference(self):
        self.sensors.next_observation = Mock(side_effect=lambda _: setattr(self.sensors, "held_pose_reference", None))
        self.after["fused_sample_valid"] = False
        self.trial.observe = Mock()
        self.trial.recover_carry_view()
        self.trial.observe.assert_not_called()

    def test_visible_release_gets_fresh_observation_before_outcome_check(self):
        self.sensors.sample.return_value.released = True
        self.sensors.next_observation = Mock()
        self.trial.observe = Mock(return_value=dict(result="viewpoint_motion_executed", before=self.before,
                                                    after=self.after))
        self.trial.evidence.side_effect = [self.before, self.before, dict(self.after, rgbd_capture_s=2.4)]
        self.trial.recover_carry_view()
        self.trial.observe.assert_called_once()
        self.sensors.settle.assert_called_once()
        self.assertEqual(self.trial.observation_attempts[-1]["result"], "carry_release_refresh")

    def test_missing_pose_uses_last_verified_held_view(self):
        self.trial.move_to_observation_view = Mock()
        report = self.trial.observe()
        waypoints, reference, obstacles = self.trial.move_to_observation_view.call_args.args
        self.assertEqual(waypoints[0]["xyz_m"], list(self.reference.tcp_xyz_m))
        self.assertIs(reference, self.reference)
        self.assertEqual(obstacles, [])
        view = self.trial.view_receipt(report)
        self.assertEqual(view["requested_view"]["xyz_m"], list(self.reference.tcp_xyz_m))
        self.assertTrue(report["held_pose_recheck"]["verified"])
        self.sensors.remember_held_pose.assert_called_once()

    def test_rejects_frame_captured_before_the_motion_ended(self):
        self.after["rgbd_capture_s"] = 1.9
        self.trial.move_to_observation_view = Mock()
        report = self.trial.observe([VIEWPOINT])
        self.assertFalse(report["held_pose_recheck"]["verified"])
        self.sensors.remember_held_pose.assert_not_called()

    def test_payload_collision_prevents_motion(self):
        geometry = SimpleNamespace(command_arm=np.zeros(6), command_grip=.02,
                                   allow_planned_contacts=True, fixture_ids={"unexpected_obstacle": 0},
                                   data=SimpleNamespace(mocap_pos=np.zeros((1, 3))),
                                   snapshot=Mock(), restore=Mock())
        self.trial.geometry = geometry

        def reject(_waypoints, phase, _kind, _paths, **_kwargs):
            self.assertFalse(geometry.allow_planned_contacts)
            self.assertEqual(phase, "inspect")
            raise GeometryRejected("collision", pairs=[["payload", "tray"]])

        geometry.linear_route = Mock(side_effect=reject)
        with self.assertRaises(GeometryRejected):
            self.trial.move_to_observation_view([VIEWPOINT], self.reference, [])
        self.sensors.sync.assert_called_once_with(geometry, held_reference=self.reference)
        self.sensors.step.assert_not_called()
        self.assertTrue(geometry.allow_planned_contacts)

    def test_grip_loss_stops_before_the_next_motion_reference(self):
        geometry = SimpleNamespace(command_arm=np.zeros(6), command_grip=.02,
                                   allow_planned_contacts=True, fixture_ids={"unexpected_obstacle": 0},
                                   data=SimpleNamespace(mocap_pos=np.zeros((1, 3))),
                                   snapshot=Mock(), restore=Mock())
        self.trial.geometry = geometry
        motion = SimpleNamespace(joints=np.array([[.001] * 6, [.002] * 6]), interval_s=.001)
        geometry.linear_route = lambda _wp, phase, _kind, paths, **kw: paths.append((phase, 0., motion))
        self.sensors.step.side_effect = lambda *_: setattr(self.sensors, "held_pose_reference", None)
        frames = [(joints, np.zeros(6), 0.) for joints in motion.joints]
        with (patch(MODULE + ".references", return_value=frames),
              patch(MODULE + ".arm_limits", return_value=np.tile([-1., 1.], (6, 1))),
              patch(MODULE + ".arm_velocity_limits", return_value=np.full(6, 6.)),
              self.assertRaisesRegex(GeometryRejected, "grasp_lost_during_held_pose_recheck")):
            self.trial.move_to_observation_view([VIEWPOINT], self.reference, [])
        self.sensors.step.assert_called_once()


if __name__ == "__main__":
    unittest.main()
