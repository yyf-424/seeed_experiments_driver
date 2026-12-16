"""Regression tests for the task executor's bounded Judge correction loop."""

from dataclasses import dataclass
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

from b601_execution_types import PlanRejected
from b601_task_execution.container_motion import ContainerMotion, LOCAL_CORRECTION_SPEED_M_S, OBSERVATION_REFRESH_S
from judge.task_progress.local_correction import LOCAL_CORRECTION_LIMIT_S


@dataclass
class Sample:
    time_s: float


def verdict(decision, error_m=None):
    return {"decision": decision, "phase_completed": decision == "advance", "needs_harness": decision == "harness",
            "adjustment": {"direction_xyz": [1., 0., 0.], "distance_error_m": error_m} if decision == "adjust" else None}


class LocalCorrectionTest(unittest.TestCase):
    def setUp(self):
        self.trial = ContainerMotion.__new__(ContainerMotion)
        self.trial.index = 0
        self.trial.delegated = {}
        self.trial.joint_anchors = []
        simulation = SimpleNamespace(model=SimpleNamespace(opt=SimpleNamespace(timestep=.001)))
        self.trial.geometry = simulation
        self.trial.sensors = SimpleNamespace(time=20., plant=simulation, begin_phase=Mock(),
                                             sample=lambda: Sample(self.trial.sensors.time),
                                             scene=lambda: {"arm_joints_rad": [], "tcp_xyz_m": [], "tcp_xyzw": []})
        self.trial.evidence = lambda: {"rgbd_capture_s": self.trial.sensors.time}
        self.trial.physical_state = lambda phase: {"paired": True}
        self.trial.refresh_before_judgment = Mock()
        self.trial.record_checkpoint = Mock()
        self.trial.correct_direction = Mock(side_effect=self.move)
        self.trial.judge = SimpleNamespace(judge=Mock(side_effect=self.keep_adjusting))
        self.phase = {"phase": "approach", "phase_goal": "ready_to_close", "joint_waypoints": []}

    def move(self, name, decision, duration):
        self.trial.sensors.time += duration + OBSERVATION_REFRESH_S
        return True

    @staticmethod
    def keep_adjusting(name, physical, *, correction_attempted=False):
        return verdict("adjust" if physical["paired"] and not correction_attempted else "harness")

    def execute(self):
        return self.trial.execute(None, self.phase, [], None, None)

    def test_stops_as_soon_as_judge_accepts_phase(self):
        self.trial.judge.judge.side_effect = list(map(verdict, ["adjust", "adjust", "advance"]))
        report = self.execute()
        self.assertEqual(report["verdict"], "complete")
        self.assertEqual(self.trial.correct_direction.call_count, 2)
        self.assertEqual(report["task_judgment"]["local_correction"]["stop_reason"], "advance")
        self.trial.record_checkpoint.assert_called_once_with("approach")

    def test_time_budget_clips_last_move_and_hands_off(self):
        report = self.execute()
        correction = report["task_judgment"]["local_correction"]
        self.assertEqual(report["task_judgment"]["decision"], "harness")
        self.assertEqual(correction["stop_reason"], "time_budget")
        self.assertAlmostEqual(correction["elapsed_s"], LOCAL_CORRECTION_LIMIT_S)
        self.assertEqual(correction["attempts"], self.trial.correct_direction.call_count)
        self.assertAlmostEqual(self.trial.correct_direction.call_args.args[2], .16)

    def test_uses_half_of_current_distance_and_updates_after_observation(self):
        self.trial.judge.judge.side_effect = [verdict("adjust", .036), verdict("adjust", .006), verdict("advance")]
        self.assertEqual(self.execute()["verdict"], "complete")
        steps_m = [call.args[2] * LOCAL_CORRECTION_SPEED_M_S for call in self.trial.correct_direction.call_args_list]
        self.assertEqual(len(steps_m), 2)
        self.assertAlmostEqual(steps_m[0], .018, delta=.00003)
        self.assertAlmostEqual(steps_m[1], .003, delta=.00003)

    def test_small_residual_still_requests_at_least_one_millimeter(self):
        self.trial.judge.judge.side_effect = [verdict("adjust", .0003), verdict("advance")]
        self.execute()
        step_m = self.trial.correct_direction.call_args.args[2] * LOCAL_CORRECTION_SPEED_M_S
        self.assertGreaterEqual(step_m, .001)
        self.assertLess(step_m, .001 + .001 * LOCAL_CORRECTION_SPEED_M_S)

    def test_remaining_budget_below_one_millimeter_hands_off(self):
        self.trial.judge.judge.side_effect = [verdict("adjust", 2 * 4.125 * LOCAL_CORRECTION_SPEED_M_S),
                                             verdict("adjust", .003), verdict("harness")]
        report = self.execute()
        correction = report["task_judgment"]["local_correction"]
        self.assertEqual(correction["stop_reason"], "time_budget")
        self.trial.correct_direction.assert_called_once()
        self.assertLess(correction["elapsed_s"], LOCAL_CORRECTION_LIMIT_S)

    def test_missing_fresh_frame_prevents_another_move(self):
        self.trial.correct_direction.side_effect = lambda *args: False
        report = self.execute()
        self.assertEqual(report["verdict"], "unverified")
        self.assertEqual(report["task_judgment"]["decision"], "harness")
        self.assertEqual(report["task_judgment"]["local_correction"]["stop_reason"], "fresh_observation_missing")
        self.trial.correct_direction.assert_called_once()

    def test_rejected_motion_hands_off_without_retrying_locally(self):
        self.trial.correct_direction.side_effect = PlanRejected("missing measured grasp")
        report = self.execute()
        self.assertEqual(report["task_judgment"]["decision"], "harness")
        self.assertEqual(report["task_judgment"]["local_correction"]["stop_reason"], "motion_rejected")
        self.trial.correct_direction.assert_called_once()

    def test_joint_delegation_keeps_its_existing_handoff(self):
        self.phase["joint_waypoints"] = [{"positions_rad": [0.] * 6, "duration_s": .4}]
        report = self.execute()
        self.assertEqual(report["task_judgment"]["decision"], "harness")
        self.trial.correct_direction.assert_not_called()

    def test_rechecks_joint_delegated_phase_before_passing(self):
        self.phase["joint_waypoints"] = [{"positions_rad": [0.] * 6, "duration_s": .4}]
        low = {**verdict("observe"), "pose_confidence_reason": "robot_pixels_shift_object_pose"}
        self.trial.judge.judge.side_effect = [low, verdict("advance")]
        self.trial.physical_state = Mock(side_effect=[{"paired": True, "capture_s": 19.8}, {"paired": True}])
        self.trial.evidence = lambda: {"rgbd_capture_s": self.trial.sensors.time}

        def settle(duration):
            self.trial.sensors.time += duration

        self.trial.sensors.settle = Mock(side_effect=settle)
        report = self.execute()
        audit = report["task_judgment"]["local_correction"]
        self.assertEqual(report["verdict"], "complete")
        self.assertAlmostEqual(audit["elapsed_s"], 0.)
        self.assertAlmostEqual(audit["pose_recheck_s"], OBSERVATION_REFRESH_S)
        self.assertTrue(audit["pose_rechecks"][0]["accepted"])
        self.trial.correct_direction.assert_not_called()

    def test_joint_context_preserves_the_delegated_phase_without_fresh_geometry(self):
        failure = {"reason": "no_ik", "waypoint_index": 1}
        self.trial.delegated[(2, "carry")] = failure
        self.trial.sync_geometry = Mock(side_effect=PlanRejected("missing paired observation"))
        self.assertEqual(self.trial.joint_context(), {
            "delegated_phases": [{"step_index": 2, "phase": "carry", "local_failure": failure}],
        })


if __name__ == "__main__":
    unittest.main()
