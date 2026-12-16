"""Replay boundary contracts without loading a plant or ROS controller."""
from types import SimpleNamespace
from unittest import TestCase

from b601_task_execution.observed_progress import ObservedProgress


class Trial(ObservedProgress):
    @property
    def task_complete(self):
        return len(self.completed_outcomes) == len(self.outcomes)

    def __init__(self, truth, readings):
        self.goal = {"container": None}
        self.outcomes = [{"id": 0, "kind": "held", "object_id": "block", "target": {}}]
        self.phase_snapshots, self.scoring_snapshots, self.completed_outcomes = [], [], []
        self.completion_evidence = None
        self.action_plan = []
        self.readings = iter(readings)
        self.value = next(self.readings)
        self.sensors = SimpleNamespace(time=0., next_observation=self.advance,
            scoring_snapshot=lambda _: {"held": truth, "released": False, "supported": False})

    def sensor_outcome(self, outcome):
        return self.value[1]

    def evidence(self):
        return {"rgbd_capture_s": self.value[0]}

    def advance(self, stamp):
        self.value = next(self.readings)


class ProgressTest(TestCase):
    def test_only_posthoc_score_changes(self):
        receipts = []
        for truth in (True, False):
            trial = Trial(truth, [(1., True), (1.2, True)])
            receipts.append(trial.check_next_outcome("lift"))
            self.assertTrue(trial.observed_acceptance())
            self.assertEqual(trial.independent_acceptance()["accepted"], truth)
        self.assertEqual(*receipts)

    def test_uncertain_and_stale_evidence(self):
        for readings in [[(1., None)], [(1., False)], [(1., True), (1., True)],
                         [(1., True), (1.2, False)], [(1., True), (1.2, None)]]:
            trial = Trial(True, readings)
            self.assertIsNone(trial.check_next_outcome())
            self.assertFalse(trial.observed_acceptance())

    def test_resisted_release_does_not_certify_placement(self):
        for retreat, supported, paired, held, correct in (
                (True, True, True, False, True), (False, True, True, False, False),
                (True, False, True, False, False), (True, True, False, False, False),
                (True, True, True, True, False)):
            trial = Trial(False, [(1., False)])
            trial.outcomes[0].update(kind="placed", target={"xy": [0., 0.]})
            phases = [{"phase": "release"}] + ([{"phase": "retreat"}] if retreat else [])
            physical = dict(paired=paired, held=held, supported=supported,
                            conditions=dict(in_destination_region=True, supported_at_destination=supported))
            report = dict(verdict="failed", execution_error=dict(reason="opening_resisted"),
                          checks=[dict(physical_evidence=physical)])
            decision = trial.after_phase(phases, 0, report)
            self.assertEqual(decision, ("advance", None) if correct else None)
            self.assertFalse(trial.completed_outcomes)
            self.assertFalse(report["outcome_audit"]["advanced"])

    def test_hold_and_retreat(self):
        trial = Trial(True, [(1., True), (1.2, True)])
        trial.outcomes[0]["completion_phase"] = "hold"
        self.assertIsNone(trial.check_next_outcome("lift"))
        self.assertFalse(trial.observed_completion("hold", {"verdict": "unverified", "checks": []})["verified"])
        physical = {"paired": True, "conditions": {"retained_during_hold": True, "gripper_clear": True}}
        report = {"verdict": "complete", "checks": [{"physical_evidence": physical}]}
        trial.completion_evidence = trial.observed_completion("hold", report)
        self.assertIsNotNone(trial.check_next_outcome("hold"))
        trial.evidence = lambda: {"current_rgbd_container": {"floor_m": .01, "wall_height_m": .04},
                                  "rgbd_joint_state": {"position": [.046]}}
        trial.sensors.lowest_finger = lambda q: q[0]
        self.assertFalse(trial.observed_completion("retreat", report)["verified"])
        trial.sensors.lowest_finger = lambda q: .06
        self.assertTrue(trial.observed_completion("retreat", report)["verified"])


class EntryTest(TestCase):
    def test_lower_rechecks_its_own_measurement_without_carry_index(self):
        from unittest.mock import Mock
        trial = ObservedProgress()
        trial.advisory_entry = True
        trial.refresh_before_judgment = Mock()
        trial.physical_state = Mock(side_effect=[{}, {"clear_to_lower": True}])
        trial.prepare_entry({"phase": "lower"})
        trial.refresh_before_judgment.assert_called_once()
        self.assertEqual([c.args for c in trial.physical_state.call_args_list], [("lower",), ("lower",)])

    def test_precision_review_belongs_to_close(self):
        from unittest.mock import Mock
        from llm_harness.cartesian_planning.trajectory import GeometryRejected
        trial = ObservedProgress()
        trial.advisory_entry = True
        trial.visual_actions = []
        trial.evidence = Mock(return_value={"rgbd_capture_s": 1.})
        trial.approach_distance = Mock(side_effect=[.4, .12])
        trial.entry_reference = Mock(return_value=.05)
        trial.observe_nearby = Mock()
        trial.prepare_entry({"phase": "approach"})
        def sample(name):
            data = dict(paired=True, conditions=dict(within_jaw_capture=False))
            trial.annotate_entry(name, data)
            return data
        self.assertTrue(sample("approach")["conditions"]["coarse_approach_reached"])
        trial.physical_state = sample
        trial.judge = Mock()
        trial.judge.judge.return_value = dict(decision="harness", phase_completed=False)
        with self.assertRaises(GeometryRejected):
            trial.prepare_entry({"phase": "close"})
        self.assertEqual(trial.judge.judge.call_args.args[1]["review"], "alignment")
        self.assertFalse(trial._aligning)


    def test_entry_score_checks_independent_motion_only_after_execution(self):
        trial = ObservedProgress()
        trial.sensors = SimpleNamespace(independent_captures={1.: (.4, False), 2.: (.12, False)})
        snapshot = {"phase": "approach", "before": 1.}
        evidence = {"rgbd_capture_s": 2., "reference_m": .05}
        self.assertTrue(trial.action_conditions(snapshot, evidence)["coarse_approach_reached"])
        trial.sensors.independent_captures[2.] = (.45, False)
        self.assertFalse(trial.action_conditions(snapshot, evidence)["coarse_approach_reached"])
