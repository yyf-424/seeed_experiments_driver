from types import SimpleNamespace
from unittest import TestCase

from b601_task_execution.action_trial import ActionTaskTrial
from b601_task_execution.outcomes import requested_outcomes


class CompletionTests(TestCase):
    def trial(self, phase):
        obj = ActionTaskTrial.__new__(ActionTaskTrial)
        obj.goal = {"completion_phase": phase, "grasp_only": phase == "hold", "container": None,
                    "relocations": [{"object_id": "block", "destination": [.3, .1]}]}
        obj.outcomes = requested_outcomes(obj.goal)
        obj.completed_outcomes = []
        obj.scoring_snapshots = []
        obj.completion_evidence = None
        obj.sensors = SimpleNamespace(time=1., scoring_snapshot=lambda _: {}, next_observation=lambda _: None)
        obj.observation_result = lambda _: {"capture_s": next(stamps), "predicate": True}
        stamps = iter([1., 1.2])
        return obj

    def test_special_outcomes_wait_for_observed_execution(self):
        for phase, early in [("hold", "close"), ("retreat", "release")]:
            trial = self.trial(phase)
            self.assertIsNone(trial.check_next_outcome(early))
            self.assertIsNone(trial.check_next_outcome(phase))
            trial.completion_evidence = {"phase": phase, "verified": True}
            self.assertIsNotNone(trial.check_next_outcome(phase))

    def test_ordinary_goal_is_unchanged(self):
        self.assertNotIn("completion_phase", self.trial(None).outcomes[-1])

    def test_replan_does_not_rewrite_installed_history(self):
        trial = self.trial(None)
        trial.observed_actions = {}
        trial.action_experience = None
        trial.steps, trial.targets, trial.action_indices = [], [], []
        trial.action_plan_revisions, trial.plans = [], []
        trial.recording = SimpleNamespace(plan=lambda stages: None)
        stages = [{"action": "grasp", "candidates": [{"phases": [{"phase": "close"}]}]}]
        plan = {"actions": [], "action_acceptance": [], "steps": [], "targets": [{}],
                "motion_phase_to_action": [], "stages": stages, "source": "llm"}
        trial.install_workflow(plan, stage=0, keep=[])
        stages[0]["candidates"][0]["phases"].clear()
        stages[:] = [{"action": "place"}]
        for history in (trial.action_plan_revisions[0], trial.plans[0]["route"]):
            self.assertEqual(history["stages"][0]["action"], "grasp")
            self.assertEqual(history["stages"][0]["candidates"][0]["phases"], [{"phase": "close"}])
