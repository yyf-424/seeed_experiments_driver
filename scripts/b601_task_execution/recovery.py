"""Task recovery in the live container simulation, including physical return to the initial pose."""

from copy import deepcopy

from llm_harness.models import ModelError
from llm_harness.rework import FullReworkBudgetExhausted, LLM_FULL_REWORK_LIMIT, LLM_SEGMENT_REWORK_LIMIT
from llm_harness.task_progress.outcomes import requires_container, task_resolution
from llm_harness.task_progress.recovery import TaskRecovery
from llm_harness.task_progress.session import TaskObservation

from .action_trial import ActionTaskTrial
from .container_task_acceptance import covers_region_anchor


class PhysicalRecoveryTrial(ActionTaskTrial):
    advisory_entry = True
    reworks_per_action = LLM_SEGMENT_REWORK_LIMIT
    full_rework_limit = LLM_FULL_REWORK_LIMIT

    def __init__(self, goal, mode, options):
        super().__init__(goal, mode, options)
        self.recovery_history = []
        self.current_assessment = None
        self.current_assessment_attempted = False
        self.assess_before_initial = False
        self.restore_initial = getattr(options, "restore_initial", False)
        self.restoring = False
        self.initial_scene = None

    def choose_plan(self, scene):
        if self.initial_scene is None:
            observation = self.planning_observation()
            self.initial_observation = deepcopy(observation.evidence)
            self.initial_scene = deepcopy(observation.scene)
        return super().choose_plan(scene)

    def workflow_options(self, breakpoint):
        interrupted = bool(breakpoint and breakpoint.get("failure"))
        assess_current = interrupted or self.assess_before_initial
        options = {"advisory_entry": True, "assess_current": assess_current}
        self.current_assessment_attempted |= assess_current
        if interrupted:
            action_index = self.action_indices[self.index][breakpoint["phase"]]
            verified = self.verified_outcome_ids()
            options["action_group"] = {"action_index": action_index,
                                       "actions": [action for action in self.action_plan[action_index:]
                                                   if action["outcome"] not in verified]}
        return options

    def workflow_context(self):
        context = super().workflow_context()
        if self.recovery_history:
            receipt = self.recovery_history[-1]
            context["restoration_context"] = {"returning_payload": self.restoring,
                                              "initial_assessment": receipt.get("initial_assessment"),
                                              "previous_attempt": receipt.get("previous_attempt")}
        return context

    def install_workflow(self, plan, *, stage, keep):
        group = self.planning.start_action_group(plan, first=stage == 0 and not self.action_plan)
        super().install_workflow(plan, stage=stage, keep=keep)
        self.action_plan_revisions[-1]["action_group"] = group
        if "current_assessment" in plan:
            self.action_plan_revisions[-1]["current_assessment"] = plan["current_assessment"]

    def replan_workflow(self, phase, report):
        self.current_assessment = None
        self.current_assessment_attempted = False
        reached = self.check_next_outcome(phase)
        if reached:
            report["verified_task_outcome"] = reached
        if self.task_complete:
            report["task_resolution"] = {"decision": "complete", "source": "paired_task_outcomes"}
            return "complete", None
        return super().replan_workflow(phase, report)

    def remaining_breakpoint(self):
        return {"verified_outcome_ids": self.verified_outcome_ids(), "current_state": self.current_task_state()}

    def assess_remaining(self):
        self.assess_before_initial = True
        try:
            return self.plan_workflow(self.remaining_breakpoint())
        finally:
            self.assess_before_initial = False

    def finish_task(self, original_z):
        def run_plan(plan, new_group):
            if new_group:
                plan = {**plan, "new_action_group": True}
            self.install_workflow(plan, stage=0, keep=[])
            self.perform(deepcopy(plan["stages"]), original_z)

        recovery = TaskRecovery(
            accepted=self.observed_acceptance,
            prepare_current_assessment=self.prepare_current_assessment,
            plan_remaining=lambda assess: self.assess_remaining() if assess else
            self.plan_workflow(self.remaining_breakpoint()),
            assess_initial=self.assess_initial,
            restore_payload=lambda receipt: self.return_payload(original_z, receipt),
            run_plan=run_plan, restore_initial=self.restore_initial,
        )
        accepted = recovery.finish(self.planning)
        if not accepted and self.offline_mode:
            self.recovery_history.append({"decision": "unresolved", "reason": "initial_model_unavailable"})
        return accepted

    def prepare_current_assessment(self):
        if self.task_complete:
            self.completed_outcomes.pop()
            self.current_assessment_attempted = False
        return not self.current_assessment_attempted

    def assess_initial(self):
        observation = self.planning_observation()
        budget = self.harness.rework_budget
        history = {"current_assessment": self.current_assessment, "stop_reason": self.stop_reason,
                   "current_scene": observation.scene, "current_observation": observation.evidence,
                   "required_observations_missing": self.missing_observations,
                   "verified_outcomes": self.verified_outcome_ids(),
                   "rework_by_action": dict(budget.segment_counts),
                   "last_phase": self.events[-1]["phases"][-1] if self.events and self.events[-1]["phases"] else None}
        try:
            initial = self.planning.assess_initial(
                TaskObservation(self.initial_scene, self.initial_observation, {}, []), self.outcomes,
                container=self.goal["container"], history={**history, "earlier_reassessments": self.recovery_history},
            )
        except FullReworkBudgetExhausted as error:
            self.stop_reason = str(error)
            self.recovery_history.append({"decision": "stop", "reason": self.stop_reason,
                                          "full_reworks": budget.full_reworks})
            return None
        except ModelError as error:
            self.recovery_history.append({"initial_assessment_error": str(error), "previous_attempt": history,
                                          "full_rework_attempt": budget.full_reworks})
            return None
        receipt = {"previous_attempt": history, "initial_assessment": initial.get("initial_assessment"),
                   "decision": initial["decision"], "full_rework_attempt": budget.full_reworks}
        self.recovery_history.append(receipt)
        if initial["decision"] != "candidate":
            self.stop_reason = initial.get("reason") or self.stop_reason
        return receipt

    def return_payload(self, original_z, receipt):
        kind = self.sensors.kind
        original = self.initial_scene["objects"].get(kind)
        if original is None or not self.initial_observation["fused_sample_valid"]:
            receipt["return"] = "initial_pose_unavailable"
            return False
        target = {"xy": original["xyz_m"][:2]}
        if self.initial_scene["objects_geometry"][kind]["shape"] != "cylinder":
            target["yaw_deg"] = original["yaw_deg"]
        receipt["return_target"] = target
        outcomes, completed = self.outcomes, self.completed_outcomes
        self.outcomes = [{"id": 0, "kind": "placed", "object_id": kind, "target": target}]
        self.completed_outcomes = []
        self.restoring = True
        start = len(self.events)
        self.start_leg()
        accepted = False
        try:
            reached = self.check_next_outcome()
            if reached is None:
                self.observe()
                plan = self.plan_workflow({"current_state": self.current_task_state()})
                if plan and plan["decision"] == "execute":
                    self.install_workflow(plan, stage=0, keep=[])
                    self.perform(deepcopy(plan["stages"]), original_z)
            accepted = self.observed_acceptance() and self.at_initial_anchor(target)
            receipt["return"] = "verified" if accepted else "unverified"
            receipt["return_events"] = [start, len(self.events)]
            receipt["return_verification"] = {"accepted": accepted, "checkpoints": self.completed_outcomes.copy()}
            return accepted
        finally:
            self.restoring = False
            self.outcomes, self.completed_outcomes = outcomes, [] if accepted else completed
            if accepted:
                self.start_leg()
                self.check_next_outcome()

    def start_leg(self):
        self.set_steps([])
        self.action_plan = []
        self.action_acceptance = []
        if self.action_experience is not None:
            self.action_experience.clear()
        self.action_indices = []
        self.observed_actions = {}
        self.delegated = {}
        self.stop_reason = None
        self.dead_reason = None
        self.missing_observations = []
        self.vision_reason = None
        self.current_assessment = None
        self.current_assessment_attempted = False

    def restoring_task(self):
        return self.restoring

    def at_initial_anchor(self, target):
        evidence = self.evidence()
        if not evidence["fused_sample_valid"] or evidence.get("pose_confidence_reason"):
            return False
        sample = self.sensors.sample()
        return covers_region_anchor(self.sensors.kind, sample.object_xyz_m, sample.object_yaw_deg, target["xy"])

    def check_next_outcome(self, phase=None):
        if self.restoring and not self.at_initial_anchor(self.outcomes[0]["target"]):
            return None
        return super().check_next_outcome(phase)

    def execution_resolution(self, accepted):
        evidence = self.evidence()
        tray = evidence["current_rgbd_container"] or {}
        remaining = self.outcomes[len(self.completed_outcomes):]
        if (not accepted and requires_container(remaining, self.goal["container"]) and evidence["paired"]
                and evidence["joint_valid"] and tray.get("upright") is False and not self.sensors.plant.upright()):
            return task_resolution(accepted=False, blocked_reason="required_container_physically_tipped")
        return super().execution_resolution(accepted)
