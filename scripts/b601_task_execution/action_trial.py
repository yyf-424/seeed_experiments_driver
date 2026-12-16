"""Install validated plans, execute B601 stages and report physical task outcomes."""

from copy import deepcopy
from io import BytesIO
from math import dist
from shutil import copyfile
from uuid import NAMESPACE_URL, uuid5

from PIL import Image

from b601_execution_types import PlanRejected
from llm_memory.task_actions import TaskActionEvidence, TaskActionMemory
from llm_memory.task_runs import TaskRunRecorder
from llm_harness.cartesian_planning.trajectory import GeometryRejected
from llm_harness.chat_completions.codex_cli import CodexModel
from llm_harness.task_progress.outcomes import task_resolution
from llm_harness.task_progress.session import TaskObservation, TaskPlanningSession
from llm_harness.task_progress.workflow import NEAR_DISTANCE_M
from planner_distillation.task_student import TaskStudent

from .container_motion import ContainerMotion
from .observed_progress import ObservedProgress
from .outcomes import requested_outcomes
from .planning_image import with_planning_image


def session_property(name):
    return property(lambda trial: getattr(trial.planning, name),
                    lambda trial, value: setattr(trial.planning, name, value))


class ActionTaskTrial(ObservedProgress, ContainerMotion):
    hybrid_start = False
    advisory_entry = True
    offline_mode = session_property("offline_mode")
    allow_student_fallback = session_property("allow_fallback")
    stop_reason = session_property("stop_reason")
    dead_reason = session_property("dead_reason")
    missing_observations = session_property("missing_observations")
    vision_reason = session_property("vision_reason")
    current_assessment = session_property("current_assessment")
    rework_history = session_property("rework_history")
    student_retries = session_property("student_retries")

    def __init__(self, goal, mode, options):
        super().__init__(goal, mode, options)
        self.outcomes = requested_outcomes(goal)
        self.completed_outcomes = []
        self.scoring_snapshots = []
        self.action_snapshots = []
        self.phase_snapshots = []
        self.completion_evidence = None
        self.sensors.independent_captures = {}
        self.model = getattr(options, "model_factory", CodexModel)(options.model, self.directory)
        database = None
        if options.student_db is not None:
            database = self.directory / "student.sqlite3"
            copyfile(options.student_db, database)
        self.task_student = TaskStudent(options.action_student_weights, database, ranker=options.grasp_ranker,
                                        adapt=self.adapt_student_route,
                                        recovery_policy=getattr(options, "recovery_policy", None))
        memory_database = getattr(options, "task_memory_db", None)
        self.planning = TaskPlanningSession(self.model, student=self.task_student, offline=mode == "student_only",
                                            allow_fallback=getattr(options, "allow_student_fallback", True),
                                            action_memory=TaskActionMemory(memory_database) if memory_database else None)
        self.action_plan = []
        self.action_plan_source = None
        self.action_indices = []
        self.observed_actions = {}
        self.phase_window = None
        self.observed_drop = False
        self.independent_drop = False
        self.lift_dropped = False
        self.action_acceptance = []
        self.action_experience = (TaskActionEvidence() if memory_database
                                  and getattr(options, "write_experience", True) else None)
        self.action_plan_revisions = []
        self.plans = []
        self.recording = TaskRunRecorder(self.directory / "memory.sqlite3", goal["name"], goal)
        self.sensors.record_rgb = self.record_rgb
        self.recording_rgb = False

    def record_rgb(self, stamp_s, rgb, camera_frame):
        if not self.recording_rgb:
            return
        with BytesIO() as buffer:
            Image.fromarray(rgb).save(buffer, format="JPEG")
            self.recording.frame(round(stamp_s * 1e9), buffer.getvalue(), camera_frame)

    def record_receipt(self, receipt):
        self.recording.finish(receipt)
        if self.action_experience is None:
            return
        run_id = uuid5(NAMESPACE_URL, self.directory.resolve().as_uri()).hex
        self.planning.remember_failures(run_id, self.outcomes, receipt, container=self.goal["container"])
        completed = self.action_experience.completed_actions(receipt["execution"], receipt["action_results"])
        if completed is None:
            return
        verified_outcomes, action_results = completed
        observation = TaskObservation(receipt["planning_scene"], {}, {}, verified_outcomes)
        self.planning.remember_completed(run_id, observation, self.outcomes, container=self.goal["container"],
                                         action_results=action_results)

    @property
    def harness(self):
        return self.planning.harness

    @property
    def retries(self):
        return self.harness.rework_budget.used

    @property
    def student_info(self):
        return {"source": self.task_student.route_source} if self.task_student.route_source else {}

    def close(self):
        try:
            self.sensors.close()
        finally:
            try:
                self.task_student.close()
            finally:
                self.recording.close()

    def workflow_options(self, breakpoint):
        return {"advisory_entry": self.advisory_entry}

    def workflow_context(self):
        return {}

    def planning_observation(self, evidence=None, *, refreshed=False):
        evidence = self.evidence() if evidence is None else evidence
        observation = with_planning_image(evidence, self.sensors.delivered_rgb)
        return TaskObservation(self.current_scene(evidence), observation,
                               self.current_task_state() if refreshed else {}, self.verified_outcome_ids())

    def refresh_planning_observation(self, waypoints):
        self.observe(waypoints)
        self.check_next_outcome("observe")
        # Final-outcome verification may itself capture a newer frame.
        return self.planning_observation(refreshed=True)

    def plan_workflow(self, breakpoint=None, issue=None, *, force_student=False, hybrid=None):
        if hybrid is None:
            hybrid = self.hybrid_start and not force_student and not self.restoring_task()
        options = self.workflow_options if not force_student else lambda breakpoint: {"advisory_entry": self.advisory_entry}
        return self.planning.plan(self.outcomes, current=self.planning_observation, refresh=self.refresh_planning_observation,
            container=self.goal["container"], breakpoint=breakpoint, issue=issue, options=options,
            context=self.workflow_context(), model_calls=lambda: len(self.model.calls), force_student=force_student, hybrid=hybrid)

    def plan_student_workflow(self, breakpoint):
        return self.plan_workflow(breakpoint, force_student=True)

    def choose_plan(self, scene):
        self.check_next_outcome()
        if self.task_complete:
            return []
        breakpoint = {"verified_outcome_ids": self.verified_outcome_ids(),
                      "current_state": self.current_task_state()} if self.completed_outcomes else {}
        plan = self.plan_student_workflow(breakpoint) if self.offline_mode else self.plan_workflow(
            breakpoint or None, hybrid=self.hybrid_start)
        if plan and plan["decision"] == "complete":
            return []
        if plan:
            self.action_plan_source = plan.get("source", "llm")
            self.install_workflow(plan, stage=0, keep=[])
            return plan["stages"]
        if self.stop_reason is None:
            self.stop_reason = "task_plan_unavailable"
        return None

    def install_workflow(self, plan, *, stage, keep):
        offset = len(keep)
        self.observed_actions = {new: {**self.observed_actions[old], "index": new} for new, old in enumerate(keep)}
        self.action_plan = [self.action_plan[index] for index in keep] + plan["actions"]
        self.action_acceptance = [{**self.action_acceptance[old], "action_index": new}
                                  for new, old in enumerate(keep)] + [
            {**check, "action_index": offset + index} for index, check in enumerate(plan["action_acceptance"])]
        if self.action_experience is not None:
            self.action_experience.install(plan["action_acceptance"], plan.get("source"), keep,
                                           plan.get("motion_references"))
        self.steps[stage:] = plan["steps"]
        self.targets[stage:] = plan["targets"]
        self.action_indices[stage:] = [{phase: offset + index for phase, index in group.items()}
                                      for group in plan["motion_phase_to_action"]]
        previous = getattr(self, "recorded_stages", [])
        recorded = [{**target, **decision} for target, decision in zip(plan["targets"], plan["stages"], strict=True)]
        self.recorded_stages = previous[:stage] + recorded
        self.recording.plan(self.recorded_stages)
        # Execution replaces the remaining decisions in place after a repair.
        snapshot = deepcopy(plan["stages"])
        self.action_plan_revisions.append({"stage": stage, "action_offset": offset,
                                          "actions": plan["actions"], "action_acceptance": plan["action_acceptance"],
                                          "stages": snapshot, "source": plan.get("source", "llm")})
        if "llm_unavailable" in plan:
            self.action_plan_revisions[-1]["llm_unavailable"] = plan["llm_unavailable"]
        if "route_source" in plan:
            self.action_plan_revisions[-1]["route_source"] = plan["route_source"]
        if plan.get("source") != "student":
            self.plans.append({"route": {"stages": snapshot}, "compilation": {"deferred_to_each_phase": True}})

    def physical_state(self, name):
        conditions = super().physical_state(name)
        self.annotate_entry(name, conditions)
        if name == "carry" and conditions["paired"] and conditions["destination_known"]:
            tray = self.evidence()["current_rgbd_container"]
            current = self.sensors.sample().object_xyz_m[:2]
            target = self.destination_xy(tray)
            separation = dist(current, target)
            if self.advisory_entry:
                conditions["entry_reference"] = {"distance_m": separation, "reference_m": self.entry_reference(name)}
            else:
                conditions.update(conditions={"near_destination": separation <= NEAR_DISTANCE_M},
                                  distance_to_destination_m=separation, margins_m=[NEAR_DISTANCE_M - separation, 0., 0.],
                                  correction_geometry={"target_offset_xyz": [target[0] - current[0], target[1] - current[1], 0.]})
        if name != self.phase_window or not conditions["paired"]:
            return conditions
        if name == "approach" and not self.advisory_entry:
            self.observe_nearby()
            index = self.action_indices[self.index]["approach"]
            if self.action_plan[index]["action"] == "move_near":
                conditions["conditions"]["visible_nearby_verified"] = index in self.observed_actions
        if name in {"lift", "hold", "carry", "inspect"}:
            self.observed_drop |= not conditions["held"]
            captured = self.sensors.independent_captures.get(self.evidence()["rgbd_capture_s"])
            self.independent_drop |= captured is not None and not captured[1]
            conditions["conditions"]["grasp_retained_during_motion"] = not self.observed_drop
        return conditions

    def entry_reference(self, phase):
        index = self.action_indices[self.index][phase]
        return self.action_acceptance[index].get("entry_reference_m", NEAR_DISTANCE_M)

    def destination_xy(self, tray):
        stage = self.targets[self.index]
        if stage["task_condition"]["region"] == "target_container":
            return tray["xy"]
        return stage["target"]["xy"]

    def observe_nearby(self):
        index = self.action_indices[self.index]["approach"]
        if self.action_plan[index]["action"] != "move_near":
            return
        evidence = self.evidence()
        if not evidence["fused_sample_valid"]:
            return
        existing = self.observed_actions.get(index, {})
        if existing.get("verdict") == "complete":
            return
        center = self.sensors.gripper_center(evidence["rgbd_joint_state"]["position"])
        separation = dist(center, evidence["current_rgbd_object"]["xyz_m"])
        captured = self.sensors.independent_captures.get(evidence["rgbd_capture_s"])
        if self.advisory_entry:
            self.entry_observation = {"distance_m": separation, "reference_m": self.entry_reference("approach"),
                                      "rgbd_capture_s": evidence["rgbd_capture_s"]}
        elif separation <= NEAR_DISTANCE_M:
            actual = captured[0] if captured else None
            self.record_action(index, {"visible": True, "distance_m": separation,
                                       "rgbd_capture_s": evidence["rgbd_capture_s"]},
                               {"within_range": actual is not None and actual <= NEAR_DISTANCE_M, "distance_m": actual})

    def compile_phase(self, step, phase, initial_height):
        self.prepare_entry(phase)
        try:
            return super().compile_phase(step, phase, initial_height)
        except (GeometryRejected, PlanRejected):
            if (phase["phase"] == "retreat" and not self.goal.get("completion_phase")
                    and super().physical_state("release")["released"]):
                return []
            raise

    def execute(self, step, phase, segments, initial_height, placement):
        name = phase["phase"]
        self.phase_window = "release" if name == "retreat" else name
        self.observed_drop = False
        self.independent_drop = False
        self.entry_observation = None
        index = self.action_indices[self.index][name]
        corrections = self._alignment_start if name == "close" else len(self.visual_actions)
        try:
            if name in {"approach", "lift", "hold", "carry", "inspect"}:
                self.physical_state(name)
            if name == "retreat" and self.goal.get("completion_phase") != "retreat":
                # Withdrawal belongs to place. Check the placed object after this motion.
                phase_goal = "payload_released_and_supported"
                requirements = [{**rule, "type": phase_goal} for rule in phase["requirements"]]
                verification = {**phase, "phase": "release", "fixture_phase": "retreat",
                                "phase_goal": phase_goal, "requirements": requirements}
                report = super().execute(step, verification, segments, initial_height, placement)
                report = {**report, "phase": name}
                self.report_action_phase(index, phase, report, corrections)
                return report
            report = super().execute(step, phase, segments, initial_height, placement)
            if name == "lift":
                self.lift_dropped = self.independent_drop
            if name == "approach" and self.action_plan[index]["action"] == "move_near":
                if self.advisory_entry:
                    self.observe_nearby()
                    report["entry_reference"] = self.entry_observation
                    if report["verdict"] == "complete":
                        self.record_action(index, self.entry_observation,
                                           {"phase": "approach", "before": self._entry_stamp})
                elif index not in self.observed_actions and report["verdict"] == "complete":
                    report.update(verdict="unverified", execution_error={"reason": "visible_nearby_object_unverified"})
            self.report_action_phase(index, phase, report, corrections)
            return report
        finally:
            self.phase_window = None

    def report_action_phase(self, index, phase, report, corrections):
        if self.action_experience is not None:
            self.action_experience.observe(index, phase, report, corrected=len(self.visual_actions) != corrections,
                                           recovering=self.restoring_task(), latest_rgb=self.recording.latest_rgb)

    def restoring_task(self):
        return False

    def recover(self, decisions, phases, phase_index, report, initial_height):
        return self.replan_workflow(phases[phase_index]["phase"], report)

    @property
    def task_complete(self):
        return len(self.completed_outcomes) == len(self.outcomes)

    def verified_outcome_ids(self):
        return [receipt["outcome"] for receipt in self.completed_outcomes]

    def replan_workflow(self, phase, report):
        action_index = self.action_indices[self.index][phase]
        keep = [index for index, receipt in sorted(self.observed_actions.items())
                if index < action_index and receipt["verdict"] == "complete"]
        if phase == "retreat" and self.observed_actions.get(action_index, {}).get("verdict") == "complete":
            physical = self.physical_state("release")
            if (physical["paired"] and physical["released"] and physical["supported"]
                    and all(physical["conditions"].values())):
                keep.append(action_index)
        evidence = self.evidence()
        first_view = len(self.observation_attempts)
        if (not evidence["fused_sample_valid"]
                or evidence.get("held_pose_reference") and evidence.get("pose_confidence_reason")):
            self.observe()
            reached = self.check_next_outcome("observe")
            if reached:
                report["verified_task_outcome"] = reached
            if self.task_complete:
                report["task_resolution"] = {"decision": "complete", "source": "paired_task_outcomes"}
                return "complete", None
        reason = "physical_goal_unmet"
        if report["verdict"] == "complete":
            reason = "outcome_already_achieved" if report.get("verified_task_outcome") else "task_outcome_unverified"
        cause = report["execution_error"] or {"reason": reason, "checks": report["checks"]}
        breakpoint = {"phase": phase, "object_id": self.targets[self.index]["object_id"],
                      "current_state": self.current_task_state(),
                      "verified_outcome_ids": self.verified_outcome_ids(), "failure": cause,
                      "failed_phase_path": {key: report.get(key, []) for key in ("waypoints", "joint_waypoints")}}
        if phase == "carry":
            views = report["task_judgment"].get("carry_views", [])
            breakpoint["carry_history"] = dict(
                observations=[*views, *(self.view_receipt(a) for a in self.observation_attempts[first_view:])],
                load_at_handoff=bool(self.sensors.grip_load_present()),
                joint_stamp_s=self.evidence()["joint_stamp_s"])
        acceptance = self.action_acceptance[action_index]
        failed_option = acceptance.get("memory_option_id") or acceptance.get("memory_replaces")
        if report["verdict"] != "complete" and failed_option is not None:
            breakpoint["failed_action_memory"] = {"option_id": failed_option}
        old_failure = self.delegated.get((self.index, phase))
        if old_failure:
            breakpoint["joint_space_recovery"] = self.joint_context()
        plan = self.plan_student_workflow(breakpoint) if self.offline_mode else self.plan_workflow(breakpoint, cause)
        if plan and plan["decision"] == "complete":
            report["task_resolution"] = {"decision": "complete", "source": "verified_outcomes"}
            return "complete", None
        if plan:
            report["task_resolution"] = {"decision": "replan", "source": plan.get("source", "harness"),
                                         "breakpoint": breakpoint, "action_plan": plan["actions"]}
            self.install_workflow(plan, stage=self.index, keep=keep)
            self.delegated = {}
            if old_failure:
                for offset, stage in enumerate(plan["stages"], self.index):
                    for item in stage["candidates"][0]["phases"]:
                        if item["phase"] == phase and item["joint_waypoints"]:
                            self.delegated[(offset, phase)] = old_failure
            return "replan", (self.index, plan["stages"], 0)
        self.observed_actions[action_index] = {"index": action_index, "verdict": "unverified", "evidence": cause}
        report["task_resolution"] = {"decision": "stop", "source": "harness"}
        return "stop", None

    def execution_resolution(self, accepted):
        container_tipped = bool(self.dead_reason and not self.sensors.plant.upright())
        return task_resolution(accepted=accepted, blocked_reason=self.dead_reason if container_tipped else None,
                               missing_evidence=self.missing_observations, unfinished_reason=self.stop_reason)
