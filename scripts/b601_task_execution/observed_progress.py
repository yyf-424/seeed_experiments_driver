"""Shared task progression for current and historical container trials."""

from math import dist

from judge.task_progress import observed_outcome
from llm_harness.cartesian_planning.trajectory import GeometryRejected
from llm_harness.task_progress.outcomes import outcome_stage
from llm_harness.task_progress.workflow import NEAR_DISTANCE_M, outcome_reached

from .container_task_acceptance import facing_goal, in_region, score_snapshot, supported_at_destination


def confirms(first, second=None, *, final):
    """A missing or uncertain observation cannot establish a requested outcome."""
    if first["predicate"] is not True:
        return False
    if not final:
        return True
    return bool(second and second["predicate"] is True and second["capture_s"] is not None
                and first["capture_s"] is not None and second["capture_s"] > first["capture_s"])


class ObservedProgress:
    def current_task_state(self):
        evidence = self.evidence()
        if not evidence["fused_sample_valid"]:
            return {}
        sample = self.sensors.sample()
        held = bool(sample.bilateral_contact)
        stable = held and not sample.supported
        near = not held and max(self.jaw_measurement(close=True)[0]) <= 0.
        remaining = self.outcomes[len(self.completed_outcomes):]
        arrived = bool(held and remaining and remaining[0]["kind"] == "placed"
                       and in_region(self.sensors.kind, sample.object_xyz_m, sample.object_yaw_deg,
                                     outcome_stage(remaining[0], self.goal["container"]),
                                     evidence["current_rgbd_container"]))
        return {"near": near, "held": held, "stable": stable, "arrived": arrived}

    def approach_distance(self):
        data = self.evidence()
        if not data["fused_sample_valid"]:
            return None
        center = self.sensors.gripper_center(data["rgbd_joint_state"]["position"])
        return dist(center, data["current_rgbd_object"]["xyz_m"])

    def annotate_entry(self, name, observation):
        if name != "approach" or not observation["paired"]:
            return
        if getattr(self, "_aligning", False):
            observation["review"] = "alignment"
        elif self.advisory_entry:
            distance = self.approach_distance()
            start = getattr(self, "_entry_distance", None)
            observation["conditions"]["coarse_approach_reached"] = bool(
                observation["conditions"].get("within_jaw_capture")
                or distance is not None and start is not None and distance < start)

    def prepare_entry(self, phase):
        """Review close and lower at dispatch, including on a resumed route."""
        name = phase["phase"]
        if name == "approach":
            self._entry_stamp = self.evidence().get("rgbd_capture_s")
            self._entry_distance = self.approach_distance()
            self.observe_nearby()
        if name == "lower" and self.advisory_entry:
            physical = self.physical_state("lower")
            if not physical.get("clear_to_lower"):
                self.refresh_before_judgment()
                physical = self.physical_state("lower")
            if not physical.get("clear_to_lower"):
                raise GeometryRejected("lowering_clearance_unconfirmed", phase=name, observation=physical)
        if name != "close":
            return
        self._aligning = True
        self._alignment_start = len(self.visual_actions)
        try:
            physical = self.physical_state("approach")
            decision = self.judge.judge("approach", physical)
            if decision["decision"] in {"adjust", "observe"}:
                if hasattr(self, "apply_local_corrections"):
                    physical, decision = self.apply_local_corrections(
                        {"phase": "approach"}, physical, decision)
                elif decision["decision"] == "adjust":
                    self.correct_direction("approach", decision)
                    physical = self.physical_state("approach")
                    decision = self.judge.judge("approach", physical)
            if not decision["phase_completed"]:
                raise GeometryRejected("capture_geometry_unconfirmed", phase=name, observation=physical)
        finally:
            self._aligning = False

    def record_action(self, index, evidence, measurements):
        self.observed_actions[index] = {"index": index, "verdict": "complete", "evidence": evidence,
                                        "measurement_index": len(self.action_snapshots)}
        self.action_snapshots.append(measurements)

    def record_checkpoint(self, phase):
        if phase not in {"close", "hold", "carry", "inspect", "release"}:
            return
        index = self.action_indices[self.index][phase]
        physical = self.physical_state(phase)
        if phase in {"hold", "carry", "inspect"}:
            physical["conditions"]["grasp_retained_during_motion"] = not self.observed_drop
        self.record_action(index, physical, {"phase": phase, "stage": self.targets[self.index],
            "snapshot": self.sensors.scoring_snapshot(None),
            "retained": not (self.independent_drop or phase == "hold" and self.lift_dropped)})

    def action_conditions(self, measurements, evidence):
        phase = measurements.get("phase")
        if phase == "approach":
            captures = self.sensors.independent_captures
            before = captures.get(measurements["before"])
            after = captures.get(evidence["rgbd_capture_s"]) if evidence else None
            return {"coarse_approach_reached": bool(after and (after[0] <= evidence["reference_m"]
                                                    or before and after[0] < before[0]))}
        if not phase:
            return measurements
        stage, snapshot = measurements["stage"], measurements["snapshot"]
        if phase == "close":
            return {"bilateral_grasp": snapshot["held"]}
        if phase == "carry":
            destination = (snapshot["tray"] if stage["task_condition"]["region"] == "target_container"
                           else stage["target"])
            separation = dist(snapshot["position"][:2], destination["xy"])
            truth = {"held": snapshot["held"], "distance_to_destination_m": separation}
            if self.advisory_entry:
                truth["in_destination_region"] = in_region(stage["object_id"], snapshot["position"],
                    snapshot["yaw"], stage, snapshot["tray"])
            else:
                truth["near_destination"] = separation <= NEAR_DISTANCE_M
        else:
            truth = score_snapshot(snapshot, stage)["conditions"]
        if phase in {"hold", "carry", "inspect"}:
            truth["retained_during_motion"] = measurements["retained"]
        return truth

    def action_report(self):
        results = []
        for index, action in enumerate(self.action_plan):
            row = {**action, **self.observed_actions.get(index, {"index": index, "verdict": "pending"})}
            if "measurement_index" in row:
                measurements = self.action_snapshots[row.pop("measurement_index")]
                conditions = self.action_conditions(measurements, row["evidence"])
                accepted = all(value for value in conditions.values() if isinstance(value, bool))
                row["independent"] = {"accepted": accepted, "conditions": conditions}
            results.append(row)
        return results

    def observation_result(self, outcome):
        return {"capture_s": self.evidence()["rgbd_capture_s"], "predicate": self.sensor_outcome(outcome)}

    def observed_acceptance(self):
        return self.task_complete and self.sensor_outcome(self.outcomes[-1]) is True

    def check_next_outcome(self, phase=None):
        if self.task_complete:
            return None
        outcome = self.outcomes[len(self.completed_outcomes)]
        required = outcome.get("completion_phase")
        special = self.completion_evidence
        if required and (phase != required or not special or not special["verified"] or special["phase"] != required):
            return None
        before = self.observation_result(outcome)
        if not confirms(before, final=False):
            return None
        # Snapshots are opaque to planning. Only independent_acceptance scores them.
        prior = self.sensors.scoring_snapshot(required)
        final = len(self.completed_outcomes) + 1 == len(self.outcomes)
        after = before
        if final:
            self.sensors.next_observation(before["capture_s"])
            after = self.observation_result(outcome)
            if not confirms(before, after, final=True):
                return None
        receipt = {"outcome": outcome["id"], "kind": outcome["kind"], "phase": phase,
                   "prior_observation": before, "observed": after, "time_s": self.sensors.time,
                   "checkpoint_index": len(self.scoring_snapshots)}
        if required:
            receipt["completion_evidence"] = dict(special)
        self.scoring_snapshots.append((prior, self.sensors.scoring_snapshot(None) if final else prior))
        self.completed_outcomes.append(receipt)
        return receipt

    def observed_completion(self, phase, report):
        if not report["checks"] or report["verdict"] != "complete":
            return {"phase": phase, "verified": False}
        physical = report["checks"][0]["physical_evidence"]
        complete = physical["paired"]
        if phase == "hold":
            retained = bool(physical["conditions"].get("retained_during_hold"))
            return {"phase": phase, "retained": retained, "verified": complete and retained}
        evidence = self.evidence()
        tray = evidence.get("current_rgbd_container")
        joint = evidence.get("rgbd_joint_state")
        if not complete or not tray or not joint or not physical["conditions"].get("gripper_clear"):
            return {"phase": phase, "verified": False}
        rim = tray["floor_m"] + tray["wall_height_m"]
        lowest = self.sensors.lowest_finger(joint["position"])
        return {"phase": phase, "lowest_finger_m": lowest, "rim_m": rim, "verified": lowest >= rim}

    def independent_acceptance(self):
        """Evaluate archived measurements once, after planning and recovery have ended."""
        for audit, stage, snapshot, required in self.phase_snapshots:
            verified = score_snapshot(snapshot, stage)["accepted"]
            if required:
                verified &= snapshot["completion_evidence"]["verified"] and audit["phase_verdict"] == "complete"
            audit["verified"] = verified

        checkpoints = []
        passed = self.task_complete
        for outcome, receipt in zip(self.outcomes, self.completed_outcomes):
            stage = outcome_stage(outcome, self.goal["container"])
            first, last = self.scoring_snapshots[receipt["checkpoint_index"]]
            before, after = score_snapshot(first, stage), score_snapshot(last, stage)
            checkpoint = {**receipt, "prior_observation": before["conditions"], "observed": after}
            if outcome.get("completion_phase"):
                checkpoint["completion_evidence"] = first["completion_evidence"]
                passed &= first["completion_evidence"]["verified"]
            passed &= before["accepted"] and after["accepted"]
            checkpoints.append(checkpoint)
        stage = outcome_stage(self.outcomes[-1], self.goal["container"])
        current = score_snapshot(self.sensors.scoring_snapshot(None), stage)
        return {"accepted": passed and current["accepted"], "final_conditions": current["conditions"],
                "prior_observation": checkpoints[-1]["prior_observation"] if checkpoints else current["conditions"],
                "checkpoints": checkpoints, "actions": self.action_report()}

    def sensor_outcome(self, outcome):
        """Score the requested result from observations, not from the active phase or plant."""
        evidence = self.evidence()
        if not evidence["fused_sample_valid"] or evidence.get("pose_confidence_reason"):
            return None
        sample = self.sensors.sample()
        geometry = getattr(self.sensors, "object_geometry", None)
        kind, center, yaw = self.sensors.kind, sample.object_xyz_m, sample.object_yaw_deg
        tray = evidence["current_rgbd_container"]
        target = outcome_stage(outcome, self.goal["container"])
        checks = {}
        if outcome["kind"] == "held":
            checks["clear_of_support"] = not sample.supported
        else:
            if target["task_condition"]["region"] == "target_container" and not tray:
                return None
            inside = in_region(kind, center, yaw, target, tray, geometry=geometry)
            if outcome["kind"] == "inspect":
                checks["in_inspection_region"] = inside
            else:
                checks["in_destination_region"] = inside
                in_tray = bool(tray and tray["upright"] and self.in_tray(center[:2], tray))
                checks["supported_at_destination"] = supported_at_destination(
                    target, object_supported=sample.supported, container_support=in_tray)
                if "orientation" in target["task_condition"]:
                    checks["facing_requested_axis"] = facing_goal(kind, yaw, target, geometry=geometry)
        return observed_outcome(outcome["kind"], {"paired": True, "destination_known": True,
                                "held": sample.bilateral_contact, "released": sample.released, "conditions": checks})

    def after_phase(self, phases, phase_index, report):
        phase = phases[phase_index]["phase"]
        outcome = self.outcomes[len(self.completed_outcomes)]
        self.completion_evidence = None
        if outcome.get("completion_phase") == phase:
            self.completion_evidence = self.observed_completion(phase, report)
            report["completion_evidence"] = self.completion_evidence
        online = self.sensor_outcome(outcome)
        if outcome.get("completion_phase") and online:
            online = bool(self.completion_evidence and self.completion_evidence["verified"])
        capture = self.evidence()["rgbd_capture_s"]
        required = outcome.get("completion_phase")
        snapshot = self.sensors.scoring_snapshot(required if required == phase else None)
        reached = self.check_next_outcome(phase)
        report["outcome_audit"] = {"outcome": outcome["id"], "kind": outcome["kind"],
                                   "capture_s": capture, "sensor_predicate": online, "advanced": reached is not None,
                                   "phase_verdict": report["verdict"]}
        stage = outcome_stage(outcome, self.goal["container"])
        if required and required != phase:
            report["outcome_audit"]["verified"] = False
        else:
            self.phase_snapshots.append((report["outcome_audit"], stage, snapshot, required))
        if reached is None:
            # A resisted opening does not certify placement. If the task already
            # supplied a withdrawal, use it for local separation and recheck the
            # same outstanding outcome. Otherwise follow normal segment recovery.
            if (phase == "release" and (report.get("execution_error") or {}).get("reason") == "opening_resisted"
                    and phase_index+1 < len(phases) and phases[phase_index+1]["phase"] == "retreat"):
                physical = report["checks"][0]["physical_evidence"]
                conditions = physical["conditions"]
                if (physical["paired"] and not physical["held"] and physical["supported"]
                        and conditions.get("in_destination_region") and conditions.get("supported_at_destination")
                        and conditions.get("facing_requested_axis", True)):
                    report["task_resolution"] = dict(decision="local_correction", source="planned_retreat")
                    return "advance", None
            if (report["verdict"] == "complete" and self.index == len(self.steps) - 1
                    and phase_index == len(phases) - 1):
                report["task_outcome_unverified"] = True
                return self.replan_workflow(phase, report)
            return None
        report["verified_task_outcome"] = reached
        if self.task_complete:
            report["task_resolution"] = {"decision": "complete", "source": "paired_task_outcomes"}
            return "complete", None
        item = self.action_plan[self.action_indices[self.index][phase]]
        outcome = self.outcomes[len(self.completed_outcomes) - 1]
        if (report["verdict"] == "complete" and item["outcome"] == reached["outcome"]
                and phase in {"inspect", "release"} and outcome_reached(item["action"], outcome["kind"])):
            return None
        return self.replan_workflow(phase, report)
