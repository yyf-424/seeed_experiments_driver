"""Sensor evidence, geometry compilation and phase execution for the B601 container scene."""

from copy import deepcopy
from dataclasses import asdict
from hashlib import sha256
from itertools import chain
from math import ceil

import mujoco
import numpy as np

from b601_execution_types import PlanRejected
from judge.task_progress import can_end_motion, HELD_PHASES, TaskProgressJudge, expert
from judge.task_progress.local_correction import correct_phase
from llm_harness.cartesian_planning import validate_waypoint
from llm_harness.cartesian_planning.container_scene import ContainerGeometry, in_opening
from llm_harness.cartesian_planning.phases import describe_phased_steps
from llm_harness.cartesian_planning.simulation import tcp_waypoints
from llm_harness.cartesian_planning.trajectory import GeometryRejected, arm_velocity_limits
from llm_harness.geometry_planning.frames import FrameProgram
from llm_harness.models import ModelError
from llm_harness.phase_execution.mujoco import HELD_MOTION, compile_segments, references
from llm_harness.task_progress import arm_limits, joint_path
from llm_memory_grasp_sim import OBJECTS, OPEN

from .container_sensors import CAMERA_PERIOD, DEFAULT_CAMERA, DELAY, JOINT_PERIOD, ContainerSensors
from .container_task_acceptance import facing_goal, in_region, object_footprint, supported_at_destination
from .route_geometry import lift_student_route_to_support


LOCAL_CORRECTION_SPEED_M_S = .045
OBSERVATION_REFRESH_S = CAMERA_PERIOD + DELAY[1]


class ContactGeometry(ContainerGeometry):
    allow_planned_contacts = True

    def gripper_path_has_contact(self, *args, **kwargs):
        return False


class ContainerMotion:

    def __init__(self, goal, mode, options):
        self.goal, self.mode = goal, mode
        self.directory = options.output / goal["name"] / mode
        self.directory.mkdir(parents=True, exist_ok=True)
        self.judge = TaskProgressJudge(options.judge_weights)
        seed = int.from_bytes(sha256(goal["name"].encode()).digest()[:4], "little")
        self.sensors = ContainerSensors(options.ik_library, goal, seed,
                                        camera_profile=getattr(options, "camera_profile", DEFAULT_CAMERA))
        self.geometry = ContactGeometry(options.ik_library, goal["container"])
        self.geometry.reset_objects({self.sensors.kind: ([.8, .8], 0)}, np.zeros(6))
        self.geometry.capture_ik_fallback_context = True
        self.set_steps([])
        self.events, self.failures = [], []
        self.task_review = True
        self.observation_attempts = []
        self.geometry_reviews = []
        self.delegated = {}
        self.joint_events = []
        self.visual_actions = []
        self.joint_anchors = []

    def adapt_student_route(self, plan, scene, targets):
        tray = scene.get("container")
        if tray:
            placement_z = {}
            for idx, stage in enumerate(targets):
                if stage["action"] == "place":
                    support = tray["floor_z_m"] if stage["task_condition"]["region"] == "target_container" else 0.
                    placement_z[idx] = OBJECTS[stage["object_id"]].size[-1] + support
            lift_student_route_to_support(plan, targets, scene, placement_z=placement_z)

    def set_steps(self, steps):
        self.steps = steps
        self.lookup = describe_phased_steps(steps)
        self.targets = deepcopy(self.lookup)

    def failed_report(self, phase, reason, evidence=None):
        sample = asdict(self.sensors.sample())
        stamp = sample.pop("time_s")
        return {**phase, "verdict": "unverified", "checks": [], "execution_error": {
                    "reason": reason, "detail": evidence, "motion_dispatched": False},
                "execution_evidence": {**sample, "start_s": stamp, "end_s": stamp},
                "frame_trajectory": {"succeeded": False},
                "task_judgment": {"decision": "harness", "task_failed": False}}

    def perform(self, decisions, original_z):
        index = 0
        requested_phase = None
        grasp_start = {}
        while index < len(self.steps):
            self.index = index
            step = self.steps[index]
            event = {"step_index": index, "action": step.action, "object_id": step.object_id,
                     "candidate_scene": self.sensors.scene(), "phases": [], "selected": 0}
            self.events.append(event)
            phases = decisions[index]["candidates"][0]["phases"]
            offset = 0 if requested_phase is None else requested_phase
            requested_phase = None
            observed = self.sensors.sample().object_xyz_m
            if step.action == "grasp" and offset == 0 and observed is not None:
                grasp_start[index] = observed[2]
            initial_height = grasp_start.get(index, original_z)
            placement = next((rule for phase in phases[:offset] if phase["phase"] == "release"
                              for rule in phase["requirements"] if rule["type"] == "place_object"), None)
            for phase_index in range(offset, len(phases)):
                phase = {**phases[phase_index], "task_grasp": True}
                context = {**phase, "object_id": step.object_id, "action": step.action,
                           "candidate_scene": event["candidate_scene"]}
                self.recording.start_phase(index, context, phase_index, round(self.sensors.time * 1e9))
                self.recording_rgb = True
                try:
                    motion = self.compile_phase(step, phase, initial_height)
                except (GeometryRejected, PlanRejected) as exc:
                    report = self.failed_report(phase, "stage_geometry_rejected", getattr(exc, "evidence", str(exc)))
                else:
                    report = self.execute(step, phase, motion, initial_height, placement if phase["phase"] == "retreat" else None)
                finally:
                    self.recording_rgb = False
                event["phases"].append(report)
                resolution = self.after_phase(phases, phase_index, report)
                if resolution is None and report["verdict"] == "complete":
                    self.recording.finish_phase(report, round(report["execution_evidence"]["end_s"] * 1e9))
                    if phase["phase"] == "release":
                        placement = next((rule for rule in phase["requirements"] if rule["type"] == "place_object"), None)
                    continue
                action, replacement = resolution or self.recover(decisions, phases, phase_index, report, initial_height)
                self.recording.finish_phase(report, round(report["execution_evidence"]["end_s"] * 1e9))
                if action == "complete":
                    return True
                if action == "advance":
                    continue
                if action == "stop":
                    return
                restart, stages, *resume = replacement
                if restart is None:
                    stages[0]["candidates"][0]["phases"] = [*phases[:phase_index], *stages[0]["candidates"][0]["phases"]]
                    requested_phase = phase_index
                else:
                    index = restart
                    if resume and resume[0]:
                        requested_phase = resume[0]
                        previous = decisions[index]["candidates"][0]["phases"]
                        for candidate in stages[0]["candidates"]:
                            candidate["phases"] = [*previous[:requested_phase], *candidate["phases"]]
                decisions[index:] = stages
                break
            else:
                index += 1
        return True

    def evidence(self):
        sensors = self.sensors
        last = sensors.joints[-1]
        image = sensors.latest
        capture = image.get("time_s")
        arrival = image.get("arrival_s")
        match = None
        if capture is not None:
            index = round((capture - sensors.joint_origin) / JOINT_PERIOD)
            if 0 <= index < len(sensors.joints):
                match = sensors.joints[index]
        paired = bool(match and abs(match["time_s"] - capture) <= JOINT_PERIOD / 2 and
                      arrival <= sensors.time + 1.e-8)
        joints_valid = bool(np.isfinite([last[key] for key in ("position", "velocity", "effort")]).all())
        measured = image.get("vision", {})
        container = measured.get("container")
        evidence = {
            "joint_stamp_s": last["time_s"], "joint_valid": joints_valid,
            "rgbd_capture_s": capture, "rgbd_arrival_s": arrival, "paired": paired,
            "paired_joint_stamp_s": match["time_s"] if match else None,
            "current_rgbd_object": measured.get("object"),
            "current_rgbd_container": container,
            "current_rgbd_obstacles": measured.get("unexpected_shapes", []),
            "fused_sample_valid": paired and joints_valid and bool(measured.get("object")),
        }
        if self.task_review:
            evidence.update(decision_time_s=sensors.time, rgbd_joint_state=match if paired else None)
        reference = sensors.held_pose_reference
        if reference is not None:
            evidence["held_pose_reference"] = {"capture_s": reference.capture_s,
                                               "tcp_xyz_m": list(reference.tcp_xyz_m),
                                               "tcp_xyzw": list(reference.tcp_xyzw)}
        evidence.update({key: measured[key] for key in ("pose_quality", "pose_confidence_reason") if key in measured})
        return evidence

    def current_scene(self, evidence):
        scene = self.sensors.scene()
        if self.task_review and not evidence["fused_sample_valid"]:
            # The perception tracker retains its last object across occlusion. It is historical.
            scene = {**scene, "objects": {}, "container": evidence["current_rgbd_container"],
                     "unexpected_shapes": evidence["current_rgbd_obstacles"],
                     "rgbd_capture_s": evidence["rgbd_capture_s"], "rgbd_arrival_s": evidence["rgbd_arrival_s"]}
        return scene

    def refresh_before_judgment(self):
        motion_ended = self.sensors.time
        if self.sensors.latest.get("time_s", -1.) < motion_ended:
            self.sensors.settle(OBSERVATION_REFRESH_S)

    @staticmethod
    def view_receipt(attempt):
        """Keep failed observation paths and successful detections distinct."""
        after = attempt["after"]
        result = attempt["result"]
        return dict(result=result.get("reason") if isinstance(result, dict) else result,
                    before_s=attempt["before"]["rgbd_capture_s"], after_s=after["rgbd_capture_s"],
                    pose_available=bool(after["fused_sample_valid"] and not after.get("pose_confidence_reason")),
                    requested_view=attempt.get("requested_view"),
                    held_recheck=attempt.get("held_pose_recheck"))

    def track_carry_view(self, physical):
        # The delivered image is delayed. Its paired FK is the observation
        # target, never the later pose at which the image arrived.
        if physical["paired"] and physical["held"] and not getattr(self, "observed_drop", False):
            self.sensors.remember_held_pose()

    def recover_carry_view(self):
        """Recheck at rest first, then try the last visible held viewpoint."""
        before = self.evidence()
        reference = self.sensors.held_pose_reference
        self.sensors.next_observation(before["rgbd_capture_s"])
        after = self.evidence()
        attempt = dict(before=before, after=after, result="carry_stationary_refresh")
        self.observation_attempts.append(attempt)
        if (not self.view_receipt(attempt)["pose_available"] and reference is not None
                and self.sensors.held_pose_reference is not None):
            attempt = self.observe()
        # The load can disappear during the view change. Reacquire at rest
        # before handing a possible drop to the normal outcome checks.
        if self.view_receipt(attempt)["pose_available"] and self.sensors.sample().released:
            seen = attempt["after"]
            self.sensors.settle(OBSERVATION_REFRESH_S)
            self.observation_attempts.append(dict(before=seen, after=self.evidence(),
                                                  result="carry_release_refresh"))

    def observe(self, waypoints=None):
        before = self.evidence()
        reference = self.sensors.held_pose_reference
        motion_end = None
        result = "refreshed"
        if (not waypoints and reference is not None and
                (not before["fused_sample_valid"] or before.get("pose_confidence_reason")) and
                not np.array_equal(self.sensors.last_arm_command, reference.arm_command)):
            current = self.sensors.sample().tcp_xyz_m
            distance = float(np.linalg.norm(np.subtract(reference.tcp_xyz_m, current)))
            waypoints = [{"xyz_m": list(reference.tcp_xyz_m), "tcp_xyzw": list(reference.tcp_xyzw),
                          "duration_s": max(CAMERA_PERIOD, distance / LOCAL_CORRECTION_SPEED_M_S)}]
        try:
            if waypoints:
                self.move_to_observation_view(waypoints, reference, before["current_rgbd_obstacles"])
                motion_end = self.sensors.time
                result = "viewpoint_motion_executed"
        except (GeometryRejected, ModelError, PlanRejected) as exc:
            result = getattr(exc, "evidence", str(exc))
        self.refresh_before_judgment()
        # Refresh even when the controller was already stationary at a camera timestamp.
        if self.evidence()["rgbd_capture_s"] == before["rgbd_capture_s"]:
            self.sensors.settle(OBSERVATION_REFRESH_S)
        after = self.evidence()
        attempt = {"before": before, "after": after, "result": result}
        if isinstance(waypoints, list) and waypoints and isinstance(waypoints[-1], dict):
            attempt["requested_view"] = {key: waypoints[-1][key] for key in ("xyz_m", "tcp_xyzw")
                                         if key in waypoints[-1]}
        if reference is not None:
            capture = after["rgbd_capture_s"]
            previous = before["rgbd_capture_s"]
            fresh = (capture is not None and (previous is None or capture > previous)
                     and (motion_end is None or capture >= motion_end - 1.e-8))
            verified = (fresh and after["fused_sample_valid"] and not after.get("pose_confidence_reason")
                        and self.sensors.held_pose_reference is not None and self.sensors.sample().bilateral_contact)
            if verified:
                self.sensors.remember_held_pose()
                attempt["after"] = self.evidence()
            attempt["held_pose_recheck"] = {"reference_capture_s": reference.capture_s, "verified": bool(verified)}
        self.observation_attempts.append(attempt)
        return attempt

    def move_to_observation_view(self, waypoints, reference, obstacles):
        for waypoint in waypoints:
            validate_waypoint(waypoint, True)
        sensors, geometry = self.sensors, self.geometry
        sensors.sync(geometry, held_reference=reference)
        state = geometry.snapshot()
        arm = geometry.command_arm.copy()
        aperture = sensors.last_grip_command
        paths = []
        if reference is not None:
            obstacle_id = geometry.fixture_ids["unexpected_obstacle"]
            previous_obstacle = geometry.data.mocap_pos[obstacle_id].copy()
            previous_contacts = geometry.allow_planned_contacts
            if obstacles:
                geometry.data.mocap_pos[obstacle_id] = obstacles[0]["xyz_m"]
            geometry.allow_planned_contacts = False
        try:
            phase = "inspect" if reference is not None else "approach"
            geometry.linear_route(tcp_waypoints(waypoints), phase, sensors.kind, paths, waypoints=waypoints)
            if reference is not None:
                path = paths[0][2]
                lower, upper = arm_limits(geometry).T
                if not np.isfinite(path.joints).all() or ((path.joints < lower) | (path.joints > upper)).any():
                    raise GeometryRejected("held_observation_joint_position_limit")
                delta = np.diff(path.joints, axis=0, prepend=arm[None, :])
                if (np.abs(delta) > arm_velocity_limits() * path.interval_s).any():
                    raise GeometryRejected("held_observation_joint_velocity_limit")
        finally:
            if reference is not None:
                geometry.allow_planned_contacts = previous_contacts
                geometry.data.mocap_pos[obstacle_id] = previous_obstacle
            geometry.restore(state)
            geometry.command_grip = aperture
        sensors.begin_phase("observe")
        for joints, velocity, _ in chain.from_iterable(
                references(geometry, phase, motion) for phase, _, motion in paths):
            sensors.step(joints, velocity, aperture)
            geometry.command_arm = np.asarray(joints)
            if reference is not None and sensors.held_pose_reference is None:
                raise GeometryRejected("grasp_lost_during_held_pose_recheck")

    @staticmethod
    def in_tray(xy, tray):
        return in_opening(xy, tray["xy"], tray["inner_half_xy_m"])

    def sync_geometry(self, held=False):
        if not self.evidence()["fused_sample_valid"] or not self.sensors.sync(self.geometry, held=held):
            raise PlanRejected("A paired observation of the payload is required")

    def compile_phase(self, step, phase, initial_height):
        name = phase["phase"]
        key = (self.index, name)
        self.sync_geometry(held=name in HELD_MOTION or name == "release")
        state = self.geometry.snapshot()
        try:
            if phase["joint_waypoints"]:
                if key not in self.delegated:
                    raise GeometryRejected("joint_space_not_requested", phase=name)
                program = joint_path(self.geometry, name, phase["joint_waypoints"])
                self.joint_events.append({"step": self.index, "phase": name, "event": "dispatched_joint_waypoints",
                                          "points": phase["joint_waypoints"]})
                paths = [(name, self.geometry.command_grip, program)]
                if name == "approach" and self.geometry.command_grip < OPEN:
                    paths = []
                    self.geometry.open_at_clearance(name, paths)
                    paths.append((name, OPEN, joint_path(self.geometry, name, phase["joint_waypoints"])))
                return paths
            if key in self.delegated:
                raise GeometryRejected("joint_space_required", phase=name, local_failure=self.delegated[key])
            if name == "close":
                self.geometry.close_on(step.object_id)
                self.geometry.restore(state)
            if name == "release":
                observation = self.physical_state("lower")
                if (not expert("lower", observation)[0]
                        or not observation["conditions"].get("facing_requested_axis", True)):
                    raise GeometryRejected("release_region_not_ready", phase=name, observation=observation)
                program = FrameProgram(self.geometry)
                program.move(name, self.geometry.command_arm, OPEN, .30)
                program.hold(name, .16)
                return [(name, OPEN, program)]
            if name == "hold":
                program = FrameProgram(self.geometry)
                program.hold(name, CAMERA_PERIOD)
                return [(name, self.geometry.command_grip, program)]
            motion_phase = {**phase, "requirements": []}
            return compile_segments(self.geometry, step, [motion_phase], observe_close=True)[name]
        except GeometryRejected as exc:
            if exc.evidence["reason"] == "no_ik":
                self.delegated[key] = exc.evidence
                self.joint_events.append({"step": self.index, "phase": name, "event": "local_no_ik",
                                          "evidence": exc.evidence})
            raise
        finally:
            self.geometry.restore(state)

    def destination(self, phase_name):
        stage = self.targets[self.index]
        if phase_name in {"lower", "release", "retreat"}:
            stage = next((item for item in self.targets[self.index:] if item["action"] == "place"), stage)
        return stage

    def jaw_measurement(self, close):
        self.sync_geometry()
        state = self.geometry.snapshot()
        try:
            if close:
                self.geometry.move_endpoint(self.geometry.command_arm, 0.)
            target = self.geometry.object_geoms[self.sensors.kind]
            gaps = [mujoco.mj_geomDistance(self.geometry.model, self.geometry.data, finger, target, 1., None)
                    for finger in self.geometry.fingers]
            midpoint = self.geometry.data.geom_xpos[list(self.geometry.fingers)].mean(axis=0).copy()
            return gaps, midpoint
        finally:
            self.geometry.restore(state)

    def physical_state(self, name):
        evidence = self.evidence()
        sample = self.sensors.sample()
        conditions = {}
        result = {"paired": evidence["fused_sample_valid"], "held": bool(sample.bilateral_contact),
                  "released": sample.released is True, "supported": sample.supported is True,
                  "destination_known": True, "conditions": conditions,
                  "margins_m": [0., 0., 0.], "correction_geometry": {}}
        if evidence.get("pose_quality") is not None:
            result.update(pose_quality=evidence["pose_quality"], capture_s=evidence["rgbd_capture_s"])
        if not result["paired"]:
            return result

        center, tcp = np.asarray(sample.object_xyz_m), np.asarray(sample.tcp_xyz_m)
        kind = self.sensors.kind
        half_height = OBJECTS[kind].size[-1]
        yaw = sample.object_yaw_deg
        tray = evidence["current_rgbd_container"]
        ready_tray = bool(tray and tray["upright"])
        bottom = center[2] - half_height
        if name == "approach":
            gaps, midpoint = self.jaw_measurement(close=True)
            conditions["within_jaw_capture"] = max(gaps) <= 0.
            result.update(margins_m=[-gaps[0], -gaps[1], 0.], correction_geometry={"target_offset_xyz": (center - midpoint).tolist()})
        elif name in {"lift", "hold"}:
            support_tray = tray if ready_tray else self.goal["container"]
            source_in_tray = self.in_tray(center[:2], support_tray)
            support = support_tray["floor_m"] + support_tray["wall_height_m"] if source_in_tray else 0.
            conditions["clear_of_support"] = bool(bottom >= support and not sample.supported)
            result.update(margins_m=[float(bottom - support), 0., 0.])
            result["correction_geometry"]["vertical_error_m"] = max(0., float(support - bottom))
        elif name in {"carry", "lower", "release", "retreat"}:
            stage = self.destination(name)
            xy = np.asarray(stage["target"]["xy"])
            is_container = stage["task_condition"]["region"] == "target_container"
            result["destination_known"] = ready_tray if is_container else True
            in_target = in_region(kind, center, yaw, stage, tray)
            conditions["in_destination_region"] = in_target
            at_container = ready_tray and self.in_tray(center[:2], tray)
            on_support = supported_at_destination(stage, object_supported=bool(sample.supported),
                                                  container_support=at_container)
            support_height = tray["floor_m"] if is_container and ready_tray else 0.
            result["correction_geometry"]["target_offset_xyz"] = [*(xy - center[:2]), 0.]
            if name in ("carry", "lower"):
                rim = tray["rim_z_m"] if is_container and ready_tray else 0.
                result["clear_to_lower"] = bool(result["destination_known"] and bottom >= rim)
            if name == "carry":
                conditions["clear_to_lower"] = result["clear_to_lower"]
                result["correction_geometry"]["vertical_error_m"] = max(0., float(rim - bottom))
            else:
                conditions["supported_at_destination"] = on_support
                if name == "lower":
                    result["correction_geometry"]["vertical_error_m"] = max(0., float(bottom - support_height))
                if "orientation" in stage["task_condition"]:
                    conditions["facing_requested_axis"] = facing_goal(kind, yaw, stage)
                if name == "retreat":
                    gaps, _ = self.jaw_measurement(close=False)
                    conditions["gripper_clear"] = min(gaps) > 0.
                    result["correction_geometry"]["withdrawal_offset_xyz"] = [*(tcp[:2] - center[:2]), 1.]
                    result["correction_geometry"]["withdrawal_error_m"] = max(0., -float(min(gaps)))
            # Geometry informs the model and motion, while the named conditions decide acceptance.
            footprint = object_footprint(kind, yaw)
            reach = footprint - np.abs(center[:2] - xy)
            if is_container and ready_tray:
                reach = (np.asarray(tray["inner_half_xy_m"]) - footprint
                         - np.abs(center[:2] - tray["xy"]))
            result.update(margins_m=[*reach.tolist(), float(bottom - support_height)])
        elif name in {"inspect", "orient"}:
            stage = self.destination(name)
            if name == "inspect":
                conditions["in_inspection_region"] = in_region(kind, center, yaw, stage, tray)
                xy = np.asarray(stage["target"]["xy"])
                result["correction_geometry"]["target_offset_xyz"] = [*(xy - center[:2]), 0.]
            else:
                conditions["facing_requested_axis"] = facing_goal(kind, yaw, stage)
        return result

    def measured_jacobian(self):
        jac_xyz = np.zeros((3, self.geometry.model.nv))
        jac_rot = np.zeros_like(jac_xyz)
        mujoco.mj_jacSite(self.geometry.model, self.geometry.data, jac_xyz, jac_rot, self.geometry.site)
        return jac_xyz[:, self.geometry.arm_vel], jac_rot[:, self.geometry.arm_vel]

    def correct_direction(self, name, decision, duration):
        adjustment = decision["adjustment"]
        self.sync_geometry(held=name in HELD_PHASES)
        state = self.geometry.snapshot()
        vector = np.asarray(adjustment["direction_xyz"])
        # Convert the Cartesian direction into a joint step at the existing nominal speed.
        jac_pos, jac_rot = self.measured_jacobian()
        matrix = np.vstack((jac_pos, .12 * jac_rot))
        inverse = np.linalg.solve(matrix.T @ matrix + .015 ** 2 * np.eye(6), matrix.T)
        velocity = inverse @ np.r_[LOCAL_CORRECTION_SPEED_M_S * vector, np.zeros(3)]
        target = self.geometry.command_arm + duration * velocity
        limits = arm_limits(self.geometry)
        target = np.clip(target, limits[:, 0], limits[:, 1])
        aperture = 0. if name in HELD_PHASES else self.sensors.last_grip_command
        program = FrameProgram(self.geometry)
        program.move(name, target, aperture, duration)
        self.visual_actions.append({"step": self.index, "phase": name, "direction_xyz": vector.tolist(),
                                    "distance_error_m": adjustment.get("distance_error_m"),
                                    "nominal_step_m": duration * LOCAL_CORRECTION_SPEED_M_S, "motion_duration_s": duration,
                                    "rgbd_capture_s": self.evidence()["rgbd_capture_s"]})
        self.geometry.restore(state)
        self.dispatch(name, [(name, aperture, program)])
        motion_ended = self.sensors.time
        self.refresh_before_judgment()
        return self.sensors.latest.get("time_s", -1.) >= motion_ended - 1.e-8

    def apply_local_corrections(self, phase, physical, decision):
        name = phase["phase"]

        def move_and_observe(verdict, duration):
            try:
                fresh = self.correct_direction(name, verdict, duration)
            except PlanRejected:
                return self.physical_state(name), "motion_rejected"
            return self.physical_state(name), None if fresh else "fresh_observation_missing"

        def reobserve():
            self.sensors.settle(OBSERVATION_REFRESH_S)
            return {**self.physical_state(name), "capture_s": self.evidence()["rgbd_capture_s"]}

        simulation_step = self.sensors.plant.model.opt.timestep
        observation_time = ceil(OBSERVATION_REFRESH_S / simulation_step - 1.e-8) * simulation_step
        return correct_phase(
            self.judge.judge, phase, physical, decision, now=lambda: self.sensors.time,
            move_and_observe=move_and_observe, motion_tick_s=self.geometry.model.opt.timestep,
            observation_time_s=observation_time, speed_m_s=LOCAL_CORRECTION_SPEED_M_S,
            legacy_duration_s=CAMERA_PERIOD, reobserve=reobserve,
        )

    def dispatch(self, name, segments):
        for _, aperture, motion in segments:
            self.geometry.command_grip = aperture
            for joints, velocity, grip in references(self.geometry, name, motion):
                self.sensors.step(joints, velocity, 0. if name in HELD_MOTION else grip)
                self.geometry.command_arm = np.asarray(joints)

    def execute(self, step, phase, segments, initial_height, placement):
        name = phase["phase"]
        first_view = len(self.observation_attempts) if name == "carry" else 0
        self.sensors.begin_phase(phase.get("fixture_phase", name))
        start = self.sensors.time
        if name in {"release", "retreat"}:
            self.dispatch(name, segments)
            self.refresh_before_judgment()
            resistance = self.sensors.opening_resistance()
            if resistance:
                self.sensors.next_observation(self.evidence()["rgbd_capture_s"])
            physical = self.physical_state(name)
            decision = self.judge.judge(name, physical)
            if resistance:
                decision["opening_recheck"] = resistance
                if self.sensors.opening_resistance():
                    decision["observation_error"] = self.sensors.opening_resistance()
        else:
            # Re-evaluate at each newly delivered RGB-D frame. A successful physical handoff
            # stops the intermediate motion even if the route's final waypoint has not been reached.
            hold_started = self.evidence()["rgbd_capture_s"] if name == "hold" else None
            hold_lost = name == "hold" and not expert(name, self.physical_state(name))[0]
            for _, aperture, motion in segments:
                self.geometry.command_grip = aperture
                capture = self.evidence()["rgbd_capture_s"]
                for joints, velocity, grip in references(self.geometry, name, motion):
                    self.sensors.step(joints, velocity, 0. if name in HELD_MOTION else grip)
                    self.geometry.command_arm = np.asarray(joints)
                    latest = self.evidence()["rgbd_capture_s"]
                    if latest != capture and latest is not None and latest >= start:
                        capture = latest
                        physical = self.physical_state(name)
                        if name == "carry":
                            self.track_carry_view(physical)
                        decision = self.judge.judge(name, physical)
                        if name == "hold" and physical["paired"] and not physical["held"]:
                            hold_lost = True
                        if can_end_motion(phase, decision):
                            # Cancel the remainder at the current commanded pose before resampling.
                            break
                else:
                    continue
                break
            self.refresh_before_judgment()
            physical = self.physical_state(name)
            if name == "carry" and (not physical["paired"] or self.evidence().get("pose_confidence_reason")):
                self.recover_carry_view()
                physical = self.physical_state(name)
            if name == "hold":
                physical["conditions"]["retained_during_hold"] = bool(
                    not hold_lost and hold_started != self.evidence()["rgbd_capture_s"] and physical["held"])
            decision = self.judge.judge(name, physical)
        if decision["decision"] in {"adjust", "observe"}:
            physical, decision = self.apply_local_corrections(phase, physical, decision)
        name_key = (self.index, name)
        if decision["phase_completed"]:
            if name in HELD_PHASES:
                self.sensors.remember_held_pose()
            self.record_checkpoint(name)
            self.delegated.pop(name_key, None)
            scene = self.sensors.scene()
            self.joint_anchors.append({key: scene[key] for key in ("arm_joints_rad", "tcp_xyz_m", "tcp_xyzw")})
        completed = decision["phase_completed"]
        verdict = "complete" if completed else "unverified" if not physical["paired"] else "failed"
        error = decision.get("observation_error")
        if error is None and not physical["paired"]:
            error = {"reason": "paired_target_observation_missing"}
        if name == "carry":
            decision["carry_views"] = [self.view_receipt(a) for a in self.observation_attempts[first_view:]]
        last = asdict(self.sensors.sample())
        last.pop("time_s")
        return {**phase, "verdict": verdict,
                "checks": [{"type": phase["phase_goal"], "verdict": verdict, "physical_evidence": physical}],
                "execution_error": error, "execution_evidence": {**last, "start_s": start, "end_s": self.sensors.time},
                "frame_trajectory": {"backend": "mujoco_direct", "succeeded": None}, "task_judgment": decision,
                "sensor_crosscheck": self.evidence()}

    def joint_context(self):
        try:
            self.sync_geometry()
        except PlanRejected:
            return {"delegated_phases": self.delegated_description()}
        jp, jr = self.measured_jacobian()
        return {"delegated_phases": self.delegated_description(), "joint_limits_rad": arm_limits(self.geometry).tolist(),
                "tcp_translation_jacobian_m_per_rad": jp.tolist(), "tcp_rotation_jacobian_rad_per_rad": jr.tolist(),
                "previous_feasible_references": self.joint_anchors[-10:]}

    def delegated_description(self):
        return [{"step_index": idx, "phase": phase, "local_failure": error}
                for (idx, phase), error in self.delegated.items()]
