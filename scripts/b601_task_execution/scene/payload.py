"""Physics and collision operations for a retained B601 payload."""

import math

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from b601_execution_types import (HELD_POSITION_TOLERANCE_M, HELD_YAW_TOLERANCE_DEG,
                                  HeldObject, HeldPath, MotionOutcome as Outcome, PlanRejected, angle_error)
from llm_memory_grasp_sim import GraspRecipe, GraspSimulation, HOME, OBJECTS, OPEN, Scene, tool_rotation


class CompositionSimulation(GraspSimulation):
    def __init__(self, *, model=None):
        super().__init__(model=model)
        self.floor = self.model.geom("floor").id
        self.support_geoms = {self.floor}
        self.free = {kind: self.model.joint(f"free_{kind}").qposadr[0] for kind in OBJECTS}

    def support_height(self, xy):
        return 0.

    def reset_objects(self, objects, arm_start=HOME):
        kind, (xy, yaw) = next(iter(objects.items()))
        self.reset(Scene("composition", kind, xy, yaw, arm_start), support_height=self.support_height(xy))
        for kind, (xy, yaw) in list(objects.items())[1:]:
            start = self.free[kind]
            self.data.qpos[start:start + 7] = (
                *xy, OBJECTS[kind].size[-1] + self.support_height(xy),
                math.cos(math.radians(yaw) / 2), 0, 0, math.sin(math.radians(yaw) / 2),
            )
        mujoco.mj_forward(self.model, self.data)
        self.hold(0.12)

    def object_kind(self, object_id):
        return object_id

    def position_error(self, kind, xy):
        return float(np.linalg.norm(self.observe(kind).position[:2] - xy))

    def is_supported(self, kind):
        target = self.object_geoms[kind]
        return any(target in (contact.geom1, contact.geom2)
                   and self.support_geoms.intersection((contact.geom1, contact.geom2)) and contact.dist <= 0
                   for contact in self.data.contact[:self.data.ncon])

    def is_released(self, kind):
        target = self.object_geoms[kind]
        return not any(target in (contact.geom1, contact.geom2)
                       and self.fingers.intersection((contact.geom1, contact.geom2))
                       and contact.dist <= 0 for contact in self.data.contact[:self.data.ncon])

    def held_object(self, kind):
        if not self.bilateral_contact(kind):
            raise PlanRejected(f"{kind} is missing bilateral finger contact")
        return self.payload_transform(kind)

    def payload_transform(self, kind):
        """Measure the object relative to the tool after the caller verifies grip evidence."""
        tool = self.data.site_xmat[self.site].reshape(3, 3)
        center = self.data.site_xpos[self.site]
        body = self.data.body(f"object_{kind}")
        tool_yaw = math.atan2(tool[1, 1], tool[0, 1])
        observed = self.observe(kind)
        return HeldObject(kind, tool.T @ (observed.position - center),
                          tool.T @ body.xmat.reshape(3, 3), angle_error(observed.yaw, tool_yaw))

    def path_with_payload(self, start, joints, held):
        data = self.kinematics
        data.qpos[:] = self.data.qpos
        data.qvel[:] = 0
        payload_geom = self.object_geoms[held.kind]
        payload_qpos = self.free[held.kind]
        for previous, current in zip((start, *joints), joints):
            for sample in np.linspace(previous, current, 4):
                data.qpos[self.arm_pos] = sample
                mujoco.mj_kinematics(self.model, data)
                tool = data.site_xmat[self.site].reshape(3, 3)
                data.qpos[payload_qpos:payload_qpos + 3] = data.site_xpos[self.site] + tool @ held.offset
                quaternion = Rotation.from_matrix(tool @ held.rotation).as_quat()
                data.qpos[payload_qpos + 3:payload_qpos + 7] = quaternion[[3, 0, 1, 2]]
                mujoco.mj_fwdPosition(self.model, data)
                for contact in data.contact[:data.ncon]:
                    pair = {contact.geom1, contact.geom2}
                    if payload_geom in pair and pair & self.fingers:
                        continue
                    if (pair & self.robot_geoms or payload_geom in pair) and contact.dist < -0.001:
                        raise PlanRejected("sampled robot or payload collision")

    def solve_payload_waypoints(self, held, start, origin, yaw, target, target_yaw, spacing):
        delta_yaw = angle_error(target_yaw, yaw)
        segments = max(1, math.ceil(np.linalg.norm(target - origin) / spacing),
                       math.ceil(abs(delta_yaw) / math.radians(12)))
        joints = []
        seed = start
        self.kinematics.qpos[:] = self.data.qpos
        for alpha in np.linspace(0, 1, segments + 1)[1:]:
            point = origin + alpha * (target - origin)
            orientation = tool_rotation(yaw + alpha * delta_yaw - held.yaw_delta)
            seed = self.solve(point - orientation @ held.offset, orientation, seed)
            if seed is None:
                raise PlanRejected("no IK solution for payload trajectory")
            joints.append(seed)
        return tuple(joints)

    def plan_held(self, step, recipe):
        kind = step.object_id
        held = self.held_object(kind)
        observation = self.observe(kind)
        start = self.data.qpos[self.arm_pos].copy()
        point = observation.position.copy()
        yaw = observation.yaw
        if "xy" in step.parameters:
            point[:2] = step.parameters["xy"]
        if step.action == "orient":
            yaw = math.radians(step.parameters["yaw_deg"])
        if step.action == "place":
            point[2] = OBJECTS[kind].size[-1] + recipe["release_gap_m"]
        elif step.action in {"carry", "inspect"}:
            point[2] = max(point[2], OBJECTS[kind].size[-1] + recipe["clearance_m"])
        joints = self.solve_payload_waypoints(held, start, observation.position, observation.yaw,
                                              point, yaw, recipe["spacing_m"])
        self.path_with_payload(start, joints, held)
        return HeldPath(joints, point, yaw, recipe.get("release_opening_m", 0.0))

    def preview_grasp_exit(self, step, plan, following, *, contact_offset=None, carry_route=None):
        """Check downstream reachability with the nominal payload transform."""
        kind = step.object_id
        observation = self.observe(kind)
        yaw = observation.yaw
        delta = angle_error(yaw, math.radians(plan.world_yaw_deg))
        # The grasp center is the object center in the nominal grasp geometry.
        inverse_tool = tool_rotation(math.radians(plan.world_yaw_deg)).T
        body = self.data.body(f"object_{kind}")
        offset = np.zeros(3) if contact_offset is None else inverse_tool @ -contact_offset
        held = HeldObject(kind, offset, inverse_tool @ body.xmat.reshape(3, 3), delta)
        point = observation.position + [0, 0, plan.recipe.lift_m]
        seed = plan.lift[-1]
        ground = OBJECTS[kind].size[-1]
        for next_step in following:
            if next_step.object_id != kind or next_step.action == "grasp":
                break
            target = point.copy()
            next_yaw = math.radians(next_step.parameters["yaw_deg"]) if next_step.action == "orient" else yaw
            if "xy" in next_step.parameters:
                target[:2] = next_step.parameters["xy"]
            if next_step.action == "place":
                target[2] = ground + 0.006
            elif next_step.action == "inspect":
                target[2] = max(target[2], ground + 0.060)
            try:
                if next_step.action == "carry" and carry_route is not None:
                    joints, target = carry_route(held, seed, point, yaw, target, 0.040)
                else:
                    joints = self.solve_payload_waypoints(held, seed, point, yaw, target, next_yaw, 0.040)
            except PlanRejected as exc:
                raise PlanRejected(f"grasp orientation cannot reach downstream {next_step.action}") from exc
            seed, point, yaw = joints[-1], target, next_yaw
            if next_step.action == "place":
                break

    def plan_grasp(self, step, recipe, following):
        if not self.is_supported(step.object_id):
            raise PlanRejected("grasp target is not supported by the workspace")
        plan = self.plan(self.observe(step.object_id), GraspRecipe(**recipe))
        if plan is None:
            raise PlanRejected("grasp IK or sampled collision check failed")
        self.preview_grasp_exit(step, plan, following)
        return plan

    def execute_grasp(self, step, plan):
        evidence = self.execute(plan, step.object_id)
        return Outcome(evidence.pop("success"), evidence)

    def execute_held(self, step, plan):
        kind = step.object_id
        action = step.action
        center = self.data.site_xpos[self.site]
        tool = self.data.site_xmat[self.site].reshape(3, 3)
        reference_offset = tool.T @ (self.observe(kind).position - center)
        contact = []
        for joints in plan.joints:
            # Sample throughout the move, including between IK knots.
            contact.append(self.move_with_contact(joints, kind, 0.26))
            if not contact[-1]:
                return Outcome(False, {"reason": "payload contact lost during motion",
                                       "sim_seconds": self.data.time})
        if action == "place":
            arm = self.data.qpos[self.arm_pos].copy()
            aperture = float(self.data.qpos[self.left.qposadr[0]])
            opening = min(OPEN, aperture + plan.release_opening_m)
            if self.gripper_path_has_contact([(arm, aperture), (plan.joints[-1], opening)],
                                             releasing=kind):
                return Outcome(False, {"reason": "release aperture obstructed"})
            self.move(plan.joints[-1], opening, 0.35)
            self.hold(0.45)
            settled = self.observe(kind)
            released = self.is_released(kind)
            supported = self.is_supported(kind)
            xy_error = self.position_error(kind, plan.target[:2])
            yaw_error = abs(math.degrees(angle_error(settled.yaw, plan.target_yaw)))
            retreated = released and supported and self.retreat_after_place()
            return Outcome(retreated and xy_error < 0.015 and yaw_error < 12,
                           {"released": released, "supported": supported, "retreated": retreated,
                            "xy_error_m": xy_error, "yaw_error_deg": yaw_error,
                            "xyz_m": settled.position.tolist()})

        dwell = 0.65 if action == "inspect" else 0.14
        dwell_error = []
        xy_errors = []
        downward_slip = 0.
        while len(dwell_error) < round(dwell / 0.025):
            self.hold(0.025)
            contact.append(self.bilateral_contact(kind))
            position = self.observe(kind).position
            delta = position - plan.target
            dwell_error.append(float(np.linalg.norm(delta)))
            xy_errors.append(float(np.linalg.norm(delta[:2])))
            tcp = self.data.site_xpos[self.site]
            orientation = self.data.site_xmat[self.site].reshape(3, 3)
            nominal_z = tcp[2] + (orientation @ reference_offset)[2]
            downward_slip = max(downward_slip, float(nominal_z - position[2]))
        observation = self.observe(kind)
        yaw_error = abs(math.degrees(angle_error(observation.yaw, plan.target_yaw)))
        xy_reached = max(xy_errors) < HELD_POSITION_TOLERANCE_M
        yaw_reached = yaw_error < HELD_YAW_TOLERANCE_DEG
        position_reached = max(dwell_error) < HELD_POSITION_TOLERANCE_M
        return Outcome(all(contact) and position_reached and yaw_reached,
                       {"held": all(contact), "max_position_error_m": max(dwell_error),
                        "max_xy_error_m": max(xy_errors), "max_downward_slip_m": downward_slip,
                        "position_reached": position_reached,
                        "xy_and_yaw_reached": xy_reached and yaw_reached,
                        "target_xyz_m": plan.target.tolist(),
                        "yaw_error_deg": yaw_error, "dwell_s": len(dwell_error) * 0.025,
                        "observed_yaw_deg": math.degrees(observation.yaw),
                        "xyz_m": observation.position.tolist()})

    def move_with_contact(self, arm, kind, duration):
        previous = self.command_arm
        count = round(duration / self.model.opt.timestep)
        for index in range(1, count + 1):
            u = index / count
            blend = u**3 * (10 - 15 * u + 6 * u**2)
            derivative = 30 * u**2 * (1 - u)**2 / duration
            self.step(previous + blend * (arm - previous), derivative * (arm - previous), 0.0)
            if not self.bilateral_contact(kind):
                self.command_arm = self.data.qpos[self.arm_pos].copy()
                return False
        self.command_arm = arm
        return True

    def gripper_path_has_contact(self, waypoints, *, releasing=None):
        data = self.kinematics
        data.qpos[:] = self.data.qpos
        data.mocap_pos[:] = self.data.mocap_pos
        data.mocap_quat[:] = self.data.mocap_quat
        data.qvel[:] = 0
        allowed = self.object_geoms.get(releasing)
        for (start, aperture), (end, opening) in zip(waypoints, waypoints[1:]):
            for ratio in np.linspace(0, 1, 7):
                data.qpos[self.arm_pos] = start + ratio * (end - start)
                spread = aperture + ratio * (opening - aperture)
                data.qpos[self.left.qposadr[0]] = spread
                data.qpos[self.right.qposadr[0]] = -spread
                mujoco.mj_fwdPosition(self.model, data)
                for contact in data.contact[:data.ncon]:
                    pair = {contact.geom1, contact.geom2}
                    if allowed in pair and pair & self.fingers:
                        continue
                    if pair & self.robot_geoms and contact.dist < -1e-5:
                        return True
        return False

    def retreat_after_place(self):
        tool = self.data.site_xmat[self.site].reshape(3, 3).copy()
        start = self.data.qpos[self.arm_pos].copy()
        point = self.data.site_xpos[self.site].copy()
        aperture = self.command_grip
        waypoints = [(start, aperture)]
        for height in (0.014, 0.030, 0.050):
            end = self.solve(point + [0, 0, height], tool, waypoints[-1][0])
            if end is None:
                return False
            waypoints.append((end, aperture))
        waypoints.append((waypoints[-1][0], OPEN))
        if self.gripper_path_has_contact(waypoints):
            return False
        for arm, opening in waypoints[1:]:
            self.move(arm, opening, 0.25)
        return True

    def verify_goal(self, goal):
        self.hold(0.25)
        final = []
        # Earlier placements in a multi-leg relocation are checked by their own steps.
        final_destinations = {target["object_id"]: target for target in goal["relocations"]}
        for desired in final_destinations.values():
            kind = desired["object_id"]
            observation = self.observe(kind)
            yaw = math.degrees(observation.yaw)
            yaw_error = abs(math.degrees(angle_error(
                observation.yaw, math.radians(desired.get("yaw_deg", yaw)))))
            xy_error = self.position_error(kind, desired["destination"])
            supported = self.is_supported(kind)
            released = self.is_released(kind)
            final.append({"object_id": kind, "xyz_m": observation.position.tolist(),
                          "xy_error_m": xy_error, "yaw_error_deg": yaw_error,
                          "released": released, "supported": supported,
                          "success": released and supported and xy_error < 0.015 and yaw_error < 12})
        return Outcome(all(row["success"] for row in final), {"final_objects": final})
