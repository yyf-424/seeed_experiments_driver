"""Execute oriented grasps, payload moves and withdrawals in MuJoCo."""

from dataclasses import dataclass
from math import atan2, ceil, radians

import numpy as np
from scipy.spatial.transform import Rotation

from b601_execution_types import HeldPath, MotionOutcome as Outcome, PlanRejected, angle_error
from llm_memory_grasp_sim import GraspPlan, GraspRecipe, HOME, OBJECTS, OPEN, tool_rotation

from .exploration import ExploratorySimulation
from .rotation import RotationPlan, execute_fixed_tcp, fixed_tcp_plan, rotate_base


@dataclass(frozen=True)
class OrientedGrasp:
    setup_joints: np.ndarray
    rotation: RotationPlan
    directional_approach: tuple
    grasp: GraspPlan
    profile: str



class OrientedSimulation(ExploratorySimulation):
    def reset_objects(self, objects, arm_start=HOME):
        self.oriented_payload = False
        super().reset_objects(objects, arm_start)

    def plan_grasp(self, step, recipe, following):
        if "tcp_profile" not in recipe:
            return super().plan_grasp(step, recipe, following)
        if not self.is_supported(step.object_id):
            raise PlanRejected("grasp target is not supported by the workspace")
        observation = self.observe(step.object_id)
        p = observation.position + [0., 0., recipe["contact_elevation_m"]]
        yaw = observation.yaw if recipe["object_yaw"] else radians(recipe["base_yaw_deg"])
        start_orientation = tool_rotation(yaw)
        goal_orientation = rotate_base(start_orientation, recipe["axis"], recipe["angle_deg"])
        forward = goal_orientation[:, 0]
        lead = p - recipe["approach_m"] * forward
        lift = p + [0., 0., recipe["lift_m"]]
        start = self.data.qpos[self.arm_pos].copy()
        seed = start.copy()
        seed[0] = atan2(p[1], p[0])
        raised = lead.copy()
        raised[2] = max(lead[2], p[2] + .09)
        alternate = (raised + np.array([.32, 0., .15])) / 2
        for anchor in (raised, alternate):
            self.kinematics.qpos[:] = self.data.qpos
            setup = self.solve(anchor, start_orientation, seed)
            if setup is None:
                setup = self.solve(anchor, start_orientation, HOME)
            if setup is None:
                continue
            try:
                turn = fixed_tcp_plan(self, anchor, start_orientation, setup, recipe["axis"], recipe["angle_deg"])
            except PlanRejected:
                continue
            paths = []
            joints = turn.joints[-1]
            for a, b, count in ((anchor, lead, 3), (lead, p, 4), (p, lift, 4)):
                path = self.solve_fixed_orientation(a, b, goal_orientation, joints, count)
                if not path:
                    break
                paths.append(path)
                joints = path[-1]
            if len(paths) != 3:
                continue
            approach, descent, retreat = paths
            if self.path_has_contact((start, setup, *turn.joints[1:], *approach, *descent, *retreat)):
                continue
            basic = GraspRecipe(recipe["yaw_offset_deg"], recipe["approach_m"], recipe["lift_m"])
            command = GraspPlan(basic, float(np.degrees(yaw)), approach[-1], tuple(descent), tuple(retreat), 0.)
            return OrientedGrasp(setup, turn, tuple(approach), command, recipe["tcp_profile"])
        raise PlanRejected("orientation, stationary rotation or directional approach failed")

    def solve_fixed_orientation(self, origin, target, orientation, seed, count):
        result = []
        for point in np.linspace(origin, target, count + 1)[1:]:
            seed = self.solve(point, orientation, seed)
            if seed is None:
                return []
            result.append(seed)
        return result

    def execute_grasp(self, step, plan):
        self.oriented_payload = isinstance(plan, OrientedGrasp)
        if not self.oriented_payload:
            return super().execute_grasp(step, plan)
        self.active_recipe = None
        self.move(plan.setup_joints, OPEN, 1.)
        self.hold(.25)
        rotation = execute_fixed_tcp(self, plan.rotation)
        for waypoint in plan.directional_approach[:-1]:
            self.move(waypoint, OPEN, .30)
        evidence = self.execute(plan.grasp, step.object_id)
        return Outcome(evidence.pop("success"), {
            **evidence, "tcp_rotation": rotation, "tcp_profile": plan.profile,
        })

    def plan_held(self, step, recipe):
        if not self.oriented_payload:
            return super().plan_held(step, recipe)
        kind = step.object_id
        observed = self.observe(kind)
        target = observed.position.copy()
        target_yaw = observed.yaw
        if "xy" in step.parameters:
            target[:2] = step.parameters["xy"]
        if step.action == "orient":
            target_yaw = radians(step.parameters["yaw_deg"])
        if step.action == "place":
            target[2] = OBJECTS[kind].size[-1] + recipe["release_gap_m"]
        elif step.action in ("carry", "inspect"):
            target[2] = max(target[2], OBJECTS[kind].size[-1] + recipe["clearance_m"])
        return self.plan_payload_pose(observed, target, target_yaw, spacing_m=recipe["spacing_m"],
                                      release_opening_m=recipe.get("release_opening_m", 0.))

    def plan_payload_pose(self, observed, target, target_yaw, *, spacing_m, release_opening_m=0.):
        held = self.held_object(observed.kind)
        start = self.data.qpos[self.arm_pos].copy()
        posture = self.data.site_xmat[self.site].reshape(3, 3).copy()
        yaw_step = angle_error(target_yaw, observed.yaw)
        n = max(1, ceil(np.linalg.norm(target - observed.position) / spacing_m),
                ceil(abs(yaw_step) / radians(12)))
        joints, seed = [], start
        self.kinematics.qpos[:] = self.data.qpos
        for ratio in np.linspace(0, 1, n + 1)[1:]:
            desired = (1-ratio)*observed.position + ratio*target
            tool = Rotation.from_rotvec([0., 0., yaw_step*ratio]).as_matrix() @ posture
            seed = self.solve(desired-tool @ held.offset, tool, seed)
            if seed is None:
                raise PlanRejected("no IK solution for oriented payload trajectory")
            joints.append(seed)
        self.path_with_payload(start, joints, held)
        return HeldPath(tuple(joints), target, target_yaw, release_opening_m)

    def retreat_after_place(self):
        if not self.oriented_payload:
            return super().retreat_after_place()
        tool = self.data.site_xmat[self.site].reshape(3, 3).copy()
        point = self.data.site_xpos[self.site].copy()
        start = self.data.qpos[self.arm_pos].copy()
        exit_point = point - tool[:, 0]*.050
        joints = self.solve_fixed_orientation(point, exit_point, tool, start, 3)
        if not joints:
            return False
        aperture = self.command_grip
        waypoints = [(position, aperture) for position in (start, *joints)] + [(joints[-1], OPEN)]
        if self.gripper_path_has_contact(waypoints):
            return False
        for position, spread in waypoints[1:]:
            self.move(position, spread, .25)
        return True
