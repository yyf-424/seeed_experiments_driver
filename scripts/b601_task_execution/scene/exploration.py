"""Offset grasp and carry preparation in the B601 scene."""

from dataclasses import dataclass
from functools import partial
from math import atan2, radians

import numpy as np

from b601_execution_types import HeldPath, PlanRejected
from llm_memory_grasp_sim import GraspPlan, GraspRecipe, HOME, OBJECTS, tool_rotation

from .payload import CompositionSimulation


@dataclass(frozen=True)
class ExploredGrasp:
    plan: GraspPlan
    parameters: dict | None



def world_shift(x_mm, y_mm, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c*x_mm - s*y_mm, s*x_mm + c*y_mm, 0.]) / 1000



class ExploratorySimulation(CompositionSimulation):
    def reset_objects(self, objects, arm_start=HOME):
        self.active_recipe = None
        super().reset_objects(objects, arm_start)

    def plan_grasp(self, step, recipe, following):
        if "exploration" not in recipe:
            return ExploredGrasp(super().plan_grasp(step, recipe, following), None)
        if not self.is_supported(step.object_id):
            raise PlanRejected("grasp target is not supported by the workspace")
        observation = self.observe(step.object_id)
        offset = world_shift(recipe["contact_x_mm"], recipe["contact_y_mm"], observation.yaw)
        lead = world_shift(recipe["approach_x_mm"], recipe["approach_y_mm"], observation.yaw)
        base = GraspRecipe(recipe["yaw_offset_deg"], recipe["approach_m"], recipe["lift_m"])
        if not (offset.any() or lead.any()):
            plan = self.plan(observation, base)
        else:
            plan = self.plan_offset(observation, base, offset, lead)
        if plan is None:
            raise PlanRejected("grasp IK or sampled collision check failed")
        self.preview_grasp_exit(step, plan, following, contact_offset=offset,
                                carry_route=partial(self.carry_route, recipe))
        return ExploredGrasp(plan, recipe)

    def plan_offset(self, observation, recipe, offset, lead):
        center = observation.position + offset
        pre = center + lead + [0, 0, recipe.approach_m]
        lift_to = center + [0, 0, recipe.lift_m]
        yaw = observation.yaw + radians(recipe.yaw_offset_deg)
        rotation = tool_rotation(yaw)
        current = self.data.qpos[self.arm_pos].copy()
        seed = current.copy()
        seed[0] = atan2(center[1], center[0])
        self.kinematics.qpos[:] = self.data.qpos
        approach = self.solve(pre, rotation, seed)
        if approach is None:
            approach = self.solve(pre, rotation, HOME)
        if approach is None:
            return None
        joints = approach
        descent, lift = [], []
        for start, target, route in ((pre, center, descent), (center, lift_to, lift)):
            for point in np.linspace(start, target, 5)[1:]:
                joints = self.solve(point, rotation, joints)
                if joints is None:
                    return None
                route.append(joints)
        waypoints = (current, approach, *descent, *lift)
        if self.path_has_contact(waypoints):
            return None
        travel = sum(np.linalg.norm(after - before) for before, after in zip(waypoints, waypoints[1:]))
        width = OBJECTS[observation.kind].grip_width(radians(recipe.yaw_offset_deg))
        return GraspPlan(recipe, float(np.degrees(yaw)), approach, tuple(descent), tuple(lift), travel + 8 * width)

    def execute_grasp(self, step, grasp):
        self.active_recipe = grasp.parameters
        return super().execute_grasp(step, grasp.plan)

    def carry_route(self, recipe, held, start, origin, yaw, target, spacing):
        target = target.copy()
        target[2] = max(target[2], OBJECTS[held.kind].size[-1] + recipe["carry_clearance_mm"] / 1000)
        travel = target[:2] - origin[:2]
        length = np.linalg.norm(travel)
        bend = recipe["detour_mm"] / 1000
        if not bend or length <= 1e-9:
            return self.solve_payload_waypoints(held, start, origin, yaw, target, yaw, spacing), target
        waypoint = (origin + target) / 2
        waypoint[:2] += np.array([-travel[1], travel[0]]) / length * bend
        waypoint[2] = target[2]
        first = self.solve_payload_waypoints(held, start, origin, yaw, waypoint, yaw, spacing)
        second = self.solve_payload_waypoints(held, first[-1], waypoint, yaw, target, yaw, spacing)
        return first + second, target

    def plan_held(self, step, recipe):
        active = self.active_recipe
        if active is None:
            return super().plan_held(step, recipe)
        if step.action == "place":
            return super().plan_held(step, {**recipe, "release_opening_m": active["release_opening_mm"] / 1000})
        if step.action != "carry":
            return super().plan_held(step, recipe)
        held = self.held_object(step.object_id)
        observation = self.observe(step.object_id)
        start = self.data.qpos[self.arm_pos].copy()
        target = observation.position.copy()
        target[:2] = step.parameters["xy"]
        joints, target = self.carry_route(active, held, start, observation.position, observation.yaw,
                                          target, recipe["spacing_m"])
        self.path_with_payload(start, joints, held)
        return HeldPath(joints, target, observation.yaw, 0.)
