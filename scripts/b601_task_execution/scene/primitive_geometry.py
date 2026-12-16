"""Plan temporary grasp and carry primitives from the current geometry."""
from dataclasses import dataclass
from itertools import product
from math import atan2, ceil, degrees, radians

import numpy as np

from b601_execution_types import HeldPath, PlanRejected
from .rotation import fixed_tcp_plan, rotate_base
from .oriented import OrientedGrasp
from llm_memory_grasp_sim import GraspPlan, HOME, OBJECTS, tool_rotation


@dataclass(frozen=True)
class Pick:
    yaw_reference: str
    yaw_offset_deg: int
    rotation_axis: str
    rotation_deg: int
    contact_shift_m: float
    approach_m: float = .040
    lift_m: float = .044

    def yaw(self, observation, destination):
        x, y, _ = observation.position
        bases = {"object": observation.yaw, "base_to_object": atan2(y, x),
                 "object_to_goal": atan2(destination[1] - y, destination[0] - x)}
        return bases[self.yaw_reference] + radians(self.yaw_offset_deg)


@dataclass(frozen=True)
class Carry:
    detour_m: float
    extra_height_m: float


CARRIES = (Carry(0., 0.), Carry(.065, .025), Carry(-.065, .025), Carry(0., .055))
PLACEMENTS = (
    {"opening_m": .010, "gap_m": .006}, {"opening_m": .016, "gap_m": .006},
    {"opening_m": .022, "gap_m": .006}, {"opening_m": .016, "gap_m": .003},
)
TILTS = (("z", 12), ("x", 18), ("x", -18), ("y", 18), ("y", -18),
         ("x", 34), ("y", -34), ("x", -34), ("y", 34))


def generate_picks():
    headings = tuple(product((0, 90, -90, 180, 25, -25),
                             ("object", "base_to_object", "object_to_goal")))
    for variants, tilts, shifts in (
        (headings[:12], TILTS[:5], (0.,)),
        (headings[:12], TILTS[5:], (0.,)),
        (headings[::2], TILTS[:5], (.008, -.008)),
    ):
        for (yaw_offset, reference), (axis, angle), shift in product(variants, tilts, shifts):
            yield Pick(reference, yaw_offset, axis, angle, shift)


def pick_geometry(observation, destination, pick):
    yaw = pick.yaw(observation, destination)
    axis, angle = pick.rotation_axis, pick.rotation_deg
    position = observation.position + np.array([-np.sin(yaw), np.cos(yaw), 0.]) * pick.contact_shift_m
    initial = tool_rotation(yaw - radians(angle) if axis == "z" else yaw)
    if axis != "z":
        position[2] += .012 if abs(angle) < 30 else .019
    orientation = rotate_base(initial, axis, angle)
    pre = position - pick.approach_m * orientation[:, 0]
    lifted = position + [0., 0., pick.lift_m]
    return yaw, initial, orientation, pre, position, lifted


def plan_pick(sim, observation, destination, pick):
    yaw, initial, orientation, pre, position, lifted = pick_geometry(observation, destination, pick)
    axis, angle = pick.rotation_axis, pick.rotation_deg
    sim.kinematics.qpos[:] = sim.data.qpos
    current = sim.data.qpos[sim.arm_pos].copy()
    radial = current.copy()
    radial[0] = atan2(position[1], position[0])
    contact = sim.solve(position, orientation, radial)
    if contact is None:
        contact = sim.solve(position, orientation, HOME)
    if contact is None:
        raise PlanRejected("contact IK")
    reverse = sim.solve_fixed_orientation(position, pre, orientation, contact, 4)
    lift = sim.solve_fixed_orientation(position, lifted, orientation, contact, 4)
    if not reverse or not lift:
        raise PlanRejected("approach or lift IK")
    descent = (*reversed(reverse[:-1]), contact)
    pre_joints = reverse[-1]
    if sim.path_has_contact((pre_joints, *descent, *lift)):
        raise PlanRejected("approach or lift collision")
    # The shared executor reads lift_m from the plan parameters to check the lift.
    grasp = GraspPlan(pick, degrees(yaw), pre_joints, descent, tuple(lift), 0.)
    staging = pre.copy()
    staging[:2] = .82 * staging[:2] + .18 * np.array([.31, 0.])
    staging[2] += .045
    setup = sim.solve(staging, initial, radial)
    if setup is not None:
        try:
            rotation = fixed_tcp_plan(sim, staging, initial, setup, axis, angle)
        except PlanRejected:
            rotation = None
        if rotation is not None:
            approach = sim.solve_fixed_orientation(staging, pre, orientation, rotation.joints[-1], 4)
            if approach and np.linalg.norm(approach[-1] - pre_joints) < .12:
                if not sim.path_has_contact((current, setup, *rotation.joints[1:], *approach,
                                             pre_joints, *descent, *lift)):
                    return OrientedGrasp(setup, rotation, (*approach, pre_joints), grasp, "composed")
    if sim.path_has_contact((current, pre_joints)):
        raise PlanRejected("approach connector collision")
    return grasp


def carry_geometry(observation, step, carry, clearance_m):
    origin = observation.position
    target = np.r_[step.parameters["xy"], max(origin[2], OBJECTS[step.object_id].size[-1] + clearance_m)]
    delta = target[:2] - origin[:2]
    midpoint = (origin + target) / 2
    distance = np.linalg.norm(delta)
    if distance:
        midpoint[:2] += carry.detour_m * np.array([-delta[1], delta[0]]) / distance
    midpoint[2] = max(origin[2], target[2]) + carry.extra_height_m
    return (midpoint, target) if carry.detour_m or carry.extra_height_m else (target,)


def plan_carry(sim, step, carry, *, clearance_m=.05, spacing_m=.022):
    observation = sim.observe(step.object_id)
    held = sim.held_object(step.object_id)
    tool = sim.data.site_xmat[sim.site].reshape(3, 3).copy()
    knots = carry_geometry(observation, step, carry, clearance_m)
    target = knots[-1]
    start = sim.data.qpos[sim.arm_pos].copy()
    sim.kinematics.qpos[:] = sim.data.qpos
    joints, previous = [], observation.position
    tcp_offset = tool @ held.offset
    for point in knots:
        segment = sim.solve_fixed_orientation(previous - tcp_offset, point - tcp_offset, tool,
                                              joints[-1] if joints else start,
                                              max(1, ceil(np.linalg.norm(point - previous) / spacing_m)))
        if not segment:
            raise PlanRejected("primitive carry IK")
        joints.extend(segment)
        previous = point
    sim.path_with_payload(start, joints, held)
    return HeldPath(tuple(joints), target, observation.yaw, 0.)


def plan_release(sim, step, *, opening_m, gap_m):
    observation = sim.observe(step.object_id)
    target = np.r_[step.parameters["xy"], OBJECTS[step.object_id].size[-1] + gap_m]
    return sim.plan_payload_pose(observation, target, observation.yaw, spacing_m=.012,
                                 release_opening_m=opening_m)
