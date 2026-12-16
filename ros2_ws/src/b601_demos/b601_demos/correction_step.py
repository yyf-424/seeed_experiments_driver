"""Lower-layer TCP displacement primitive, seeded from paired joints.

Use local collision-aware IK and the existing trajectory transport. Never ask
for a route, change orientation, resubmit a partial path, or command a jaw.
"""
from copy import deepcopy
from math import ceil

import numpy as np
from scipy.spatial.transform import Rotation
from moveit_msgs.srv import GetStateValidity

from .tcp_motion import Segment, xyz, orientation
from .trajectory_utils import check_limits, make_trajectory


def checked_translation(step, start, planner, validity, call, *, fk, speed, margin, floor_z,
                        vertical=False, sweep=None):
    delta = np.asarray(step.xyz_m, float)
    length = np.linalg.norm(delta)
    if (not np.isfinite(length) or not length or any(step.rotvec_rad) or step.aperture_m is not None):
        raise ValueError("invalid_translation")
    origin = planner.fk_pose(start)
    base = np.asarray(xyz(origin))
    axes = Rotation.from_quat(orientation(origin)).as_matrix()
    grip = start[planner.gripper]
    current, previous = dict(start), base
    rows, times, path = [[current[j] for j in planner.joints]], [0.], [(base, axes, 2*grip)]
    # Use the same 4 mm spatial sampling as in-place Cartesian motion.
    samples = ceil(length/.004)
    for index in range(1, samples+1):
        target = base + delta * (index/samples)
        goal = deepcopy(origin)
        goal.position.x, goal.position.y, goal.position.z = map(float, target)
        segment = Segment("judge", 0., goal, planner.short_path(planner.robot_state(current), goal, current, index))
        delay, end = next(planner.targets(segment, grip))
        end[planner.gripper] = grip
        # Check intermediate joint interpolation too, including the actual tool envelope.
        for fraction in (.5, 1.):
            q = {j: current[j]+fraction*(end[j]-current[j]) for j in planner.joints}
            q[planner.mimic] = -grip
            if check_limits(planner.joints, [q[j] for j in planner.joints]):
                raise ValueError("joint_limits")
            request = GetStateValidity.Request(robot_state=planner.robot_state(q))
            if not call(validity, request).valid:
                raise ValueError("primitive_collision")
            position, wrist = fk(q)
            if (not np.isfinite(position).all() or not np.isfinite(wrist).all()
                    or position[2]-abs(wrist[2, 1])*grip <= floor_z+margin):
                raise ValueError("insufficient_table_clearance")
            if vertical and np.linalg.norm(position[:2]-base[:2]) > margin:
                raise ValueError("nonvertical_path")
            path.append((position, wrist, 2*grip))
        displacement = position-previous
        if displacement @ delta <= 0 or np.linalg.norm(position-target) > margin:
            raise ValueError("unverified_primitive_response")
        rows.append([end[j] for j in planner.joints])
        times.append(times[-1]+max(delay, np.linalg.norm(displacement)/speed, length/samples/speed))
        current, previous = end, position
    if sweep:
        sweep(path)
    return make_trajectory(planner.joints, rows, times), previous-base
