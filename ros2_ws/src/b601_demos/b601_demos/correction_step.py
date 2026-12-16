"""Local TCP increment in base_link about the measured TCP, with fixed opening."""
from copy import deepcopy
from math import ceil

import numpy as np
from scipy.spatial.transform import Rotation
from moveit_msgs.srv import GetStateValidity

from .tcp_step import TcpStep
from .tcp_motion import Segment, xyz, orientation
from .trajectory_utils import check_limits, make_trajectory


def checked_step(step, start, planner, validity, call, *, fk, speed, margin, floor_z,
                 vertical=False, sweep=None, reach=0.):
    delta, turn = np.asarray(step.xyz_m, float), np.asarray(step.rotvec_rad, float)
    if (delta.shape != (3,) or turn.shape != (3,) or not np.isfinite([delta, turn]).all()
            or step.aperture_m is not None):
        raise ValueError("invalid_tcp_step")
    length, angle = np.linalg.norm(delta), np.linalg.norm(turn)
    if angle and (not sweep or not np.isfinite(reach) or reach <= 0):
        raise ValueError("missing_tool_sweep")
    travel = max(length, angle*reach)
    if not travel:
        raise ValueError("invalid_translation")
    origin = planner.fk_pose(start)
    base = np.asarray(xyz(origin))
    axes = Rotation.from_quat(orientation(origin)).as_matrix()
    grip = start[planner.gripper]
    current, previous = dict(start), base
    rows, times, path = [[current[j] for j in planner.joints]], [0.], [(base, axes, 2*grip)]
    # Sample the translation and the arc at the tool's outer radius.
    samples = ceil(travel/.004)
    for index in range(1, samples+1):
        fraction = index/samples
        target = base + delta*fraction
        target_axes = Rotation.from_rotvec(turn*fraction).as_matrix() @ axes
        goal = deepcopy(origin)
        goal.position.x, goal.position.y, goal.position.z = map(float, target)
        quat = goal.orientation
        quat.x, quat.y, quat.z, quat.w = map(float, Rotation.from_matrix(target_axes).as_quat())
        segment = Segment("judge", 0., goal, planner.short_path(planner.robot_state(current), goal, current, index))
        delay, end = next(planner.targets(segment, grip))
        end[planner.gripper] = grip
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
        if (length and displacement @ delta <= 0) or np.linalg.norm(position-target) > margin:
            raise ValueError("unverified_primitive_response")
        if angle:
            rotation_error = Rotation.from_matrix(target_axes @ wrist.T).magnitude()
            increment = Rotation.from_matrix(wrist @ path[-3][1].T).as_rotvec()
            if rotation_error*reach > margin or increment @ turn <= 0:
                raise ValueError("unverified_wrist_response")
        rows.append([end[j] for j in planner.joints])
        times.append(times[-1]+max(delay, np.linalg.norm(displacement)/speed, travel/samples/speed))
        current, previous = end, position
    if sweep:
        sweep(path)
    actual = TcpStep.between(path[0], path[-1])
    return make_trajectory(planner.joints, rows, times), actual


def checked_translation(step, *args, **kwargs):
    """Keep the translation-only interface for existing callers."""
    if any(step.rotvec_rad):
        raise ValueError("invalid_translation")
    trajectory, actual = checked_step(step, *args, **kwargs)
    return trajectory, np.asarray(actual.xyz_m)
