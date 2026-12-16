"""Rigid TCP orientations and fixed-position rotations about base-frame axes."""
from dataclasses import dataclass
from math import ceil, radians

import numpy as np
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation

from b601_execution_types import PlanRejected
from llm_memory_grasp_sim import tool_rotation


AXES = {name: np.eye(3)[i] for i, name in enumerate(("x", "y", "z"))}
# The starting closing axis is parallel to the tilt axis for side grasps.
STANDARD = {
    "-z": ("z", 0, 0), "+z": ("x", 180, 90),
    "+x": ("y", -90, 0), "-x": ("y", 90, 0),
    "+y": ("x", 90, 90), "-y": ("x", -90, 90),
}
TILTS = {
    "tilt+x": ("y", -35, 0), "tilt-x": ("y", 35, 0),
    "tilt+y": ("x", 35, 90), "tilt-y": ("x", -35, 90),
    "lean+x": ("y", -15, 0), "lean-x": ("y", 15, 0),
    "lean+y": ("x", 15, 90), "lean-y": ("x", -15, 90),
}
PROFILES = {**STANDARD, **TILTS}


def rotate_base(orientation, axis, degrees):
    return Rotation.from_rotvec(AXES[axis] * radians(degrees)).as_matrix() @ orientation


def profile_rotation(profile):
    axis, angle, closing_yaw = PROFILES[profile]
    return rotate_base(tool_rotation(radians(closing_yaw)), axis, angle)


@dataclass(frozen=True)
class RotationPlan:
    axis: str
    angle_deg: float
    tcp: np.ndarray
    orientation: np.ndarray
    joints: tuple


def fixed_tcp_plan(session, tcp, orientation, start, axis, degrees):
    count = max(1, ceil(abs(degrees) / 4))
    joints = [start.copy()]
    for angle in np.linspace(0, degrees, count + 1)[1:]:
        seed = session.solve(tcp, rotate_base(orientation, axis, angle), joints[-1])
        if seed is None:
            raise PlanRejected(f"fixed TCP {axis} rotation has no IK")
        joints.append(seed)
    if session.path_has_contact(joints):
        raise PlanRejected(f"fixed TCP {axis} rotation has a sampled collision")
    return RotationPlan(axis, float(degrees), np.array(tcp), rotate_base(orientation, axis, degrees), tuple(joints))


def execute_fixed_tcp(session, plan):
    """Follow the stationary Cartesian reference with the existing joint servo."""
    initial = session.data.site_xpos[session.site].copy()
    curve = CubicSpline(np.linspace(0, 1, len(plan.joints)), np.asarray(plan.joints), axis=0)
    velocity = curve.derivative()
    interval = session.model.opt.timestep
    count = ceil(max(.5, abs(plan.angle_deg) * .11) / interval)
    peak = 0.
    for k in range(1, count + 1):
        u = k / count
        t = u**3 * (10 - 15*u + 6*u*u)
        rate = 30*u*u*(1-u)**2 / (count*interval)
        session.step(curve(t), velocity(t)*rate, session.command_grip)
        peak = max(peak, float(np.linalg.norm(session.data.site_xpos[session.site] - initial)))
    session.command_arm = plan.joints[-1].copy()
    session.hold(.20)
    final = session.data.site_xpos[session.site]
    posture = session.data.site_xmat[session.site].reshape(3, 3)
    angle = Rotation.from_matrix(plan.orientation @ posture.T).magnitude()
    translation = float(np.linalg.norm(final - initial))
    return {"axis": plan.axis, "angle_deg": plan.angle_deg, "peak_tcp_drift_mm": 1000*max(peak, translation),
            "final_tcp_drift_mm": 1000*translation, "final_orientation_error_deg": float(np.degrees(angle))}
