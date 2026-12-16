"""B601 MuJoCo grasp fixture with free objects and contact-based verification."""

from dataclasses import dataclass
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


MODEL = Path(__file__).resolve().parents[1] / "ros2_ws/src/b601_mujoco/models/b601_arm_physical.xml"
ARM = tuple(f"joint{i}" for i in range(1, 7))
HOME = (0.0, -0.68, -1.18, 0.0, 0.15, 0.0)
OPEN = 0.042
APPROACH_M = 0.060
LIFT_M = 0.050


@dataclass(frozen=True)
class ObjectSpec:
    geometry: str
    size: tuple
    mass: float
    rgba: str

    def grip_width(self, yaw):
        if self.geometry == "cylinder":
            return 2 * self.size[0]
        return 2 * (abs(math.cos(yaw)) * self.size[0] + abs(math.sin(yaw)) * self.size[1])


OBJECTS = {
    "block": ObjectSpec("box", (0.019, 0.024, 0.030), 0.060, "0.90 0.27 0.17 1"),
    "cylinder": ObjectSpec("cylinder", (0.019, 0.028), 0.050, "0.12 0.62 0.85 1"),
    "long_box": ObjectSpec("box", (0.028, 0.014, 0.026), 0.045, "0.10 0.76 0.46 1"),
}


@dataclass(frozen=True)
class Scene:
    name: str
    object_kind: str
    xy: tuple
    yaw_deg: float
    arm_start: tuple = HOME


@dataclass(frozen=True)
class Observation:
    kind: str
    position: np.ndarray
    yaw: float


@dataclass(frozen=True)
class GraspRecipe:
    yaw_offset_deg: int
    approach_m: float = APPROACH_M
    lift_m: float = LIFT_M


@dataclass(frozen=True)
class GraspPlan:
    recipe: GraspRecipe
    world_yaw_deg: float
    approach: np.ndarray
    descent: tuple
    lift: tuple
    score: float


def make_model(scene_bodies=()):
    root = ET.parse(MODEL).getroot()
    wrist = root.find(".//body[@name='end_link']")
    ET.SubElement(wrist, "site", name="grasp_center", pos="-0.023 0 0", size="0.003")
    # Couple the original fingers mechanically. The objects retain all six free DOFs.
    equality = ET.SubElement(root, "equality")
    ET.SubElement(equality, "joint", joint1="finger_right", joint2="finger_left",
                  polycoef="0 -1 0 0 0", solref="0.004 1")
    world = root.find("worldbody")
    world.extend(scene_bodies)
    for index, (kind, spec) in enumerate(OBJECTS.items()):
        body = ET.SubElement(world, "body", name=f"object_{kind}",
                             pos=f"0.75 {0.32 + 0.12 * index} {spec.size[-1]}")
        ET.SubElement(body, "freejoint", name=f"free_{kind}")
        ET.SubElement(body, "geom", name=f"geom_{kind}", type=spec.geometry,
                      size=" ".join(map(str, spec.size)), mass=str(spec.mass), rgba=spec.rgba,
                      friction="1.0 0.01 0.001", condim="4")
    return mujoco.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))


def tool_rotation(yaw):
    forward = np.array([0.0, 0.0, -1.0])
    closing = np.array([math.cos(yaw), math.sin(yaw), 0.0])
    return np.column_stack((forward, closing, np.cross(forward, closing)))


class GraspSimulation:
    def __init__(self, *, feedback_noise_rad=0.0, command_noise_rad=0.0, arm_update_hz=0, model=None):
        self.model = make_model() if model is None else model
        self.data = mujoco.MjData(self.model)
        self.kinematics = mujoco.MjData(self.model)
        self.arm_pos = np.array([self.model.joint(name).qposadr[0] for name in ARM])
        self.arm_vel = np.array([self.model.joint(name).dofadr[0] for name in ARM])
        self.arm_motor = np.array([self.model.actuator(f"{name}_motor").id for name in ARM])
        self.bounds = np.array([self.model.joint(name).range for name in ARM]).T
        self.left = self.model.joint("finger_left")
        self.right = self.model.joint("finger_right")
        self.gripper_motor = self.model.actuator("finger_left_motor").id
        self.site = self.model.site("grasp_center").id
        self.object_geoms = {kind: self.model.geom(f"geom_{kind}").id for kind in OBJECTS}
        self.robot_geoms = set(range(self.model.ngeom)) - set(self.object_geoms.values()) - {
            self.model.geom("floor").id,
        }
        self.fingers = {self.model.geom(f"finger_{side}_link_geom").id for side in ("left", "right")}
        self.kp = np.array([120, 135, 155, 100, 75, 40])
        self.kd = np.array([12, 17, 12, 8, 6, 4])
        self.feedback_noise_rad = feedback_noise_rad
        self.command_noise_rad = command_noise_rad
        self.feedback_error = 0.0
        self.arm_update_steps = round(1 / (arm_update_hz * self.model.opt.timestep)) if arm_update_hz else 1
        if self.arm_update_steps < 1 or (arm_update_hz and not math.isclose(
                self.arm_update_steps * self.model.opt.timestep, 1 / arm_update_hz)):
            raise ValueError("Arm update period must be a whole number of physics steps")

    def reset(self, scene, *, noise_seed=None, support_height=0.):
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.arm_pos] = scene.arm_start
        self.data.qpos[self.left.qposadr[0]] = OPEN
        self.data.qpos[self.right.qposadr[0]] = -OPEN
        address = self.model.joint(f"free_{scene.object_kind}").qposadr[0]
        half_yaw = math.radians(scene.yaw_deg) / 2
        height = OBJECTS[scene.object_kind].size[-1] + support_height
        self.data.qpos[address:address + 7] = (*scene.xy, height, math.cos(half_yaw), 0, 0,
                                                math.sin(half_yaw))
        mujoco.mj_forward(self.model, self.data)
        self.physics_steps = 0
        self.sampled_arm_position = self.data.qpos[self.arm_pos] if self.arm_update_steps > 1 else None
        if self.feedback_noise_rad or self.command_noise_rad:
            feedback_seed, command_seed = np.random.SeedSequence(noise_seed).spawn(2)
            self.feedback_rng = np.random.default_rng(feedback_seed)
            self.command_rng = np.random.default_rng(command_seed)
        if self.feedback_noise_rad or self.arm_update_steps > 1:
            self.feedback_kinematics = mujoco.MjData(self.model)
        if self.feedback_noise_rad:
            self.sample_joint_feedback()
        self.command_arm = np.asarray(scene.arm_start)
        self.command_grip = OPEN
        self.hold(0.12)

    def observe(self, kind):
        body = self.data.body(f"object_{kind}")
        matrix = body.xmat.reshape(3, 3)
        return Observation(kind, body.xpos.copy(), math.atan2(matrix[1, 0], matrix[0, 0]))

    def sample_joint_feedback(self):
        self.feedback_error = self.feedback_rng.normal(0.0, self.feedback_noise_rad, len(ARM))

    def joint_position_feedback(self):
        arm_position = self.data.qpos[self.arm_pos] if self.sampled_arm_position is None else self.sampled_arm_position
        if self.feedback_noise_rad:
            arm_position = arm_position + self.feedback_error
        return arm_position

    def tcp_position_feedback(self):
        if not self.feedback_noise_rad and self.arm_update_steps == 1:
            return self.data.site_xpos[self.site].copy()
        feedback = self.feedback_kinematics
        feedback.qpos[:] = self.data.qpos
        feedback.qpos[self.arm_pos] = self.joint_position_feedback()
        mujoco.mj_kinematics(self.model, feedback)
        return feedback.site_xpos[self.site].copy()

    def solve(self, xyz, orientation, seed):
        data = self.kinematics

        def residual(joints):
            data.qpos[self.arm_pos] = joints
            mujoco.mj_kinematics(self.model, data)
            actual_rotation = data.site_xmat[self.site].reshape(3, 3)
            angle = Rotation.from_matrix(orientation @ actual_rotation.T).as_rotvec()
            return np.r_[data.site_xpos[self.site] - xyz, 0.10 * angle]

        solution = least_squares(residual, np.clip(seed, *self.bounds), bounds=self.bounds,
                                 max_nfev=50, ftol=1e-7, xtol=1e-7, gtol=1e-7)
        error = residual(solution.x)
        if np.linalg.norm(error[:3]) <= 0.001 and np.linalg.norm(error[3:]) <= 0.001:
            return solution.x
        return None

    def path_has_contact(self, waypoints):
        data = self.kinematics
        data.qpos[:] = self.data.qpos
        data.qvel[:] = 0
        data.qpos[self.left.qposadr[0]] = OPEN
        data.qpos[self.right.qposadr[0]] = -OPEN
        for start, end in zip(waypoints, waypoints[1:]):
            for joints in np.linspace(start, end, 7):
                data.qpos[self.arm_pos] = joints
                mujoco.mj_fwdPosition(self.model, data)
                for contact in data.contact[:data.ncon]:
                    if ({contact.geom1, contact.geom2} & self.robot_geoms) and contact.dist < -1e-5:
                        return True
        return False

    def plan(self, observation, recipe):
        position = observation.position
        relative_yaw = math.radians(recipe.yaw_offset_deg)
        yaw = observation.yaw + relative_yaw
        rotation = tool_rotation(yaw)
        pre = position + [0, 0, recipe.approach_m]
        above = position + [0, 0, recipe.lift_m]
        current = self.data.qpos[self.arm_pos].copy()
        seed = current.copy()
        seed[0] = math.atan2(position[1], position[0])
        self.kinematics.qpos[:] = self.data.qpos
        approach = self.solve(pre, rotation, seed)
        if approach is None:
            approach = self.solve(pre, rotation, HOME)
        if approach is None:
            return None
        descent = []
        joints = approach
        for point in np.linspace(pre, position, 5)[1:]:
            joints = self.solve(point, rotation, joints)
            if joints is None:
                return None
            descent.append(joints)
        lift = []
        for point in np.linspace(position, above, 5)[1:]:
            joints = self.solve(point, rotation, joints)
            if joints is None:
                return None
            lift.append(joints)
        waypoints = (current, approach, *descent, *lift)
        if self.path_has_contact(waypoints):
            return None
        width = OBJECTS[observation.kind].grip_width(relative_yaw)
        travel = sum(np.linalg.norm(after - before) for before, after in zip(waypoints, waypoints[1:]))
        return GraspPlan(recipe, math.degrees(yaw), approach, tuple(descent), tuple(lift),
                         travel + 8 * width)

    def step(self, arm, arm_velocity, grip):
        data = self.data
        if self.physics_steps % self.arm_update_steps == 0:
            if self.command_noise_rad:
                arm = arm + self.command_rng.normal(0.0, self.command_noise_rad, len(ARM))
            self.sampled_arm_target = arm
            self.sampled_velocity_target = arm_velocity
        arm_position = self.joint_position_feedback()
        velocity = data.qvel[self.arm_vel]
        data.ctrl[self.arm_motor] = (data.qfrc_bias[self.arm_vel] + self.kp * (self.sampled_arm_target - arm_position)
                                     + self.kd * (self.sampled_velocity_target - velocity))
        finger_position = data.qpos[self.left.qposadr[0]]
        finger_velocity = data.qvel[self.left.dofadr[0]]
        data.ctrl[self.gripper_motor] = 550 * (grip - finger_position) - 5 * finger_velocity
        mujoco.mj_step(self.model, data)
        self.physics_steps += 1
        if self.physics_steps % self.arm_update_steps == 0:
            if self.arm_update_steps > 1:
                self.sampled_arm_position = data.qpos[self.arm_pos]
            if self.feedback_noise_rad:
                self.sample_joint_feedback()

    def move(self, arm, grip, duration):
        previous_arm = self.command_arm
        previous_grip = self.command_grip
        steps = round(duration / self.model.opt.timestep)
        for index in range(1, steps + 1):
            time_ratio = index / steps
            blend = time_ratio**3 * (10 - 15 * time_ratio + 6 * time_ratio**2)
            derivative = 30 * time_ratio**2 * (1 - time_ratio)**2 / duration
            self.step(previous_arm + blend * (arm - previous_arm),
                      derivative * (arm - previous_arm), previous_grip + blend * (grip - previous_grip))
        self.command_arm = arm
        self.command_grip = grip

    def hold(self, duration):
        zero = np.zeros(len(ARM))
        for _ in range(round(duration / self.model.opt.timestep)):
            self.step(self.command_arm, zero, self.command_grip)

    def bilateral_contact(self, kind):
        target = self.object_geoms[kind]
        touched = set()
        for contact in self.data.contact[:self.data.ncon]:
            pair = {contact.geom1, contact.geom2}
            if target in pair and contact.dist <= 0:
                touched.update(pair & self.fingers)
        return touched == self.fingers

    def execute(self, plan, kind):
        before = self.observe(kind).position
        start_time = self.data.time
        self.move(plan.approach, OPEN, 1.0)
        self.hold(0.16)
        for waypoint in plan.descent:
            self.move(waypoint, OPEN, 0.18)
        self.hold(0.14)
        self.move(plan.descent[-1], 0.0, 0.42)
        self.hold(0.16)
        closed_contact = self.bilateral_contact(kind)
        for waypoint in plan.lift:
            self.move(waypoint, 0.0, 0.20)
        holds = []
        for _ in range(20):
            self.hold(0.025)
            holds.append((self.observe(kind).position[2] - before[2], self.bilateral_contact(kind)))
        minimum_lift = min(lift for lift, _ in holds)
        fraction_contact = sum(contact for _, contact in holds) / len(holds)
        return {
            "success": bool(closed_contact and fraction_contact == 1
                            and minimum_lift >= 0.8 * plan.recipe.lift_m),
            "bilateral_on_close": closed_contact,
            "bilateral_hold_fraction": fraction_contact,
            "min_held_lift_mm": float(1000 * minimum_lift),
            "sim_seconds": round(float(self.data.time - start_time), 3),
            "grasp_joints_rad": plan.descent[-1].tolist(),
            "object_end_xyz_m": self.observe(kind).position.tolist(),
        }
