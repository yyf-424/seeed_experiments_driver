"""Sensor boundary for the B601 container benchmark. The plant is private to this module."""

from collections import deque
from dataclasses import dataclass
import json
from math import degrees
from pathlib import Path
from xml.etree.ElementTree import Element

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .container_task_acceptance import capture_snapshot
from b601_execution_types import HeldObject
from judge.phase_acceptance import PhaseSample
from judge.phase_acceptance.phase_policy import thumbnail
from judge.task_progress.contact_response import LOAD_N, TRAVEL_M, resisted_opening
from judge.task_progress.pose_review import review_gripper_overlap
from llm_harness.cartesian_planning.container_scene import geometry_for, in_opening, physics_for, vector
from llm_memory_grasp_sim import OBJECTS, OPEN


DEFAULT_CAMERA = "real"
BASELINE_CAMERA = {"frame": "baseline_free_camera", "resolution": [384, 288],
                   "lookat_m": [.335, 0., .055], "distance_m": .71, "azimuth_deg": 45., "elevation_deg": -60.}
CAMERA_PROFILES = {"real": json.loads(Path(__file__).with_name("real_left_rgbd_camera.json").read_text()),
                   "baseline": BASELINE_CAMERA}
JOINT_PERIOD = .005
CAMERA_PERIOD = .2
DELAY = (.120, .230)
POSITION_SIGMA = [.0075] * 6 + [.00025] * 2
VELOCITY_SIGMA = [.025] * 6 + [.0025] * 2
EFFORT_SIGMA = [.02] * 8
TCP_POSITION_NOISE_MAX_M = .005
TOP_SURFACE_BAND_M = .004
MIN_OBJECT_PIXELS = 18


def finger_edge(model, data, fingers):
    return min(float(data.geom_xpos[f, 2] - abs(data.geom_xmat[f].reshape(3, 3)[2]) @ model.geom_size[f])
               for f in fingers)


def calibrated_camera(profile):
    width, height = profile["resolution"]
    matrix = np.asarray(profile["K"])
    rotation = np.asarray(profile["base_to_optical_rotation"]).T
    origin = -rotation @ profile["base_to_optical_translation_m"]
    return Element("camera", name=profile["frame"], pos=vector(origin),
                   xyaxes=vector([*rotation[:, 0], *(-rotation[:, 1])]),
                   resolution=vector((width, height)), sensorsize=vector((width * 1.e-5, height * 1.e-5)),
                   focalpixel=vector((matrix[0, 0], matrix[1, 1])),
                   principalpixel=vector(((width - 1) / 2 - matrix[0, 2], (height - 1) / 2 - matrix[1, 2])))


def object_surface(points, half_height):
    top_z = np.quantile(points[:, 2], .90)
    top = points[points[:, 2] >= top_z - TOP_SURFACE_BAND_M]
    center = np.quantile(top, [.02, .98], axis=0).mean(axis=0)
    center[2] = top_z - half_height
    return center, top


def infer_frame(rgb, depth, camera, tray, kind, previous, intrinsics=None, *, robot_boxes=()):
    red, green, blue = np.moveaxis(rgb.astype(np.int16), -1, 0)
    masks = {
        "block": (red > 90) & (green < .35 * red) & (blue < .35 * red),
        "cylinder": (red > 95) & (blue > 65) & (red - blue > 24) & (green < .45 * blue),
        "long_box": (green > 70) & (green - red > 35) & (green - blue > 24),
        "tray": (blue > 65) & (red - green > 28) & (blue - red > 25),
        "fixture": (red > 100) & (green > .40 * red) & (green < .78 * red) & (green - blue > 48),
    }
    height, width = depth.shape
    if intrinsics is None:
        fx = fy = height * camera.frustum_near / (camera.frustum_top - camera.frustum_bottom)
        cx, cy = (width - 1) / 2, (height - 1) / 2
    else:
        fx, fy, cx, cy = intrinsics
    forward, up = np.asarray(camera.forward), np.asarray(camera.up)
    right, eye = np.cross(forward, up), np.asarray(camera.pos)

    def cloud(mask):
        yy, xx = np.nonzero(mask)
        rays = forward + ((xx - cx) / fx)[:, None] * right
        rays += ((cy - yy) / fy)[:, None] * up
        return eye + depth[yy, xx, None] * rays

    def bounds(points):
        return np.quantile(points, [.02, .98], axis=0)

    points = cloud(masks[kind])
    obj = None
    assessment = {}
    if len(points) >= MIN_OBJECT_PIXELS:
        size = OBJECTS[kind].size
        center, top = object_surface(points, size[-1])
        if robot_boxes:
            assessment = review_gripper_overlap(
                points, center, robot_boxes, min(size), min_points=MIN_OBJECT_PIXELS,
                estimate_center=lambda points: object_surface(points, size[-1])[0],
            )
        yaw = 0.
        if kind != "cylinder" and len(top) >= 20:
            _, axes = np.linalg.eigh(np.cov(top[:, :2].T))
            long_axis = axes[:, -1]
            yaw = degrees(np.arctan2(long_axis[1], long_axis[0])) - (90 if kind == "block" else 0)
            reference = previous.get("object", {}).get("yaw_deg", 0.) if previous.get("object") else 0.
            period = 180 if kind == "long_box" else 90
            yaw = reference + (yaw - reference + period / 2) % period - period / 2
        obj = {"xyz_m": center.tolist(), "yaw_deg": yaw, "visible_pixels": int(len(points))}
    box = cloud(masks["tray"])
    container = None
    if len(box) >= 30:
        limits = bounds(box)
        height = float(limits[1, 2])
        upright = height <= tray["floor_m"] + tray["wall_height_m"] + .025
        center = limits.mean(axis=0)
        if upright:
            center[2] = 0.
        container = {**tray, "xy": center[:2].tolist(), "xyz_m": center.tolist(), "upright": upright,
                     "floor_z_m": tray["floor_m"], "rim_z_m": tray["floor_m"] + tray["wall_height_m"]}
    fixture = cloud(masks["fixture"])
    shapes = []
    if len(fixture) >= 12:
        limits = bounds(fixture)
        half_xy = np.maximum((limits[1, :2] - limits[0, :2]) / 2., .004)
        center = limits.mean(axis=0)
        height = max(.010, float((limits[1, 2] - limits[0, 2]) / 2))
        shapes.append({"name": "visual_obstacle", "xyz_m": center.tolist(),
                       "half_size_m": [*half_xy.tolist(), height]})
    return {"object": obj, "container": container, "unexpected_shapes": shapes, **assessment}


@dataclass(frozen=True)
class HeldPoseReference:
    payload: HeldObject
    capture_s: float
    tcp_xyz_m: tuple
    tcp_xyzw: tuple
    arm_command: tuple


class ContainerSensors:
    contact_review = True

    def __init__(self, library, goal, seed, *, camera_profile=DEFAULT_CAMERA):
        self.goal, self.kind = goal, next(iter(goal["initial_objects"]))
        profile = CAMERA_PROFILES[camera_profile]
        camera = calibrated_camera(profile) if "K" in profile else None
        self.plant = physics_for(library, goal, camera=camera)
        self.plant.reset_objects(goal["initial_objects"], goal["arm_start"])
        self.plant.model.geom_rgba[self.plant.object_geoms["block"]] = (1., .08, .08, 1.)
        self.plant.model.geom_rgba[self.plant.object_geoms["cylinder"]] = (1., .10, .49, 1.)
        self.projection = geometry_for(library, goal)
        self.projection.reset_objects({self.kind: ([.8, .8], 0)}, np.zeros(6))
        self.gripper_projection = mujoco.MjData(self.projection.model)
        self.gripper_geoms = (*self.projection.fingers, self.projection.model.geom("end_link_geom").id)
        for index in range(self.plant.model.ngeom):
            name = self.plant.model.geom(index).name
            if name in ("scene_unexpected_obstacle", "scene_container_latch"):
                self.plant.model.geom_rgba[index] = (.98, .50, .04, 1.)
            elif name.startswith("scene_container_"):
                self.plant.model.geom_rgba[index] = (.43, .15, .83, 1.)
        width, height = profile["resolution"]
        self.intrinsics = None
        if camera is None:
            self.camera = mujoco.MjvCamera()
            mujoco.mjv_defaultFreeCamera(self.plant.model, self.camera)
            self.camera.lookat[:] = profile["lookat_m"]
            self.camera.distance = profile["distance_m"]
            self.camera.azimuth = profile["azimuth_deg"]
            self.camera.elevation = profile["elevation_deg"]
        else:
            self.camera = profile["frame"]
            k = profile["K"]
            self.intrinsics = k[0][0], k[1][1], k[0][2], k[1][2]
        self.render = mujoco.Renderer(self.plant.model, height=height, width=width)
        joint_seed, delay_seed = np.random.SeedSequence(seed).spawn(2)
        self.noise, self.delay = np.random.default_rng(joint_seed), np.random.default_rng(delay_seed)
        self.qpos = np.r_[self.plant.arm_pos, self.plant.left.qposadr[0], self.plant.right.qposadr[0]]
        self.qvel = np.r_[self.plant.arm_vel, self.plant.left.dofadr[0], self.plant.right.dofadr[0]]
        self.joints, self.visual = [], []
        self.queue = deque()
        self.latest = {}
        self.delivered_rgb = None
        self.observed = {}
        self.joint_origin = float(self.plant.data.time)
        self.next_joint = self.next_camera = self.joint_origin
        self.last_grip_command = OPEN
        self.held_pose_reference = None
        self.last_arm_command = None
        self.last_phase = None
        self.samples = []
        self.fixture = None
        self.phase_start = None
        self.hold_samples = 0
        self.hold_retained = False
        self.initial_capture = None
        self.independent_captures = None
        self.record_rgb = None
        self.camera_frame = profile["frame"]
        self.tick()

    @property
    def time(self):
        return float(self.plant.data.time)

    def close(self):
        self.render.close()

    def gripper_boxes(self, joint_positions):
        model = self.projection.model
        data = self.gripper_projection
        data.qpos[self.qpos] = joint_positions
        mujoco.mj_kinematics(model, data)
        return [(data.geom_xpos[index], data.geom_xmat[index].reshape(3, 3), model.geom_size[index])
                for index in self.gripper_geoms]

    def noisy_joint_positions(self, positions):
        noise = self.noise.normal(0., POSITION_SIGMA)
        # Recompute both TCP positions from the same physics sample and kinematic model.
        nominal_tcp, _ = self.fk(positions)
        measured = positions + noise
        error = np.linalg.norm(self.fk(measured)[0] - nominal_tcp)
        while error > TCP_POSITION_NOISE_MAX_M:
            # The TCP is on end_link, so finger slide noise does not move it.
            noise[:6] *= .999 * TCP_POSITION_NOISE_MAX_M / error
            measured = positions + noise
            error = np.linalg.norm(self.fk(measured)[0] - nominal_tcp)
        return measured

    def tick(self):
        now = self.time
        if now + 1.e-8 >= self.next_joint:
            data = self.plant.data
            self.joints.append({
                "time_s": now,
                "position": self.noisy_joint_positions(data.qpos[self.qpos]).tolist(),
                "velocity": (data.qvel[self.qvel] + self.noise.normal(0., VELOCITY_SIGMA)).tolist(),
                "effort": (data.qfrc_actuator[self.qvel] + self.noise.normal(0., EFFORT_SIGMA)).tolist(),
            })
            if self.held_pose_reference is not None and not self.grip_load_present():
                self.held_pose_reference = None
            sim = self.projection
            sim.data.qpos[self.qpos] = self.joints[-1]["position"]
            sim.data.qvel[self.qvel] = self.joints[-1]["velocity"]
            mujoco.mj_fwdPosition(sim.model, sim.data)
            mujoco.mj_fwdVelocity(sim.model, sim.data)
            self.model_bias = sim.data.qfrc_bias[sim.arm_vel].copy()
            self.next_joint = self.joint_origin + len(self.joints) * JOINT_PERIOD
        if now + 1.e-8 >= self.next_camera:
            if self.independent_captures is not None:
                plant = self.plant
                midpoint = plant.data.geom_xpos[list(plant.fingers)].mean(axis=0)
                separation = np.linalg.norm(midpoint - plant.observe(self.kind).position)
                self.independent_captures[now] = (float(separation), plant.bilateral_contact(self.kind))
            self.render.update_scene(self.plant.data, camera=self.camera)
            rgb = self.render.render().copy()
            if self.record_rgb is not None:
                self.record_rgb(now, rgb, self.camera_frame)
            self.render.enable_depth_rendering()
            try:
                depth = self.render.render().copy()
            finally:
                self.render.disable_depth_rendering()
            camera = mujoco.mjv_averageCamera(*self.render.scene.camera)
            delivery = now + float(self.delay.uniform(*DELAY))
            command = tuple(self.last_arm_command) if self.last_arm_command is not None else None
            self.queue.append((now, delivery, rgb, depth, camera, command))
            self.next_camera += CAMERA_PERIOD
        arrived = now + 1.e-8
        while self.queue and self.queue[0][1] <= arrived:
            stamp, delivery, rgb, depth, camera, command = self.queue.popleft()
            index = min(len(self.joints) - 1, round((stamp - self.joint_origin) / JOINT_PERIOD))
            capture = self.joints[index]
            measurement = infer_frame(rgb, depth, camera, self.goal["container"], self.kind,
                                      self.observed, self.intrinsics,
                                      robot_boxes=self.gripper_boxes(capture["position"]))
            if measurement["object"] is not None:
                self.observed = {
                    **measurement, "time_s": stamp, "capture_joints": capture["position"], "capture_command": command,
                    "arrival_s": now,
                }
            elif self.observed:
                self.observed = {**self.observed, "container": measurement.get("container"),
                                 "unexpected_shapes": measurement["unexpected_shapes"]}
            self.latest = {"time_s": stamp, "arrival_s": now, "delivery_s": delivery,
                           "rgb": thumbnail(rgb), "shape": list(depth.shape),
                           "vision": measurement}
            self.delivered_rgb = (stamp, rgb)
            self.visual.append(self.latest)
            if self.initial_capture is None:
                self.initial_capture = (rgb, depth)
        if abs(self.joints[-1]["time_s"] - now) < 1.e-8:
            self.samples.append(self.sample())

    def step(self, arm, velocity, aperture):
        self.last_arm_command = arm
        self.last_grip_command = aperture
        self.inject_fault()
        position, speed = (np.asarray(self.joints[-1][field]) for field in ("position", "velocity"))
        plant = self.plant
        plant.data.ctrl[plant.arm_motor] = (self.model_bias + plant.kp * (arm - position[:6])
                                          + plant.kd * (velocity - speed[:6]))
        plant.data.ctrl[plant.gripper_motor] = 550 * (aperture - position[6]) - 5 * speed[6]
        mujoco.mj_step(plant.model, plant.data)
        if self.last_phase == "hold" and self.goal.get("completion_phase") == "hold":
            self.hold_samples += 1
            self.hold_retained &= plant.bilateral_contact(self.kind) and not plant.is_supported(self.kind)
        self.tick()

    def settle(self, seconds):
        target = self.time + seconds
        arm = self.joints[-1]["position"][:6] if self.last_arm_command is None else self.last_arm_command
        aperture = self.last_grip_command
        while self.time < target - 1.e-8:
            self.step(arm, np.zeros(6), aperture)

    def next_observation(self, capture):
        self.settle(CAMERA_PERIOD)
        if self.latest.get("time_s") == capture:
            self.settle(DELAY[1])

    def lowest_finger(self, positions):
        model, data = self.projection.model, self.gripper_projection
        data.qpos[self.qpos] = positions
        mujoco.mj_fwdPosition(model, data)
        return finger_edge(model, data, self.projection.fingers)

    def scoring_snapshot(self, required):
        plant = self.plant
        snapshot = capture_snapshot(plant, self.kind)
        if required == "hold":
            snapshot["completion_evidence"] = {"phase": required, "samples": self.hold_samples,
                                               "retained": self.hold_retained,
                                               "verified": bool(self.hold_samples and self.hold_retained)}
        elif required == "retreat":
            rim = plant.tray["floor_m"] + plant.tray["wall_height_m"]
            lowest = finger_edge(plant.model, plant.data, plant.fingers)
            snapshot["completion_evidence"] = {"phase": required, "lowest_finger_m": lowest,
                                               "rim_m": rim, "verified": lowest >= rim}
        return snapshot

    def begin_phase(self, phase):
        self.last_phase, self.phase_start = phase, self.time
        if phase == "hold":
            self.hold_samples = 0
            self.hold_retained = True

    def inject_fault(self):
        fault = self.goal.get("fixture_fault")
        if not fault or self.fixture or self.phase_start is None or self.time - self.phase_start < .08:
            return
        plant = self.plant
        if fault == "tip" and self.last_phase == "lower":
            plant.tip_container()
        elif fault == "unexpected_obstacle" and self.last_phase == "approach":
            plant.data.mocap_pos[plant.fixture_ids[fault]] = plant.data.geom("finger_left_link_geom").xpos
        elif fault == "container_latch" and self.last_phase in {"lift", "retreat"}:
            tcp = plant.data.site_xpos[plant.site]
            if not in_opening(tcp[:2], plant.tray["xy"], plant.tray["inner_half_xy_m"]):
                return
            if tcp[2] > plant.tray["floor_m"] + plant.tray["wall_height_m"] + .065:
                return
            plant.data.mocap_pos[plant.fixture_ids[fault]] = plant.data.geom("finger_left_link_geom").xpos
        else:
            return
        mujoco.mj_forward(plant.model, plant.data)
        self.fixture = {"type": fault, "phase": self.last_phase, "time_s": self.time}

    def fk(self, q):
        sim = self.projection
        sim.data.qpos[self.qpos] = q
        mujoco.mj_kinematics(sim.model, sim.data)
        return sim.data.site_xpos[sim.site].copy(), sim.data.site_xmat[sim.site].reshape(3, 3).copy()

    def gripper_center(self, joints):
        self.fk(joints)
        sim = self.projection
        return sim.data.geom_xpos[list(sim.fingers)].mean(axis=0)

    def opening_resistance(self):
        joint = self.joints[-1]
        if not self.contact_review or not resisted_opening(
                self.last_grip_command, joint["position"][6], joint["effort"][6], OPEN):
            return None
        return dict(reason="opening_resisted", stamp_s=joint["time_s"],
                    command_m=self.last_grip_command, position_m=joint["position"][6],
                    effort_n=joint["effort"][6])

    def grip_load_present(self):
        joint = self.joints[-1]
        return (.004 < joint["position"][6] < OPEN - TRAVEL_M
                and self.last_grip_command < .004 and abs(joint["effort"][6]) > LOAD_N)

    def remember_held_pose(self):
        capture = self.latest.get("time_s")
        if (self.last_arm_command is None or not self.grip_load_present() or capture is None
                or capture != self.observed.get("time_s") or self.latest["vision"].get("pose_confidence_reason")):
            return
        sample = self.sample()
        if not sample.bilateral_contact:
            return
        xyz, tool = self.fk(self.observed["capture_joints"])
        payload = HeldObject(self.kind, np.asarray(sample.object_offset_tcp_m),
                             Rotation.from_quat(sample.object_rotation_tcp_xyzw).as_matrix(), 0.)
        self.held_pose_reference = HeldPoseReference(
            payload, capture, tuple(xyz.tolist()), tuple(Rotation.from_matrix(tool).as_quat().tolist()),
            self.observed.get("capture_command") or tuple(self.last_arm_command),
        )

    def sample(self):
        joint = self.joints[-1]
        xyz, rotation = self.fk(joint["position"])
        aperture = max(0., joint["position"][6])
        real = self.observed.get("object")
        sample = PhaseSample(joint["time_s"], tuple(xyz), tuple(Rotation.from_matrix(rotation).as_quat()),
                             gripper_aperture_m=aperture)
        if not real:
            return sample
        center, yaw = np.asarray(real["xyz_m"]), real["yaw_deg"]
        captured_xyz, captured_rotation = self.fk(self.observed["capture_joints"])
        offset = captured_rotation.T @ (center - captured_xyz)
        near = np.linalg.norm(offset) < .070
        held = bool(near and self.grip_load_present())
        if held:
            center = xyz + rotation @ offset
        else:
            offset = rotation.T @ (center - xyz)
        tray = self.observed.get("container")
        floor = tray["floor_m"] if tray and tray["upright"] and in_opening(center[:2], tray["xy"], tray["inner_half_xy_m"]) else 0.
        supported = bool(center[2] <= OBJECTS[self.kind].size[-1] + floor + .004)
        object_rotation = Rotation.from_euler("z", yaw, degrees=True).as_matrix()
        resisted = self.opening_resistance() is not None
        return PhaseSample(joint["time_s"], tuple(xyz), tuple(Rotation.from_matrix(rotation).as_quat()),
                           tuple(center), yaw, tuple(offset), held, not held and not resisted, supported,
                           ("left", "right") if held else None if resisted else (), aperture,
                           tuple(Rotation.from_matrix(rotation.T @ object_rotation).as_quat()))

    def scene(self):
        sample = self.sample()
        obj = {} if sample.object_xyz_m is None else {
            self.kind: {"kind": self.kind, "xyz_m": list(map(float, sample.object_xyz_m)),
                        "yaw_deg": sample.object_yaw_deg, "supported": sample.supported,
                        "released": sample.released, "finger_contacts": list(sample.finger_contacts or ())}}
        return {"frame_id": "base_link", "scene_id": self.goal["name"], "source": "delayed_rgbd_and_joints",
                "objects": obj, "arm_joints_rad": self.joints[-1]["position"][:6],
                "joint_state": self.joints[-1], "tcp_xyz_m": list(map(float, sample.tcp_xyz_m)),
                "tcp_xyzw": list(map(float, sample.tcp_xyzw)), "gripper_m": sample.gripper_aperture_m, "support_z_m": 0.,
                "objects_geometry": {self.kind: {"shape": OBJECTS[self.kind].geometry,
                                                  "half_size_m": list(OBJECTS[self.kind].size)}},
                "container": self.observed.get("container"),
                "unexpected_shapes": self.observed.get("unexpected_shapes", []),
                "rgbd_capture_s": self.latest.get("time_s"), "rgbd_arrival_s": self.latest.get("arrival_s")}

    def sync(self, geometry, *, held=False, held_reference=None):
        sample = self.sample()
        q = self.joints[-1]["position"]
        geometry.data.qpos[self.qpos] = q
        geometry.data.qvel[:] = 0.
        geometry.command_arm = np.asarray(q[:6])
        geometry.command_grip = sample.gripper_aperture_m
        geometry.grip = None
        if held_reference is not None:
            geometry.grip = held_reference.payload
            geometry.move_endpoint(geometry.command_arm, geometry.command_grip)
        elif sample.object_xyz_m is not None:
            start = geometry.free[self.kind]
            quat = Rotation.from_euler("z", sample.object_yaw_deg, degrees=True).as_quat()
            geometry.data.qpos[start:start + 7] = [*sample.object_xyz_m, *quat[[3, 0, 1, 2]]]
            if held:
                if sample.released:
                    return False
                rotation = Rotation.from_quat(sample.object_rotation_tcp_xyzw).as_matrix()
                geometry.grip = HeldObject(self.kind, np.asarray(sample.object_offset_tcp_m), rotation, 0.)
        tray = self.observed.get("container")
        if tray:
            index = geometry.fixture_ids["container"]
            geometry.data.mocap_pos[index] = tray["xyz_m"]
            geometry.data.mocap_quat[index] = [1., 0., 0., 0.] if tray["upright"] else [2**-.5, 2**-.5, 0., 0.]
        mujoco.mj_forward(geometry.model, geometry.data)
        return held_reference is not None or sample.object_xyz_m is not None

    def final_oracle(self, releases, initial_z, grasp_only):
        plant, kind = self.plant, self.kind
        obj = plant.observe(kind)
        if grasp_only:
            gain = float(obj.position[2] - initial_z)
            return {"accepted": gain >= .04 and not plant.is_supported(kind) and not plant.is_released(kind),
                    "height_gain_m": gain}
        requirement = releases[-1][1]
        target = requirement["target"]
        tray = plant.tray
        in_tray = in_opening(target["xyz_m"][:2], tray["xy"], tray["inner_half_xy_m"])
        support = plant.container_supported(kind) if in_tray else plant.is_supported(kind)
        distance = float(np.linalg.norm(obj.position - target["xyz_m"]))
        angle = abs((degrees(obj.yaw) - target["yaw_deg"] + 180.) % 360. - 180.)
        if kind == "cylinder":
            angle = min(angle, 180. - angle)
        return {"accepted": bool(support and plant.is_released(kind) and distance <= requirement["position_tolerance_m"]
                                 and angle <= requirement["yaw_tolerance_deg"]),
                "position_error_m": distance, "yaw_error_deg": angle, "supported": support,
                "released": plant.is_released(kind), "required_container": in_tray}
