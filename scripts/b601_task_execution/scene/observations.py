"""Measured object, arm and TCP observations from the B601 scene."""

from math import degrees


def scene_observations(sim, goal):
    objects = {}
    for object_id in goal["initial_objects"]:
        observed = sim.observe(object_id)
        objects[object_id] = {
            "kind": observed.kind,
            "xyz_m": observed.position.tolist(),
            "yaw_deg": float(degrees(observed.yaw)),
            "supported": bool(sim.is_supported(object_id)),
        }
        if sim.bilateral_contact(object_id):
            objects[object_id]["held_offset_tcp_m"] = sim.held_object(object_id).offset.tolist()
    return {"objects": objects, "arm_joints_rad": sim.joint_position_feedback().tolist(),
            "tcp_xyz_m": sim.data.site_xpos[sim.site].tolist()}
