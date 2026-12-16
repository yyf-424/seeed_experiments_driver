"""B601 payload route adjustment against measured support geometry."""

from copy import deepcopy

from llm_harness.cartesian_planning.container_scene import in_opening


def canonicalize_student_release(plan, targets):
    # Adapted geometry may leave floating-point roundoff in nominal support poses.
    for decision, stage in zip(plan["stages"], targets, strict=True):
        if stage["action"] == "place":
            release = stage["task_acceptance"]["release"]
            for candidate in decision["candidates"]:
                for phase in candidate["phases"]:
                    for requirement in phase["requirements"]:
                        if requirement["type"] == "place_object":
                            requirement["target"] = deepcopy(release["target"])


def lift_student_route_to_support(plan, targets, scene, *, placement_z=None):
    tray = scene["container"]
    floor = tray["floor_z_m"]
    object_xy = {name: pose["xyz_m"][:2] for name, pose in scene["objects"].items()}
    for index, (decision, stage) in enumerate(zip(plan["stages"], targets, strict=True)):
        action, name = stage["action"], stage["object_id"]
        for candidate in decision["candidates"]:
            phases = candidate["phases"]
            offsets = {}
            if action == "place":
                original = next((req for phase in phases if phase["phase"] == "release"
                                 for req in phase["requirements"] if req["type"] == "place_object"), None)
                original_z = (original["target"]["xyz_m"][2] if original else next(
                    phase["waypoints"][-1]["xyz_m"][2] for phase in phases if phase["phase"] == "lower"))
                goal_z = (placement_z[index] if placement_z is not None else
                          stage["task_acceptance"]["release"]["target"]["xyz_m"][2])
                offsets = dict.fromkeys(("lower", "retreat"), goal_z - original_z)
            if action == "grasp" and in_opening(object_xy[name], tray["xy"], tray["inner_half_xy_m"]):
                approach = phases[0]["waypoints"][-1]["xyz_m"][2]
                center = scene["objects_geometry"][name]["half_size_m"][-1] + floor
                if approach <= center + .005:
                    offsets = dict.fromkeys(("approach", "lift"), floor)
            for phase in phases:
                delta = offsets.get(phase["phase"], 0.)
                if delta:
                    for point in phase["waypoints"]:
                        point["xyz_m"][2] += delta
                    for requirement in phase["requirements"]:
                        if requirement["type"] == "reach_pose":
                            requirement["target"]["xyz_m"][2] += delta
        if "xy" in stage["target"]:
            object_xy[name] = stage["target"]["xy"]
