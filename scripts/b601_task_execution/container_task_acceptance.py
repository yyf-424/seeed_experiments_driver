"""Shared qualitative goal predicates for the container task and its independent evaluator."""

import numpy as np

from llm_harness.task_progress.outcomes import evaluate_physical_outcome


def _object(kind):
    from llm_memory_grasp_sim import OBJECTS
    return OBJECTS[kind]


def in_opening(xy, center, half_size):
    return bool(np.all(np.abs(np.subtract(xy, center)) < half_size))


def object_footprint(kind, yaw, *, geometry=None):
    obj = geometry or _object(kind)
    if obj.geometry == "cylinder":
        return np.full(2, obj.size[0])
    cosine, sine = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    rotation = np.array([[cosine, -sine], [sine, cosine]])
    return abs(rotation) @ np.asarray(obj.size[:2])


def covers_region_anchor(kind, center, yaw, anchor, *, geometry=None):
    """An anchored tabletop or inspection region is reached when the payload covers its anchor."""
    offset = np.subtract(anchor, center[:2])
    obj = geometry or _object(kind)
    if obj.geometry == "cylinder":
        return bool(np.linalg.norm(offset) <= obj.size[0])
    cosine, sine = np.cos(np.radians(yaw)), np.sin(np.radians(yaw))
    local = np.array([[cosine, sine], [-sine, cosine]]) @ offset
    return bool(np.all(np.abs(local) <= obj.size[:2]))


def in_region(kind, center, yaw, stage, tray, *, geometry=None):
    condition = stage["task_condition"]
    if condition["region"] == "target_container":
        return bool(tray and tray["upright"] and in_opening(
            center[:2], tray["xy"], np.subtract(tray["inner_half_xy_m"], object_footprint(kind, yaw, geometry=geometry))))
    return covers_region_anchor(kind, center, yaw, stage["target"]["xy"], geometry=geometry)


def facing_goal(kind, yaw, stage, *, geometry=None):
    if "orientation" not in stage["task_condition"]:
        return True
    # These objects have no front marker. Match the requested principal-axis class.
    if (geometry or _object(kind)).geometry == "cylinder":
        return False
    relative = np.radians(yaw - stage["target"]["yaw_deg"])
    return bool(abs(np.cos(relative)) > abs(np.sin(relative)))


def supported_at_destination(stage, *, object_supported, container_support):
    wants_container = stage["task_condition"]["region"] == "target_container"
    return bool(object_supported and (wants_container == container_support))


def capture_snapshot(plant, kind):
    obj = plant.observe(kind)
    return {"position": tuple(obj.position), "yaw": np.degrees(obj.yaw),
            "tray": {**plant.tray, "upright": plant.upright()}, "held": plant.bilateral_contact(kind),
            "supported": plant.is_supported(kind), "released": plant.is_released(kind),
            "container_support": plant.container_supported(kind)}


def score_snapshot(snapshot, stage):
    kind = stage["object_id"]
    measurements = {"held": snapshot["held"], "released": snapshot["released"],
                    "clear_of_support": not snapshot["supported"]}
    if "region" in stage["task_condition"]:
        measurements["in_requested_region"] = in_region(
            kind, snapshot["position"], snapshot["yaw"], stage, snapshot["tray"])
        measurements["supported_at_destination"] = supported_at_destination(
            stage, object_supported=snapshot["supported"], container_support=snapshot["container_support"])
    if "orientation" in stage["task_condition"]:
        measurements["facing_requested_axis"] = facing_goal(kind, snapshot["yaw"], stage)
    return evaluate_physical_outcome(stage, measurements)


def independent_checkpoint(plant, stage):
    return score_snapshot(capture_snapshot(plant, stage["object_id"]), stage)
