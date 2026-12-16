"""Adapt container task definitions to outcomes understood by Harness."""

def requested_outcomes(goal):
    """Expose the scenario's requested states, without proposing robot actions."""
    outcomes = []
    for relocation in goal["relocations"]:
        object_id = relocation["object_id"]
        if goal["grasp_only"]:
            outcomes.append({"kind": "held", "object_id": object_id, "target": {}})
            break
        for milestone in relocation.get("milestones", []):
            if milestone["operation"] in {"checkpoint", "inspect"}:
                kind = "inspect"
            elif milestone["operation"] == "rest":
                kind = "placed"
            else:
                raise ValueError(f"Unsupported container milestone {milestone['operation']}")
            outcomes.append({"kind": kind, "object_id": object_id, "target": {"xy": milestone["xy"]}})
        target = {"xy": relocation["destination"]}
        if "yaw_deg" in relocation:
            target["yaw_deg"] = relocation["yaw_deg"]
        outcomes.append({"kind": "placed", "object_id": object_id, "target": target})
    if goal.get("completion_phase"):
        outcomes[-1]["completion_phase"] = goal["completion_phase"]
    return [{**outcome, "id": index} for index, outcome in enumerate(outcomes)]
