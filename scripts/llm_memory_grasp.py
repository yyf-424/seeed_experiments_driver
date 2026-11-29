"""Compare B601 grasp planning with and without previously verified MuJoCo skills."""

from argparse import ArgumentParser
from dataclasses import asdict, dataclass
from datetime import datetime
import hashlib
import json
import math
from pathlib import Path
import random
from statistics import median
from time import perf_counter_ns

from llm_memory import SkillKey, SkillMemory
from llm_memory_grasp_sim import GraspPlan, GraspRecipe, GraspSimulation, HOME, MODEL, Scene


SCOPE = "mujoco_physical_grasp_v1"
GRIPPER = "b601_parallel"
RECIPES = tuple(GraspRecipe(angle) for angle in (0, 90, -90, 180, 45, -45))
MODES = ("first_feasible", "best_of_six", "memory")
TRAIN = (
    Scene("block_demo", "block", (0.310, -0.080), 15),
    Scene("cylinder_demo", "cylinder", (0.330, 0.020), 50),
    Scene("long_box_demo", "long_box", (0.310, 0.100), -25),
)
START_LEFT = (-0.21, -0.74, -1.10, 0.09, 0.14, 0.23)
START_RIGHT = (0.24, -0.62, -1.20, 0.05, 0.08, -0.24)
TEST = (
    Scene("block_moved", "block", (0.365, -0.135), 15, START_LEFT),
    Scene("block_moved_rotated", "block", (0.285, 0.035), 63, START_RIGHT),
    Scene("block_other_start", "block", (0.390, -0.020), -25, START_RIGHT),
    Scene("cylinder_moved", "cylinder", (0.385, 0.078), 50, START_RIGHT),
    Scene("cylinder_moved_rotated", "cylinder", (0.285, -0.097), 110, START_LEFT),
    Scene("cylinder_other_start", "cylinder", (0.335, 0.150), -22, HOME),
    Scene("long_box_moved", "long_box", (0.360, 0.160), -25, START_RIGHT),
    Scene("long_box_moved_rotated", "long_box", (0.275, -0.040), 28, START_LEFT),
    Scene("long_box_other_start", "long_box", (0.390, 0.050), -80, HOME),
)
UNREACHABLE = Scene("block_out_of_reach", "block", (0.9, -0.08), 15)


@dataclass
class Decision:
    plan: GraspPlan | None
    source: str
    candidates_tried: int
    lookup_ms: float = 0.0
    skill_id: str | None = None


def since(start):
    return (perf_counter_ns() - start) / 1e6


def skill_key(kind):
    return SkillKey("grasp", kind, GRIPPER, SCOPE)


def exhaustive(simulator, observation):
    plans = (simulator.plan(observation, recipe) for recipe in RECIPES)
    return sorted((plan for plan in plans if plan is not None), key=lambda plan: plan.score)


def select_first(simulator, observation, checked, source, lookup_ms=0.0):
    attempts = len(checked)
    for recipe in RECIPES:
        if recipe not in checked:
            attempts += 1
            plan = simulator.plan(observation, recipe)
            if plan is not None:
                return Decision(plan, source, attempts, lookup_ms)
    return Decision(None, source, attempts, lookup_ms)


def decide(simulator, observation, mode, memory):
    if mode == "first_feasible":
        return select_first(simulator, observation, set(), "search")
    if mode == "best_of_six":
        candidates = exhaustive(simulator, observation)
        return Decision(candidates[0] if candidates else None, "search", len(RECIPES))

    lookup_start = perf_counter_ns()
    ranked = memory.recommend(skill_key(observation.kind))
    candidates = [(item.skill_id, GraspRecipe(**memory.recipe(item.skill_id))) for item in ranked]
    lookup_ms = since(lookup_start)
    checked = set()
    for skill_id, recipe in candidates:
        checked.add(recipe)
        plan = simulator.plan(observation, recipe)
        if plan is not None:
            return Decision(plan, "memory", len(checked), lookup_ms, skill_id)
    return select_first(simulator, observation, checked, "fallback", lookup_ms)


def demonstrations(simulator, memory):
    records = []
    for scene in TRAIN:
        simulator.reset(scene)
        plans = exhaustive(simulator, simulator.observe(scene.object_kind))
        for candidate in plans[:2]:
            simulator.reset(scene)
            observation = simulator.observe(scene.object_kind)
            outcome = simulator.execute(candidate, scene.object_kind)
            angle = candidate.recipe.yaw_offset_deg
            skill_id = f"grasp/{scene.object_kind}/yaw_{angle:+d}"
            record = {
                "scene": asdict(scene),
                "observed_xyz_m": observation.position.tolist(),
                "observed_yaw_deg": math.degrees(observation.yaw),
                "gripper_world_yaw_deg": candidate.world_yaw_deg,
                "plan_score": candidate.score,
                "outcome": outcome,
            }
            memory.record(
                trial_id=f"{scene.name}/{angle}", skill_id=skill_id, key=skill_key(scene.object_kind),
                summary=f"{scene.object_kind}：从上方接近、闭合、抬升，夹爪相对物体偏航 {angle:+d}°",
                recipe=asdict(candidate.recipe), success=outcome["success"], evidence=record,
            )
            records.append({"skill_id": skill_id, **record})
    return records


def measure(simulator, scene, mode, memory, *, run_physics):
    simulator.reset(scene)
    start = perf_counter_ns()
    observation = simulator.observe(scene.object_kind)
    decision = decide(simulator, observation, mode, memory)
    elapsed = since(start)
    plan = decision.plan
    row = {
        "mode": mode,
        "planning_ms": elapsed,
        "lookup_ms": decision.lookup_ms,
        "candidates_tried": decision.candidates_tried,
        "source": decision.source,
        "skill_id": decision.skill_id,
        "plan_available": plan is not None,
        "observed_xyz_m": observation.position.tolist(),
        "observed_yaw_deg": math.degrees(observation.yaw),
        "gripper_world_yaw_deg": plan.world_yaw_deg if plan else None,
        "first_target_rad": plan.approach.tolist() if plan else None,
        "plan_score": plan.score if plan else None,
    }
    if run_physics:
        execution_start = perf_counter_ns()
        row["outcome"] = simulator.execute(plan, scene.object_kind) if plan else None
        row["execution_wall_ms"] = since(execution_start) if plan else None
    return row


def quantiles(values):
    samples = sorted(values)
    return {
        "p50": median(samples),
        "p95": samples[math.ceil(0.95 * len(samples)) - 1],
    }


def summarize(tests):
    summary = {}
    for mode in MODES:
        results = [row for test in tests for row in test["runs"] if row["mode"] == mode]
        physical = [row for row in results if "outcome" in row]
        successful = [row for row in physical if row["outcome"] and row["outcome"]["success"]]
        summary[mode] = {
            "timed_runs": len(results),
            "planning_ms": quantiles([row["planning_ms"] for row in results]),
            "lookup_ms": quantiles([row["lookup_ms"] for row in results]) if mode == "memory" else None,
            "p50_candidates_tried": median(row["candidates_tried"] for row in results),
            "physical_runs": len(physical),
            "physical_successes": len(successful),
            "memory_plan_hits": sum(row["source"] == "memory" for row in physical),
            "min_held_lift_mm": min(
                (row["outcome"]["min_held_lift_mm"] for row in successful), default=None,
            ),
            "execution_wall_ms": quantiles([row["execution_wall_ms"] for row in physical
                                            if row["execution_wall_ms"] is not None])
            if any(row["execution_wall_ms"] is not None for row in physical) else None,
        }
    return summary


def main():
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=Path(".verify/llm-memory-grasp") /
                        datetime.now().strftime("%Y%m%d-%H%M%S-%f"))
    parser.add_argument("--repeats", type=int, default=5)
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    args.output.mkdir(parents=True)
    database = args.output / "skills.sqlite3"
    simulator = GraspSimulation()
    with SkillMemory(database) as memory:
        learned = demonstrations(simulator, memory)

    tested = []
    order = random.Random(601)
    with SkillMemory(database) as memory:
        for scene in TEST:
            rows = []
            for repetition in range(args.repeats):
                modes = list(MODES)
                order.shuffle(modes)
                for mode in modes:
                    rows.append(measure(simulator, scene, mode, memory, run_physics=repetition == 0))
            tested.append({"scene": asdict(scene), "runs": rows})
            outcomes = [
                f"{row['mode']}={'PASS' if row['outcome'] and row['outcome']['success'] else 'FAIL'}"
                for row in rows if "outcome" in row
            ]
            print(f"{scene.name} {' '.join(outcomes)}", flush=True)
        unreachable = measure(simulator, UNREACHABLE, "memory", memory, run_physics=False)

    summary = summarize(tested)
    with SkillMemory(":memory:") as empty_memory:
        missing_skill = measure(simulator, TEST[0], "memory", empty_memory, run_physics=True)
    result = {
        "source_model_sha256": hashlib.sha256(MODEL.read_bytes()).hexdigest(),
        "skill_scope": SCOPE,
        "demonstrations": learned,
        "held_out_tests": tested,
        "unreachable_test": {"scene": asdict(UNREACHABLE), "run": unreachable},
        "missing_skill_test": {"scene": asdict(TEST[0]), "run": missing_skill},
        "summary": summary,
    }
    result_file = args.output / "results.json"
    result_file.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n")
    print(json.dumps(summary, indent=2))
    print(f"Records: {result_file.resolve()}", flush=True)
    if unreachable["plan_available"]:
        raise SystemExit("The out-of-reach case unexpectedly produced a plan.")
    if missing_skill["source"] != "fallback" or not (
        missing_skill["outcome"] and missing_skill["outcome"]["success"]
    ):
        raise SystemExit("A missing skill did not fall back to a successful grasp.")


if __name__ == "__main__":
    main()
