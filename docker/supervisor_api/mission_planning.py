"""Quantity-based delivery planning. Pure calculation; never sends robot commands."""

from __future__ import annotations

from math import hypot, isfinite
from typing import Literal

from pydantic import BaseModel, Field, StrictInt


class DeliveryGoal(BaseModel):
    waypoint_id: str = Field(min_length=1, max_length=128)
    quantity: StrictInt = Field(ge=1, le=10000)


class DeliveryPlanDefinition(BaseModel):
    version: Literal[1, 2] = 1
    enabled: bool = True
    object_name: str = Field(min_length=1, max_length=128)
    source_id: str = Field(min_length=1, max_length=128)
    capacity: StrictInt = Field(default=1, ge=1, le=100)
    strategy: Literal["round_trip", "multi_stop"] = "round_trip"
    task_mode: Literal["per_item", "per_visit", "by_arms"] = "per_item"
    single_arm: Literal["left", "right"] = "right"
    # References are @default or a unique XML filename in that waypoint's
    # task library, so canonical folder migration does not break the binding.
    task_variants: dict[str, dict[Literal["both", "left", "right"], str]] = Field(default_factory=dict)
    return_to_source: bool = True
    goals: list[DeliveryGoal] = Field(min_length=1, max_length=100)


def build_delivery_plan(definition: DeliveryPlanDefinition, waypoints: list[dict]) -> dict:
    """Make explicit visits, keeping authored goals and waypoint tasks intact.

    round_trip sends a load to one destination. multi_stop greedily fills a
    load with nearest remaining destinations; it is not a global path solver.
    Distance is a straight-line estimate, not a Nav2 path or collision check.
    """
    by_id = {waypoint["id"]: waypoint for waypoint in waypoints}
    if not definition.object_name.strip():
        raise ValueError("Enter an object name")
    arm_tasks = definition.task_mode == "by_arms"
    if arm_tasks and definition.capacity > 2:
        raise ValueError("Arm-based manipulation supports one or two items per load")
    if len(by_id) != len(waypoints):
        raise ValueError("Waypoint IDs must be unique")
    if definition.source_id not in by_id:
        raise ValueError("Pickup waypoint no longer exists")
    goal_ids = [goal.waypoint_id for goal in definition.goals]
    if len(set(goal_ids)) != len(goal_ids):
        raise ValueError("Use one goal row per destination")
    if definition.source_id in goal_ids:
        raise ValueError("Pickup and delivery waypoints must be different")
    for waypoint_id in [definition.source_id, *goal_ids]:
        waypoint = by_id.get(waypoint_id)
        if waypoint is None:
            raise ValueError(f"Destination waypoint {waypoint_id} no longer exists")
        pose = waypoint.get("pose", {})
        if pose.get("frame_id", "map") != "map" or not all(
            isinstance(pose.get(key), (int, float)) and isfinite(pose[key])
            for key in ("x", "y")
        ):
            raise ValueError(f"Waypoint {waypoint_id} needs a valid map pose")
    total = sum(goal.quantity for goal in definition.goals)
    if total > 10000:
        raise ValueError("A plan supports at most 10,000 items")

    remaining = {goal.waypoint_id: goal.quantity for goal in definition.goals}
    visits = []
    trips = 0

    def distance(first, second):
        a, b = by_id[first]["pose"], by_id[second]["pose"]
        return hypot(a["x"] - b["x"], a["y"] - b["y"])

    payload = {}

    def task_path(waypoint_id, mode):
        reference = definition.task_variants.get(waypoint_id, {}).get(mode, "").strip()
        waypoint = by_id[waypoint_id]
        default = waypoint.get("local_bt", "")
        if not reference:
            return ""
        if reference == "@default":
            return default
        paths = list(dict.fromkeys([default, *waypoint.get("local_bt_files", [])]))
        matches = [path for path in paths if path and path.rsplit("/", 1)[-1] == reference]
        if len(matches) != 1:
            raise ValueError(f"{waypoint_id}: {mode} task {reference} is missing or ambiguous; select its task again")
        return matches[0]

    def visit(waypoint_id, role, quantity, arms=(), load=None):
        before = dict(payload)
        if role == "pickup":
            payload.update(load or {})
        elif role == "delivery":
            for arm in arms:
                if payload.pop(arm, None) != waypoint_id:
                    raise ValueError("Delivery hand does not match its pickup allocation")
        mode = "both" if len(arms) == 2 else arms[0] if arms else "none"
        visits.append({
            "visit_id": f"visit_{len(visits) + 1}",
            "waypoint_id": waypoint_id,
            "role": role,
            "quantity": quantity,
            "trip": trips,
            "object_name": definition.object_name.strip(),
            "task_repeats": (quantity if definition.task_mode == "per_item" else 1)
            if role != "return" else 0,
            **({"arm_mode": mode, "arms": list(arms), "payload_before": before,
                "payload_after": dict(payload),
                "task_path": task_path(waypoint_id, mode) if role != "return" else ""}
               if arm_tasks else {}),
        })
        if len(visits) > 2000:
            raise ValueError("Plan exceeds 2,000 visits; reduce quantities or increase capacity")

    while any(remaining.values()):
        trips += 1
        space = definition.capacity
        current = definition.source_id
        load = []
        while space and any(remaining.values()):
            candidates = [key for key, count in remaining.items() if count]
            target = min(candidates, key=lambda key: (distance(current, key), goal_ids.index(key))) \
                if definition.strategy == "multi_stop" else candidates[0]
            quantity = min(space, remaining[target])
            load.append((target, quantity))
            remaining[target] -= quantity
            space -= quantity
            current = target
            if definition.strategy == "round_trip":
                break
        hand_load = {}
        preferred = [definition.single_arm, "left" if definition.single_arm == "right" else "right"]
        if arm_tasks:
            destinations = [target for target, quantity in load for _ in range(quantity)]
            hand_load = dict(zip(preferred, destinations))
        visit(definition.source_id, "pickup", sum(quantity for _, quantity in load), tuple(hand_load), hand_load)
        for target, quantity in load:
            arms = tuple(arm for arm, destination in hand_load.items() if destination == target)
            visit(target, "delivery", quantity, arms)
    if definition.return_to_source:
        visit(definition.source_id, "return", 0)
    distance_m = sum(distance(a["waypoint_id"], b["waypoint_id"])
                     for a, b in zip(visits, visits[1:]))
    return {
        "version": definition.version,
        "task_mode": definition.task_mode,
        "object_name": definition.object_name.strip(),
        "total_quantity": total,
        "trip_count": trips,
        "estimated_distance_m": round(distance_m, 3),
        "goals": [{
            "waypoint_id": goal.waypoint_id,
            "label": by_id[goal.waypoint_id].get("label", goal.waypoint_id),
            "quantity": goal.quantity,
            "visit_count": sum(v["role"] == "delivery" and v["waypoint_id"] == goal.waypoint_id
                               for v in visits),
        } for goal in definition.goals],
        "visits": visits,
    }
