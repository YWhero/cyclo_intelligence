from collections import defaultdict

import pytest
from fastapi import FastAPI
from fastapi.testclient import TestClient
from pydantic import ValidationError

from supervisor_api.mission_planning import DeliveryPlanDefinition, build_delivery_plan
from supervisor_api import navigation_missions as missions


WAYPOINTS = [{"id": key, "label": key, "pose": {"frame_id": "map", "x": x, "y": 0}}
             for key, x in [("S", 0), ("A", 1), ("B", 3), ("C", 4)]]


def definition(**patch):
    return DeliveryPlanDefinition(**{
        "object_name": "pad", "source_id": "S", "capacity": 2,
        "goals": [{"waypoint_id": key, "quantity": quantity}
                  for key, quantity in [("A", 3), ("B", 2), ("C", 1)]], **patch,
    })


@pytest.mark.parametrize("strategy,trips", [("round_trip", 4), ("multi_stop", 3)])
def test_exact_goals_and_capacity(strategy, trips):
    plan = build_delivery_plan(definition(strategy=strategy), WAYPOINTS)
    assert plan["trip_count"] == trips
    assert plan["total_quantity"] == 6
    assert len({v["visit_id"] for v in plan["visits"]}) == len(plan["visits"])
    delivered = defaultdict(int)
    payload = 0
    for visit in plan["visits"]:
        if visit["role"] == "pickup":
            assert payload == 0
            payload += visit["quantity"]
            assert 0 < payload <= 2
        elif visit["role"] == "delivery":
            payload -= visit["quantity"]
            assert payload >= 0
            delivered[visit["waypoint_id"]] += visit["quantity"]
        else:
            assert visit["task_repeats"] == 0
    assert payload == 0
    assert dict(delivered) == {"A": 3, "B": 2, "C": 1}
    assert plan["visits"][-1]["role"] == "return"


def test_partial_load_and_batch_tasks():
    plan = build_delivery_plan(definition(capacity=2, task_mode="per_visit", return_to_source=False), WAYPOINTS)
    assert plan["visits"][2]["quantity"] == 1
    assert all(v["task_repeats"] == 1 for v in plan["visits"])
    assert plan["visits"][-1]["role"] == "delivery"


@pytest.mark.parametrize("patch", [
    {"source_id": "missing"}, {"object_name": "   "},
    {"goals": [{"waypoint_id": "S", "quantity": 1}]},
    {"goals": [{"waypoint_id": "A", "quantity": 1}] * 2},
    {"goals": [{"waypoint_id": "missing", "quantity": 1}]},
])
def test_invalid_references(patch):
    with pytest.raises(ValueError):
        build_delivery_plan(definition(**patch), WAYPOINTS)


@pytest.mark.parametrize("quantity", [0, -1, 1.5, True])
def test_non_integer_or_non_positive_quantity(quantity):
    with pytest.raises(ValidationError):
        definition(goals=[{"waypoint_id": "A", "quantity": quantity}])


def test_saved_plan_preview_and_revision_guard(monkeypatch, tmp_path):
    monkeypatch.setattr(missions, "NAVIGATION_DATA_ROOT", tmp_path)
    app = FastAPI()
    app.include_router(missions.router)
    client = TestClient(app)
    config = definition().model_dump()
    response = client.post("/navigation/missions/factory/plan", json={
        "definition": config, "waypoints": WAYPOINTS,
    })
    assert response.status_code == 200
    assert not list(tmp_path.iterdir())  # Preview creates no mission or run.
    saved = client.post("/navigation/missions/factory?mission_name=delivery", json={
        "waypoints": WAYPOINTS, "metadata": {"delivery_plan": config, "route_repeat_count": 9},
    })
    assert saved.status_code == 200, saved.text
    revision = saved.json()["revision"]
    loaded = client.get("/navigation/missions/factory?mission_name=delivery").json()
    assert loaded["metadata"]["delivery_plan"] == config
    run_plan = client.post("/navigation/missions/factory/plan?mission_name=delivery", json={"expected_revision": revision})
    assert run_plan.json() == response.json()
    stale = client.post("/navigation/missions/factory/plan?mission_name=delivery", json={"expected_revision": revision - 1})
    assert stale.status_code == 409


def test_bounded_visit_count():
    with pytest.raises(ValueError, match="2,000 visits"):
        build_delivery_plan(definition(capacity=1, goals=[{"waypoint_id": "A", "quantity": 1001}]), WAYPOINTS)


def arm_waypoints():
    return [{**point, "local_bt": f'locals/{point["id"]}/main.xml',
             "local_bt_files": [f'locals/{point["id"]}/{mode}.xml' for mode in ("both", "left", "right")]}
            for point in WAYPOINTS]


def arm_definition(**patch):
    return definition(version=2, task_mode="by_arms", task_variants={
        key: {mode: f"{mode}.xml" for mode in ("both", "left", "right")}
        for key in ("S", "A", "B", "C")
    }, **patch)


def test_three_items_use_both_arms_then_the_same_single_arm_once_per_visit():
    plan = build_delivery_plan(arm_definition(goals=[{"waypoint_id": "A", "quantity": 3}]), arm_waypoints())
    visits = plan["visits"]
    assert [(v["role"], v["quantity"], v["arm_mode"], v["task_repeats"]) for v in visits] == [
        ("pickup", 2, "both", 1), ("delivery", 2, "both", 1),
        ("pickup", 1, "right", 1), ("delivery", 1, "right", 1), ("return", 0, "none", 0),
    ]
    assert visits[0]["task_path"] == "locals/S/both.xml"
    assert visits[2]["task_path"] == "locals/S/right.xml"
    assert visits[3]["task_path"] == "locals/A/right.xml"
    assert visits[2]["payload_after"] == visits[3]["payload_before"] == {"right": "A"}
    assert all(not v["payload_after"] for v in visits if v["role"] == "delivery")
    assert plan["goals"][0]["visit_count"] == 2


def test_single_left_arm_and_split_deliveries_keep_payload_hand_identity():
    plan = build_delivery_plan(arm_definition(single_arm="left", strategy="multi_stop", goals=[
        {"waypoint_id": "A", "quantity": 1}, {"waypoint_id": "B", "quantity": 1},
    ]), arm_waypoints())
    pickup, first, second, _ = plan["visits"]
    assert pickup["arms"] == ["left", "right"]
    assert first["arms"] == ["left"]
    assert first["payload_after"] == {"right": "B"}
    assert second["arms"] == ["right"]
    assert second["payload_after"] == {}


def test_arm_task_binding_is_explicit_and_survives_folder_changes():
    config = arm_definition(goals=[{"waypoint_id": "A", "quantity": 1}])
    points = arm_waypoints()
    for point in points:
        point["local_bt_files"] = [path.replace("locals/", "locals/renamed_") for path in point["local_bt_files"]]
    plan = build_delivery_plan(config, points)
    assert plan["visits"][0]["task_path"] == "locals/renamed_S/right.xml"
    config.task_variants["S"]["right"] = "@default"
    assert build_delivery_plan(config, points)["visits"][0]["task_path"] == "locals/S/main.xml"
    config.task_variants["S"].pop("right")
    assert build_delivery_plan(config, points)["visits"][0]["task_path"] == ""
    config.task_variants["S"]["right"] = "missing.xml"
    with pytest.raises(ValueError, match="missing or ambiguous"):
        build_delivery_plan(config, points)


def test_arm_capacity_cannot_exceed_two():
    with pytest.raises(ValueError, match="one or two items"):
        build_delivery_plan(arm_definition(capacity=3), arm_waypoints())
