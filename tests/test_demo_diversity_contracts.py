"""Offline diversity contracts; synthetic inputs are not runtime evidence."""
import copy

from lxml import etree
import pytest
from pydantic import ValidationError

from real2sim.demo_exporter import export_demo_xml
from real2sim.demo_models import DemoActor, DemoConfig, DemoScene
from real2sim.exporter import validate_xml


def make_diverse_payload():
    routes = {
        f"route_{i}": {
            "route_id": f"route_{i}", "lane_key": f"lane_{i}",
            "approach_id": f"approach_{i % 3}",
            "points": [dict(x=0, y=i * 5, z=0, yaw=0, lane_width=4),
                       dict(x=200, y=i * 5, z=0, yaw=0, lane_width=4)],
            "conflict_s": 100, "speed_limit_mps": 12,
        } for i in range(4)
    }
    colors = [(0, 90, 255), (255, 30, 30), (0, 160, 70), (255, 180, 0),
              (150, 0, 255), (0, 200, 200)]
    actors = [dict(
        role=["ego", "intruder"][i] if i < 2 else f"traffic_{i}",
        route_id=f"route_{i % 4}", start_s=10 + i * 4,
        target_speed=6, activation_time=0, reaction_delay=0.5,
        vehicle=dict(blueprint="vehicle.test.model", length=5, width=2, height=2,
                     bbox_offset=(0, 0, 1)),
        color=colors[i % 6], vehicle_category=["car", "van", "truck", "bus"][i % 4],
    ) for i in range(20)]
    return dict(map_name="Town10HD_Opt", junction_id=1,
                config=dict(seed=19, vehicle_count=20, traffic_layout="multidirectional"),
                routes=routes, actors=actors, conflict_location=(100, 0, 0))


def make_diverse_scene():
    return DemoScene.model_validate(make_diverse_payload())


@pytest.fixture
def diverse_payload():
    return make_diverse_payload()


@pytest.mark.parametrize("count", [20, 30])
def test_multidirectional_count_boundaries(count):
    assert DemoConfig(seed=1, vehicle_count=count, traffic_layout="multidirectional").vehicle_count == count


@pytest.mark.parametrize("layout,count", [("legacy_two_route", 31), ("multidirectional", 19),
                                         ("multidirectional", 31)])
def test_rejects_unsupported_traffic_counts(layout, count):
    with pytest.raises(ValidationError):
        DemoConfig(seed=1, vehicle_count=count, traffic_layout=layout)


def test_diverse_fields_survive_json_and_export_all_categories(diverse_payload):
    scene = DemoScene.model_validate(diverse_payload)
    scene = DemoScene.model_validate_json(scene.model_dump_json())
    assert scene.routes["route_2"].lane_key == "lane_2"
    assert scene.routes["route_2"].approach_id == "approach_2"
    xml = export_demo_xml(scene)
    validate_xml(xml)
    vehicles = etree.fromstring(xml).xpath("Entities/ScenarioObject/Vehicle")
    assert [v.get("vehicleCategory") for v in vehicles[:4]] == ["car", "van", "truck", "bus"]
    assert [v.xpath("Properties/Property[@name='color']/@value")[0] for v in vehicles[:6]] == [
        "0,90,255", "255,30,30", "0,160,70", "255,180,0", "150,0,255", "0,200,200"]


@pytest.mark.parametrize("color", [(-1, 0, 0), (0, 256, 0), (0, 0, 1.5),
                                    (True, 0, 0), ("1", 0, 0), (0, 0), (0, 0, 0, 0)])
def test_rejects_invalid_rgb_components(diverse_payload, color):
    actor = diverse_payload["actors"][0]
    actor["color"] = color
    with pytest.raises(ValidationError):
        DemoActor.model_validate(actor)


def test_rgb_extremes_are_exported_without_normalization(diverse_payload):
    diverse_payload["actors"][0]["color"] = (0, 255, 0)
    root = etree.fromstring(export_demo_xml(DemoScene.model_validate(diverse_payload)))
    assert root.xpath("Entities/ScenarioObject[@name='ego']/Vehicle/Properties/Property[@name='color']/@value") == ["0,255,0"]


@pytest.mark.parametrize("missing", ["lane_key", "approach_id"])
def test_active_routes_require_lane_and_approach_metadata(diverse_payload, missing):
    diverse_payload["routes"]["route_0"].pop(missing)
    with pytest.raises(ValidationError, match="lane|approach"):
        DemoScene.model_validate(diverse_payload)


def test_turn_routes_from_same_lane_do_not_inflate_lane_diversity(diverse_payload):
    diverse_payload["routes"]["route_3"]["lane_key"] = "lane_0"
    with pytest.raises(ValidationError, match="lane"):
        DemoScene.model_validate(diverse_payload)


def test_unused_route_does_not_satisfy_diversity(diverse_payload):
    diverse_payload["routes"]["unused"] = dict(
        copy.deepcopy(diverse_payload["routes"]["route_3"]),
        route_id="unused", lane_key="unused", approach_id="unused")
    for actor in diverse_payload["actors"]:
        if actor["route_id"] == "route_3":
            actor["route_id"] = "route_0"
    with pytest.raises(ValidationError, match="lane"):
        DemoScene.model_validate(diverse_payload)


def test_rejects_only_two_approaches(diverse_payload):
    for i, route in enumerate(diverse_payload["routes"].values()):
        route["approach_id"] = f"approach_{i % 2}"
    with pytest.raises(ValidationError, match="approach"):
        DemoScene.model_validate(diverse_payload)


def test_rejects_majority_on_one_lane_even_with_four_active_lanes(diverse_payload):
    for actor in diverse_payload["actors"][4:15]:
        actor["route_id"] = "route_0"
    with pytest.raises(ValidationError, match="half|lane"):
        DemoScene.model_validate(diverse_payload)


@pytest.mark.parametrize("category", ["car", "van", "truck", "bus"])
def test_each_vehicle_category_is_required(diverse_payload, category):
    for actor in diverse_payload["actors"]:
        if actor["vehicle_category"] == category:
            actor["vehicle_category"] = "car" if category != "car" else "van"
    with pytest.raises(ValidationError, match="categor"):
        DemoScene.model_validate(diverse_payload)


@pytest.mark.parametrize("replacement", [None, (255, 255, 255), (0, 90, 255)])
def test_six_distinct_explicit_nonwhite_colors_are_required(diverse_payload, replacement):
    for actor in diverse_payload["actors"]:
        if actor["color"] == (0, 200, 200):
            actor["color"] = replacement
    with pytest.raises(ValidationError, match="color"):
        DemoScene.model_validate(diverse_payload)


def test_every_multidirectional_actor_requires_explicit_color(diverse_payload):
    diverse_payload["actors"][0].pop("color")
    with pytest.raises(ValidationError, match="color"):
        DemoScene.model_validate(diverse_payload)


@pytest.mark.parametrize("offset", [float("nan"), float("inf"), -float("inf")])
def test_lane_offset_rejects_nonfinite_values(diverse_payload, offset):
    diverse_payload["actors"][0]["lane_offset"] = offset
    with pytest.raises(ValidationError):
        DemoActor.model_validate(diverse_payload["actors"][0])


def test_corridor_and_offset_survive_scene_serialization(diverse_payload):
    points = diverse_payload["routes"]["route_0"]["points"]
    diverse_payload["routes"]["route_0"]["corridor_points"] = points
    diverse_payload["routes"]["route_0"]["corridor_lane_keys"] = ["lane_0", "lane_adjacent"]
    diverse_payload["actors"][0]["lane_offset"] = -1.75
    scene = DemoScene.model_validate_json(DemoScene.model_validate(diverse_payload).model_dump_json())
    assert scene.actors[0].lane_offset == -1.75
    assert scene.routes["route_0"].corridor_points == scene.routes["route_0"].points
    assert scene.routes["route_0"].corridor_lane_keys == ["lane_0", "lane_adjacent"]


@pytest.mark.parametrize("count", [0, 1])
def test_present_corridor_requires_at_least_two_points(diverse_payload, count):
    diverse_payload["routes"]["route_0"]["corridor_points"] = diverse_payload["routes"]["route_0"]["points"][:count]
    with pytest.raises(ValidationError):
        DemoScene.model_validate(diverse_payload)
