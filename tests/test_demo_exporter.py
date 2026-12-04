"""Offline demo artifact contracts; these tests are not CARLA evidence."""
import hashlib
import json
import math

from lxml import etree
import pytest

from real2sim.demo_exporter import export_demo_xml
from real2sim.exporter import validate_xml
from real2sim_carla.demo_bundle import build_demo_bundle, load_demo_bundle


@pytest.fixture
def demo_scene():
    from real2sim.demo_models import DemoActor, DemoConfig, DemoRoute, DemoScene
    from real2sim.models import RoadPoint, VehicleSpec

    vehicle = VehicleSpec(blueprint="vehicle.tesla.model3", length=4.5, width=1.8,
                          height=1.5, bbox_offset=(0, 0, 0.7))
    def point(x, y, yaw):
        return RoadPoint(x=x, y=y, z=0.1, yaw=yaw, lane_width=3.5)
    routes = {
        "main": DemoRoute(route_id="main", points=[point(-100, 0, 0), point(0, 0, 0),
                                                  point(100, 0, 0)], conflict_s=100, speed_limit_mps=10),
        "cross": DemoRoute(route_id="cross", points=[point(0, -100, math.pi/2),
                                                    point(0, 0, math.pi/2), point(0, 100, math.pi/2)],
                           conflict_s=100, speed_limit_mps=10),
    }
    actors = [DemoActor(role=role, route_id=route_id, start_s=start,
                        target_speed=speed, activation_time=0, reaction_delay=0.5,
                        predecessor=predecessor, vehicle=vehicle)
              for role, route_id, start, speed, predecessor in (
                  ("ego", "main", 30, 6, None), ("intruder", "cross", 10, 15, None),
                  ("traffic_custom_7", "main", 15, 6, "ego"))]
    return DemoScene(map_name="/Game/Carla/Maps/Town10HD_Opt", junction_id=12,
                     config=DemoConfig(vehicle_count=3, duration=60, seed=19),
                     routes=routes, actors=actors, conflict_location=(0, 0, 0.1))


def test_export_preserves_actor_roles_positions_and_physical_controller(demo_scene):
    xml = export_demo_xml(demo_scene)
    validate_xml(xml)
    root = etree.fromstring(xml)
    assert root.find("FileHeader").get("description").startswith("CARLA:")
    assert root.find("RoadNetwork/LogicFile").get("filepath") == "Town10HD_Opt"
    assert root.xpath("Entities/ScenarioObject/@name") == ["ego", "intruder", "traffic_custom_7"]
    assert root.xpath(".//Property[@name='module']/@value") == ["npc_vehicle_control"] * 3
    assert root.xpath("Entities/ScenarioObject/Vehicle/Properties/Property[@name='color']/@value") == [
        "0,90,255", "255,30,30", "180,180,180"]
    positions = root.xpath("Storyboard/Init/Actions/Private/PrivateAction/TeleportAction/Position/WorldPosition")
    assert [(float(p.get("x")), float(p.get("y"))) for p in positions] == [(-70, 0), (0, -90), (-85, 0)]
    assert [float(p.get("z")) for p in positions] == pytest.approx([0.15, 0.15, 0.15])
    assert len(root.xpath(".//TeleportAction")) == 3
    assert root.xpath("Storyboard/Init//AbsoluteTargetSpeed/@value") == ["0"] * 3


def test_horizon_only_xml_avoids_broken_sr_route_constructor_and_speed_overrides(demo_scene):
    root = etree.fromstring(export_demo_xml(demo_scene))
    assert not root.xpath(".//Vertex[@time] | .//Timing | .//FollowTrajectoryAction")
    # v0.9.16 ChangeActorWaypoints unconditionally evaluates len(times),
    # whereas AssignRouteAction supplies None. Runtime binds validated routes
    # directly to ActorControl.update_waypoints, bypassing that broken atomic.
    assert not root.xpath(".//RoutingAction")
    assert len(root.xpath(".//Event")) == 3
    for event in root.xpath(".//Event"):
        if event.xpath(".//AbsoluteTargetSpeed"):
            trigger = event.find("StartTrigger/ConditionGroup/Condition/ByValueCondition/SimulationTimeCondition")
            assert float(trigger.get("value")) > 60
    assert all(float(p.get("value")) > 60 for p in root.xpath(".//StopTrigger//SimulationTimeCondition"))


def test_bundle_roundtrip_persists_seed_and_rejects_existing_output(demo_scene, tmp_path):
    output = build_demo_bundle(demo_scene, tmp_path / "bundle")
    assert load_demo_bundle(output) == demo_scene
    assert load_demo_bundle(output).map_name == "/Game/Carla/Maps/Town10HD_Opt"
    manifest = json.loads((output / "manifest.json").read_text())
    assert manifest["runtime_status"] == "not_run"
    assert manifest["requires_runtime"] == "real2sim_carla.demo_runtime"
    assert manifest["standalone_openscenario"] is False
    assert set(manifest["files"]) == {"scene.json", "demo.xosc"}
    original = {p.name: p.read_bytes() for p in output.iterdir()}
    with pytest.raises(FileExistsError):
        build_demo_bundle(demo_scene, output)
    assert original == {p.name: p.read_bytes() for p in output.iterdir()}


@pytest.mark.parametrize("name", ["scene.json", "demo.xosc"])
def test_bundle_rejects_hash_tampering(demo_scene, tmp_path, name):
    output = build_demo_bundle(demo_scene, tmp_path / "bundle")
    with (output / name).open("ab") as target:
        target.write(b" ")
    with pytest.raises(ValueError, match="hash"):
        load_demo_bundle(output)


def test_bundle_rejects_rehashed_xml_that_disagrees_with_scene(demo_scene, tmp_path):
    output = build_demo_bundle(demo_scene, tmp_path / "bundle")
    path = output / "demo.xosc"
    path.write_bytes(path.read_bytes().replace(b'npc_vehicle_control', b'simple_vehicle_control'))
    manifest_path = output / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["files"]["demo.xosc"] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="reference|regenerated"):
        load_demo_bundle(output)


def test_bundle_rejects_rehashed_schema_invalid_xml(demo_scene, tmp_path):
    output = build_demo_bundle(demo_scene, tmp_path / "bundle")
    path = output / "demo.xosc"
    path.write_bytes(b"<OpenSCENARIO/>")
    manifest_path = output / "manifest.json"
    manifest = json.loads(manifest_path.read_text())
    manifest["files"]["demo.xosc"] = hashlib.sha256(path.read_bytes()).hexdigest()
    manifest_path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="schema"):
        load_demo_bundle(output)


def test_legacy_bundle_without_diversity_fields_keeps_exact_xml(demo_scene, tmp_path):
    # Captured before adding diversity contracts: the old three-actor fixture's XML.
    xml = export_demo_xml(demo_scene)
    assert hashlib.sha256(xml).hexdigest() == "2e2c11fe3fd85057198978c87fd24c2bd753e1e00745c8381adfb1042eaec305"
    output = build_demo_bundle(demo_scene, tmp_path / "legacy")
    payload = json.loads((output / "scene.json").read_text())
    payload["config"].pop("traffic_layout", None)
    for actor in payload["actors"]:
        actor.pop("color", None)
        actor.pop("vehicle_category", None)
        actor.pop("lane_offset", None)
    for route in payload["routes"].values():
        route.pop("lane_key", None)
        route.pop("approach_id", None)
        route.pop("corridor_points", None)
        route.pop("corridor_lane_keys", None)
    scene_bytes = json.dumps(payload).encode("utf-8")
    (output / "scene.json").write_bytes(scene_bytes)
    manifest = json.loads((output / "manifest.json").read_text())
    manifest["files"]["scene.json"] = hashlib.sha256(scene_bytes).hexdigest()
    (output / "manifest.json").write_text(json.dumps(manifest))
    loaded = load_demo_bundle(output)
    assert loaded.config.traffic_layout == "legacy_two_route"
    assert all(actor.color is None and actor.vehicle_category == "car" for actor in loaded.actors)
    assert export_demo_xml(loaded) == xml


@pytest.mark.parametrize("role,offset,want", [
    ("ego", 1.25, (-70, 1.25)),
    ("intruder", 1.25, (-1.25, -90)),
    ("intruder", -1.25, (1.25, -90)),
])
def test_lateral_offset_rotates_initial_spawn_with_route_yaw(demo_scene, role, offset, want):
    actor = next(actor for actor in demo_scene.actors if actor.role == role)
    actor.lane_offset = offset
    root = etree.fromstring(export_demo_xml(demo_scene))
    position = root.xpath(
        f"Storyboard/Init/Actions/Private[@entityRef='{role}']/PrivateAction/TeleportAction/Position/WorldPosition")[0]
    assert (float(position.get("x")), float(position.get("y"))) == pytest.approx(want)
    assert float(position.get("z")) == pytest.approx(0.15)
