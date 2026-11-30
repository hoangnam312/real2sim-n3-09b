import copy
import math

import pytest
from lxml import etree
from pydantic import ValidationError


def test_probe_has_two_time_stamped_trajectories(road_dict):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.models import RoadProfile

    probe = build_probe_scenario(RoadProfile.model_validate(road_dict))
    assert set(probe.actors) == {"ego", "lead"}
    for actor in probe.actors.values():
        assert len(actor.samples) == 101
        assert actor.samples[0].t == 0.0
        assert actor.samples[-1].t == 5.0
        assert actor.samples[-1].x - actor.samples[0].x == pytest.approx(25.0)
        assert all(s.speed == 5.0 for s in actor.samples)
    rear = probe.actors["ego"].samples[0]
    front = probe.actors["lead"].samples[0]
    # Same bbox offset for both cars: centre separation = 20 + 2.4 + 2.4.
    assert front.x - rear.x == pytest.approx(24.8)
    assert rear.x == pytest.approx(7.3)  # 5m road-end margin + half length - bbox offset


def test_xml_is_schema_valid_and_matches_reference(road_dict):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.exporter import export_probe_xml, validate_xml
    from real2sim.models import RoadProfile

    probe = build_probe_scenario(RoadProfile.model_validate(road_dict))
    xml = export_probe_xml(probe)
    validate_xml(xml)
    root = etree.fromstring(xml)
    assert root.find("FileHeader").get("revMajor") == "1"
    assert root.find("FileHeader").get("revMinor") == "0"
    assert root.find("FileHeader").get("description").startswith("CARLA:")
    for role in ("ego", "lead"):
        group = root.find(f".//ManeuverGroup[@name='{role}_group']")
        vertices = group.findall(".//Vertex")
        assert len(vertices) == 101
        assert float(vertices[-1].get("time")) == 5.0
        for vertex, sample in zip(vertices, probe.actors[role].samples):
            pos = vertex.find("Position/WorldPosition")
            assert float(pos.get("x")) == pytest.approx(sample.x)
            assert float(pos.get("y")) == pytest.approx(sample.y)
            assert float(pos.get("h")) == pytest.approx(sample.yaw)
    modules = root.findall(".//Property[@name='module']")
    assert len(modules) == 2
    assert all("simple_vehicle_control" in p.get("value") for p in modules)
    assert not root.findall(".//ActivateControllerAction")


def test_invalid_xml_is_rejected(road_dict):
    from real2sim.exporter import validate_xml

    with pytest.raises(ValueError, match="schema"):
        validate_xml(b"<OpenSCENARIO/>")


@pytest.mark.parametrize("change", ["short", "narrow", "curve", "nonfinite", "version"])
def test_unsuitable_profile_is_rejected(road_dict, change):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.models import RoadProfile

    raw = copy.deepcopy(road_dict)
    if change == "short":
        raw["points"] = raw["points"][:40]
    elif change == "narrow":
        for point in raw["points"]:
            point["lane_width"] = 1.0
    elif change == "curve":
        raw["points"][50]["yaw"] = math.radians(6)
    elif change == "nonfinite":
        raw["points"][3]["x"] = float("nan")
    else:
        raw["carla_version"] = "0.9.15"
    with pytest.raises((ValueError, ValidationError)):
        build_probe_scenario(RoadProfile.model_validate(raw))


def test_rotated_profile_preserves_gap_and_origin_offset(road_dict):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.models import RoadProfile

    for point in road_dict["points"]:
        point["x"], point["y"] = 10.0, point["x"] + 20.0
        point["yaw"] = math.pi / 2
    probe = build_probe_scenario(RoadProfile.model_validate(road_dict))
    ego = probe.actors["ego"].samples[0]
    lead = probe.actors["lead"].samples[0]
    assert ego.x == pytest.approx(10.0)
    assert ego.y == pytest.approx(27.3)
    assert lead.y - ego.y == pytest.approx(24.8)


def test_initial_footprint_uses_blueprint_bbox_offset(road_dict):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.models import RoadProfile

    road_dict["vehicles"]["lead"]["bbox_offset"][0] = -0.4
    probe = build_probe_scenario(RoadProfile.model_validate(road_dict))
    ego = probe.actors["ego"].samples[0]
    lead = probe.actors["lead"].samples[0]
    assert (lead.x - 0.4 - 2.4) - (ego.x + 0.1 + 2.4) == pytest.approx(20.0)
