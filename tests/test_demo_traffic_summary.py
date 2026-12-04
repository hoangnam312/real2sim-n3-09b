"""Planned diversity is separate from measured runtime completion."""
from test_demo_diversity_contracts import make_diverse_scene
from test_demo_logic import scene_fixture
from real2sim.demo_logic import evaluate_demo


def test_failure_report_still_describes_requested_diverse_traffic():
    scene = make_diverse_scene()
    report = evaluate_demo(scene, [], [], [], False, ["not connected"], False)
    assert report["success"] is False
    assert report["planned_traffic"] == {
        "vehicle_count": 20,
        "categories": {"car": 5, "van": 5, "truck": 5, "bus": 5},
        "color_count": 6, "inbound_lane_count": 4, "approach_count": 3,
    }


def test_legacy_report_does_not_gain_a_new_summary_field():
    report = evaluate_demo(scene_fixture(), [], [], [], False, [], False)
    assert "planned_traffic" not in report
