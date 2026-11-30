import copy

import pytest


def make_run(probe, offset=0.0):
    """Synthetic observations for algorithm tests, explicitly NOT CARLA evidence."""
    return {
        "schema_version": 1,
        "scenario_hash": probe.scenario_hash,
        "evidence_type": "synthetic",
        "carla_version": "0.9.16",
        "scenario_runner_version": "v0.9.16",
        "status": "completed",
        "fixed_delta_seconds": 0.05,
        "action_start_times": {"ego": 0.3, "lead": 0.3},
        "clock_anchor": {"frame": 200, "world_time": 15.0, "game_time": 5.3},
        "terminal_status": "SUCCESS",
        "time_origin": "ScenarioRunner ACTION START blackboard; no fitted offset",
        "vehicles": {k: v.vehicle.model_dump() for k, v in probe.actors.items()},
        "samples": [
            dict(s.model_dump(), role=role, frame=100 + i, world_time=10.0 + s.t,
                 x=s.x + offset)
            for role, actor in probe.actors.items()
            for i, s in enumerate(actor.samples)
        ],
        "error": None,
    }


def build(road_dict):
    from real2sim.compatibility import build_probe_scenario
    from real2sim.models import RoadProfile
    return build_probe_scenario(RoadProfile.model_validate(road_dict))


def test_exact_synthetic_trajectory_has_zero_error_but_cannot_pass_gate(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    report = evaluate_probe(probe, ProbeRun.model_validate(make_run(probe)))
    assert report.actors["ego"].ade == 0.0
    assert report.actors["lead"].coverage == 1.0
    assert not report.passed
    assert "SYNTHETIC_EVIDENCE" in report.reasons


def test_constant_one_metre_error_is_measured_without_alignment(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    report = evaluate_probe(probe, ProbeRun.model_validate(make_run(probe, 1.0)))
    assert report.actors["ego"].ade == pytest.approx(1.0)
    assert report.actors["lead"].final_position_error == pytest.approx(1.0)


@pytest.mark.parametrize("change", ["hash", "actor", "time", "frame", "bbox", "world_time"])
def test_wrong_identity_or_malformed_observations_are_rejected(road_dict, change):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    if change == "hash":
        raw["scenario_hash"] = "0" * 64
    elif change == "actor":
        raw["samples"] = [s for s in raw["samples"] if s["role"] != "lead"]
    elif change == "time":
        raw["samples"][3]["t"] = raw["samples"][2]["t"]
    elif change == "frame":
        raw["samples"][3]["frame"] = raw["samples"][2]["frame"]
    elif change == "bbox":
        raw["vehicles"]["ego"]["length"] = 5.5
    else:
        raw["samples"][3]["world_time"] += 0.2
    with pytest.raises(ValueError):
        evaluate_probe(probe, ProbeRun.model_validate(raw))


def test_more_than_five_percent_missing_time_is_incomplete(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    raw["samples"] = [s for s in raw["samples"] if not 1.0 <= s["t"] < 2.0]
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert report.actors["ego"].coverage == pytest.approx(81 / 101)
    assert not report.actors["ego"].complete
    assert not report.passed


def test_failed_run_without_samples_is_a_failed_report(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    raw.update(status="failed", samples=[], error="CARLA API is not installed")
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert not report.passed
    assert "RUNTIME_FAILED" in report.reasons
    assert report.actors["ego"].ade is None


def test_wrong_runtime_version_is_never_a_pass(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    raw["carla_version"] = "0.9.15"
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert "TARGET_VERSION_MISMATCH" in report.reasons
    assert not report.passed


def test_action_markers_must_match_measured_clock_anchor(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    road_dict["captured"] = True
    probe = build(road_dict)
    raw = make_run(probe)
    raw.update(evidence_type="carla", action_start_times={"ego": 9999, "lead": 9999}, time_origin="unavailable")
    with pytest.raises(ValueError, match="clock|origin|marker"):
        evaluate_probe(probe, ProbeRun.model_validate(raw))


def test_all_actors_must_use_one_measured_frame_clock(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    for sample in raw["samples"]:
        if sample["role"] == "lead":
            sample["frame"] += 5000
    with pytest.raises(ValueError, match="clock|frame"):
        evaluate_probe(probe, ProbeRun.model_validate(raw))


def test_missing_endpoint_observations_fail_even_with_98_percent_coverage(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    raw["samples"] = [s for s in raw["samples"] if 0 < s["t"] < 5]
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert report.actors["ego"].coverage == pytest.approx(99 / 101)
    assert not report.actors["ego"].complete


def test_tree_failure_cannot_be_a_runtime_success(road_dict):
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    probe = build(road_dict)
    raw = make_run(probe)
    raw["terminal_status"] = "FAILURE"
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert "RUNTIME_TREE_NOT_SUCCESS" in report.reasons


def test_complete_consistent_contract_fixture_exercises_gate_acceptance(road_dict):
    """Unit-test the accept branch; this fixture is not saved as CARLA evidence."""
    from real2sim.probe_results import evaluate_probe
    from real2sim.models import ProbeRun

    road_dict["captured"] = True
    probe = build(road_dict)
    raw = make_run(probe)
    raw["evidence_type"] = "carla"
    report = evaluate_probe(probe, ProbeRun.model_validate(raw))
    assert report.passed
    assert report.reasons == []
