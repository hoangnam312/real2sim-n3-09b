import json
from pathlib import Path
import subprocess
import sys


def cli(*args):
    return subprocess.run(
        [sys.executable, "-m", "real2sim_carla.probe", *map(str, args)],
        capture_output=True, text=True,
    )


def build_bundle(tmp_path, road_dict):
    road = tmp_path / "road.json"
    road.write_text(json.dumps(road_dict), encoding="utf-8")
    bundle = tmp_path / "probe"
    result = cli("build", "--road", road, "--output", bundle)
    assert result.returncode == 0, result.stdout + result.stderr
    return bundle


def test_build_produces_offline_only_artifacts(tmp_path, road_dict):
    bundle = build_bundle(tmp_path, road_dict)
    manifest = json.loads((bundle / "manifest.json").read_text())
    assert manifest["runtime_status"] == "not_run"
    assert manifest["offline_valid"] is True
    assert manifest["synthetic_profile"] is True
    assert (bundle / "probe.xosc").is_file()
    assert (bundle / "probe.json").is_file()
    assert set(manifest["files"]) == {"probe.xosc", "probe.json", "road.json"}


def test_build_never_overwrites_existing_bundle(tmp_path, road_dict):
    bundle = build_bundle(tmp_path, road_dict)
    before = (bundle / "probe.xosc").read_bytes()
    result = cli("build", "--road", tmp_path / "road.json", "--output", bundle)
    assert result.returncode == 2
    assert (bundle / "probe.xosc").read_bytes() == before


def test_failed_runtime_produces_failure_artifacts(tmp_path, road_dict):
    bundle = build_bundle(tmp_path, road_dict)
    output = tmp_path / "result"
    result = cli("run", "--bundle", bundle, "--scenario-runner", tmp_path / "missing-sr", "--output", output)
    assert result.returncode == 2
    raw = json.loads((output / "run.json").read_text())
    report = json.loads((output / "compatibility.json").read_text())
    assert raw["status"] == "failed"
    assert raw["error"]
    assert report["passed"] is False
    assert (output / "results.zip").is_file()


def test_changed_bundle_is_rejected_before_runtime(tmp_path, road_dict):
    from real2sim_carla.probe import load_probe_bundle

    bundle = build_bundle(tmp_path, road_dict)
    (bundle / "probe.xosc").write_text("<OpenSCENARIO/>")
    import pytest
    with pytest.raises(ValueError, match="hash"):
        load_probe_bundle(bundle)
