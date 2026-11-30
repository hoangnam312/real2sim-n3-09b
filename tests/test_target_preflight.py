from pathlib import Path
import subprocess

import pytest


def git(root, *args):
    return subprocess.run(["git", "-C", str(root), *args], capture_output=True, text=True, check=True)


def checkout(tmp_path):
    root = tmp_path / "sr"
    root.mkdir()
    git(root, "init", "-b", "test")
    git(root, "config", "user.name", "Probe test")
    git(root, "config", "user.email", "probe@example.invalid")
    (root / "scenario_runner.py").write_text("# local preflight fixture, not actual ScenarioRunner\n")
    git(root, "add", "scenario_runner.py")
    git(root, "commit", "-m", "fixture")
    git(root, "tag", "v0.9.16")
    return root


def test_target_preflight_rejects_dirty_scenario_runner(tmp_path, monkeypatch):
    import real2sim_carla.target_runtime as runtime

    root = checkout(tmp_path)
    monkeypatch.setattr(runtime, "SCENARIO_RUNNER_COMMIT", git(root, "rev-parse", "HEAD").stdout.strip(), raising=False)
    runtime.check_scenario_runner(root)
    (root / "scenario_runner.py").write_text("# modified\n")
    with pytest.raises(ValueError, match="unmodified"):
        runtime.check_scenario_runner(root)


def test_target_preflight_rejects_other_commit(tmp_path, monkeypatch):
    import real2sim_carla.target_runtime as runtime

    root = checkout(tmp_path)
    monkeypatch.setattr(runtime, "SCENARIO_RUNNER_COMMIT", git(root, "rev-parse", "HEAD").stdout.strip(), raising=False)
    (root / "scenario_runner.py").write_text("# next release\n")
    git(root, "add", "scenario_runner.py")
    git(root, "commit", "-m", "other version")
    with pytest.raises(ValueError, match="v0.9.16"):
        runtime.check_scenario_runner(root)


def test_local_tag_cannot_impersonate_official_release(tmp_path):
    from real2sim_carla.target_runtime import check_scenario_runner

    with pytest.raises(ValueError, match="official|release|commit"):
        check_scenario_runner(checkout(tmp_path))


def test_full_map_identity_is_checked():
    from real2sim_carla.target_runtime import validate_map_identity

    validate_map_identity("/Game/A/Town01", "/Game/A/Town01")
    with pytest.raises(ValueError, match="map"):
        validate_map_identity("/Game/A/Town01", "/Game/B/Town01")
