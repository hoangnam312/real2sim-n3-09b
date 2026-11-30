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


def test_target_preflight_rejects_dirty_scenario_runner(tmp_path):
    from real2sim_carla.target_runtime import check_scenario_runner

    root = checkout(tmp_path)
    check_scenario_runner(root)
    (root / "scenario_runner.py").write_text("# modified\n")
    with pytest.raises(ValueError, match="unmodified"):
        check_scenario_runner(root)


def test_target_preflight_rejects_other_commit(tmp_path):
    from real2sim_carla.target_runtime import check_scenario_runner

    root = checkout(tmp_path)
    (root / "scenario_runner.py").write_text("# next release\n")
    git(root, "add", "scenario_runner.py")
    git(root, "commit", "-m", "other version")
    with pytest.raises(ValueError, match="v0.9.16"):
        check_scenario_runner(root)
