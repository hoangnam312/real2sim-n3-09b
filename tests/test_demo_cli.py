import json
import subprocess
import sys


def cli(*args):
    return subprocess.run([sys.executable, "-m", "real2sim_carla.demo", *args],
                          text=True, capture_output=True)


def test_help_exposes_separate_demo_workflow():
    result = cli("--help")
    assert result.returncode == 0
    assert all(word in result.stdout for word in ("prepare", "build", "run", "evaluate"))


def test_prepare_rejects_invalid_config_before_contacting_server(tmp_path):
    result = cli("prepare", "--vehicles", "2", "--output", str(tmp_path / "scene.json"))
    assert result.returncode == 2
    assert "vehicle_count" in result.stderr
    assert not (tmp_path / "scene.json").exists()


def test_existing_prepare_output_is_preserved(tmp_path):
    output = tmp_path / "scene.json"
    output.write_text("keep this")
    result = cli("prepare", "--output", str(output))
    assert result.returncode == 2
    assert "exists" in result.stderr.lower()
    assert output.read_text() == "keep this"


def test_evaluate_rejects_missing_runtime_evidence(tmp_path):
    result = cli("evaluate", "--run", str(tmp_path), "--output", str(tmp_path / "report.json"))
    assert result.returncode == 2
    assert not (tmp_path / "report.json").exists()


def test_evaluate_reads_raw_files_and_writes_explicit_no_collision_result(tmp_path):
    from test_demo_logic import scene_fixture, state

    scene = scene_fixture()
    scene.config.duration = 1
    samples = [state(a.role, frame/20, -20, 0).model_dump()
               for frame in range(21) for a in scene.actors]
    data = {"scene.json": scene.model_dump(), "states.json": samples, "collisions.json": [],
            "events.json": [], "report.json": {},
            "runtime.json": {"runtime_complete": True, "errors": [], "sensor_drained": True,
                             "evidence_type": "unavailable"}}
    for name, value in data.items():
        (tmp_path / name).write_text(json.dumps(value), encoding="utf-8")
    output = tmp_path / "recomputed.json"
    result = cli("evaluate", "--run", str(tmp_path), "--output", str(output))
    assert result.returncode == 2
    report = json.loads(output.read_text())
    assert report["runtime_complete"] is True
    assert report["success"] is False
    assert report["chain_collision"] is False
    assert report["evidence_type"] == "unavailable"
    assert "differs" in result.stderr


def test_prepare_defaults_to_multidirectional_twenty_vehicle_scene(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from real2sim_carla import demo, demo_scene
    configs = []
    def prepare(host, port, config, junction_id):
        configs.append(config)
        return SimpleNamespace(junction_id=1, model_dump=lambda: {"test_fixture": True})
    monkeypatch.setattr(demo_scene, "prepare_scene", prepare)
    assert demo.main(["prepare", "--seed", "42", "--output", str(tmp_path/"new.json")]) == 0
    assert configs[0].vehicle_count == 20
    assert configs[0].traffic_layout == "multidirectional"
    assert configs[0].step == 1/30


def test_prepare_can_explicitly_reproduce_legacy_layout(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from real2sim_carla import demo, demo_scene
    configs = []
    def prepare(host, port, config, junction_id):
        configs.append(config)
        return SimpleNamespace(junction_id=1, model_dump=lambda: {"test_fixture": True})
    monkeypatch.setattr(demo_scene, "prepare_scene", prepare)
    assert demo.main(["prepare", "--layout", "legacy_two_route", "--seed", "42",
                      "--output", str(tmp_path/"old.json")]) == 0
    assert configs[0].traffic_layout == "legacy_two_route"


def test_prepare_accepts_explicit_fps_and_rejects_zero_before_server(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from real2sim_carla import demo,demo_scene
    configs=[]
    def prepare(host,port,config,junction_id):
        configs.append(config)
        return SimpleNamespace(junction_id=1,model_dump=lambda:{"fixture":True})
    monkeypatch.setattr(demo_scene,"prepare_scene",prepare)
    assert demo.main(["prepare","--fps","20","--output",str(tmp_path/"20.json")]) == 0
    assert configs[-1].step == .05
    import pytest
    with pytest.raises(SystemExit) as error:
        demo.main(["prepare","--fps","0","--output",str(tmp_path/"0.json")])
    assert error.value.code == 2
    assert len(configs)==1
