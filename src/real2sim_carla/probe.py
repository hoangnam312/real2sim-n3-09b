"""Portable capture/build/run/evaluate CLI for the Task 1 runtime gate."""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
from pathlib import Path
import sys
from zipfile import ZipFile, ZIP_DEFLATED

from real2sim.compatibility import build_probe_scenario
from real2sim.exporter import export_probe_xml, validate_xml
from real2sim.models import CompatibilityReport, PreparedScenario, ProbeRun, RoadProfile
from real2sim.probe_results import evaluate_probe


def _write_json(path: Path, data):
    if hasattr(data, "model_dump"):
        data = data.model_dump()
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def build_probe_bundle(road: RoadProfile, output: Path) -> Path:
    probe = build_probe_scenario(road)
    xml = export_probe_xml(probe)
    output.mkdir(parents=True, exist_ok=False)
    _write_json(output / "road.json", road)
    _write_json(output / "probe.json", probe)
    (output / "probe.xosc").write_bytes(xml)
    hashes = {name: hashlib.sha256((output / name).read_bytes()).hexdigest()
              for name in ("probe.json", "probe.xosc", "road.json")}
    _write_json(output / "manifest.json", {
        "schema_version": 1, "scenario_hash": probe.scenario_hash,
        "offline_valid": True, "runtime_status": "not_run", "synthetic_profile": not road.captured,
        "target": {"carla": "0.9.16", "scenario_runner": "v0.9.16", "openscenario": "1.0"},
        "controller_status": "unverified_pending_real_probe",
        "controller": {"module": "simple_vehicle_control", "waypoint_reached_threshold": 0.2,
                       "consider_obstacles": False, "consider_trafficlights": False},
        "files": hashes,
    })
    return output


def load_probe_bundle(bundle: Path) -> PreparedScenario:
    manifest = json.loads((bundle / "manifest.json").read_text(encoding="utf-8"))
    expected = {"probe.json", "probe.xosc", "road.json"}
    if manifest.get("schema_version") != 1 or set(manifest.get("files", {})) != expected:
        raise ValueError("Unsupported probe manifest or missing reference files")
    for name, digest in manifest["files"].items():
        if hashlib.sha256((bundle / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"File hash mismatch: {name}")
    probe = PreparedScenario.model_validate_json((bundle / "probe.json").read_bytes())
    road = RoadProfile.model_validate_json((bundle / "road.json").read_bytes())
    if road != probe.road or build_probe_scenario(road).scenario_hash != probe.scenario_hash:
        raise ValueError("Reference is not the fixed compatibility probe")
    if manifest.get("scenario_hash") != probe.scenario_hash:
        raise ValueError("Scenario hash mismatch")
    xml = (bundle / "probe.xosc").read_bytes()
    validate_xml(xml)
    if xml != export_probe_xml(probe):
        raise ValueError("XML differs from the probe reference")
    return probe


def execute_probe_bundle(bundle: Path, output: Path, scenario_runner: Path,
                         host: str = "127.0.0.1", port: int = 2000) -> CompatibilityReport:
    from .target_runtime import run_on_target

    probe = load_probe_bundle(bundle)
    output.mkdir(parents=True, exist_ok=False)
    with (output / "runtime.log").open("w", encoding="utf-8") as log:
        with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            run = run_on_target(probe, bundle, scenario_runner.resolve(), output.resolve(), host, port)
    _write_json(output / "run.json", run)
    try:
        report = evaluate_probe(probe, run)
    except ValueError as exc:
        report = CompatibilityReport(scenario_hash=probe.scenario_hash, passed=False,
                                     actors={}, reasons=["INVALID_RUNTIME_LOG"], error=str(exc))
    _write_json(output / "compatibility.json", report)
    with ZipFile(output / "results.zip", "w", ZIP_DEFLATED) as archive:
        for name in ("run.json", "compatibility.json", "runtime.log"):
            archive.write(output / name, name)
    return report


def probe_target(road: RoadProfile, output: Path, scenario_runner: Path | None = None,
                  host: str = "127.0.0.1", port: int = 2000) -> CompatibilityReport:
    root = scenario_runner or Path(os.environ.get("SCENARIO_RUNNER_ROOT", "scenario_runner"))
    bundle = build_probe_bundle(road, output / "probe")
    return execute_probe_bundle(bundle, output / "results", root, host, port)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Real2Sim CARLA 0.9.16 compatibility probe (Task 1)")
    commands = parser.add_subparsers(dest="command", required=True)
    capture = commands.add_parser("capture", help="Capture a real road profile on the CARLA machine")
    capture.add_argument("--output", type=Path, required=True)
    capture.add_argument("--spawn-index", default="auto")
    capture.add_argument("--length", type=float, default=75.0)
    capture.add_argument("--ego-blueprint", default="vehicle.tesla.model3")
    capture.add_argument("--lead-blueprint", default="vehicle.tesla.model3")
    build = commands.add_parser("build", help="Build and schema-check the fixed probe on CPU")
    build.add_argument("--road", type=Path, required=True)
    build.add_argument("--output", type=Path, required=True)
    run = commands.add_parser("run", help="Run a captured-profile probe through ScenarioRunner")
    run.add_argument("--bundle", type=Path, required=True)
    run.add_argument("--scenario-runner", type=Path, required=True)
    run.add_argument("--output", type=Path, required=True)
    evaluate = commands.add_parser("evaluate", help="Recompute a report from raw observations on CPU")
    evaluate.add_argument("--bundle", type=Path, required=True)
    evaluate.add_argument("--run", type=Path, required=True)
    evaluate.add_argument("--output", type=Path, required=True)
    for command in (capture, run):
        command.add_argument("--host", default="127.0.0.1")
        command.add_argument("--port", type=int, default=2000)
    args = parser.parse_args(argv)
    try:
        if args.command == "capture":
            from .road_capture import capture_road_profile
            if args.output.exists():
                raise FileExistsError("Output already exists; choose a new file")
            road = capture_road_profile(args.host, args.port, args.spawn_index, args.length,
                                        args.ego_blueprint, args.lead_blueprint)
            args.output.parent.mkdir(parents=True, exist_ok=True)
            _write_json(args.output, road)
            print(f"Captured profile: {args.output}")
        elif args.command == "build":
            road = RoadProfile.model_validate_json(args.road.read_bytes())
            build_probe_bundle(road, args.output)
            print(f"Offline schema validation passed. CARLA runtime NOT RUN. Bundle: {args.output}")
        elif args.command == "run":
            report = execute_probe_bundle(args.bundle, args.output, args.scenario_runner, args.host, args.port)
            print(report.model_dump_json(indent=2))
            return 0 if report.passed else 2
        else:
            if args.output.exists():
                raise FileExistsError("Report already exists; choose a new file")
            probe = load_probe_bundle(args.bundle)
            report = evaluate_probe(probe, ProbeRun.model_validate_json(args.run.read_bytes()))
            args.output.parent.mkdir(parents=True, exist_ok=True)
            _write_json(args.output, report)
            print(report.model_dump_json(indent=2))
            return 0 if report.passed else 2
    except (ValueError, OSError, RuntimeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
