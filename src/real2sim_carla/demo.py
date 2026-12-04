"""Prepare, build, run and independently evaluate the intersection demo."""
from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import secrets
import sys

from real2sim.demo_logic import evaluate_demo
from real2sim.demo_models import DemoConfig, DemoScene
from .demo_bundle import build_demo_bundle, load_demo_bundle


def _read(path: Path):
    return json.loads(path.read_text(encoding="utf-8"))


def _write_new(path: Path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8") as output:
        json.dump(value, output, ensure_ascii=False, indent=2, allow_nan=False)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Physical intersection intrusion and chain-collision demo")
    commands = parser.add_subparsers(dest="command", required=True)
    prepare = commands.add_parser("prepare", help="Capture a real junction scene from the current empty world")
    prepare.add_argument("--vehicles", type=int, default=20)
    prepare.add_argument("--duration", type=float, default=60.0)
    prepare.add_argument("--fps", type=int, choices=(20,30), default=30,
                         help="Synchronous simulation steps per second (default: 30)")
    prepare.add_argument("--seed", type=int)
    prepare.add_argument("--layout", choices=["multidirectional", "legacy_two_route"],
                         default="multidirectional")
    prepare.add_argument("--junction-id", type=int)
    prepare.add_argument("--output", type=Path, required=True)
    build = commands.add_parser("build", help="Build and schema-validate a prepared scene bundle offline")
    build.add_argument("--scene", type=Path, required=True)
    build.add_argument("--output", type=Path, required=True)
    run = commands.add_parser("run", help="Run the physical demo on the prepared map with spectator camera")
    run.add_argument("--bundle", type=Path, required=True)
    run.add_argument("--scenario-runner", type=Path,
                     default=Path(os.environ.get("SCENARIO_RUNNER_ROOT", "scenario_runner")))
    run.add_argument("--output", type=Path, required=True)
    evaluate = commands.add_parser("evaluate", help="Recompute a demo report from saved raw observations")
    evaluate.add_argument("--run", type=Path, required=True)
    evaluate.add_argument("--output", type=Path, required=True)
    for command in (prepare, run):
        command.add_argument("--host", default="127.0.0.1")
        command.add_argument("--port", type=int, default=2000)
    args = parser.parse_args(argv)
    try:
        if args.output.exists():
            raise FileExistsError("Output already exists; choose a fresh path")
        if args.command == "prepare":
            from .demo_scene import prepare_scene
            config = DemoConfig(vehicle_count=args.vehicles, duration=args.duration,
                                seed=args.seed if args.seed is not None else secrets.randbits(32),
                                traffic_layout=args.layout,step=1.0/args.fps)
            print(f"Preparing {config.vehicle_count} vehicles, {config.duration:g}s; seed={config.seed}", flush=True)
            scene = prepare_scene(args.host, args.port, config, args.junction_id)
            _write_new(args.output, scene.model_dump())
            print(f"Prepared junction {scene.junction_id}: {args.output}")
        elif args.command == "build":
            scene = DemoScene.model_validate(_read(args.scene))
            build_demo_bundle(scene, args.output)
            print(f"Demo schema validation passed: {args.output}. CARLA runtime NOT RUN.")
        elif args.command == "run":
            from .demo_runtime import run_demo
            scene = load_demo_bundle(args.bundle)
            report = run_demo(scene, args.bundle.resolve(), args.scenario_runner.resolve(),
                              args.output, args.host, args.port)
            print(json.dumps(report, indent=2, allow_nan=False))
            return 0 if report["success"] else 2
        else:
            scene = DemoScene.model_validate(_read(args.run / "scene.json"))
            previous = _read(args.run / "report.json")
            metadata = _read(args.run / "runtime.json")
            report = evaluate_demo(scene, _read(args.run / "states.json"),
                                   _read(args.run / "collisions.json"), _read(args.run / "events.json"),
                                   metadata["runtime_complete"], metadata["errors"],
                                   metadata["sensor_drained"], evidence_type=metadata["evidence_type"])
            _write_new(args.output, report)
            print(json.dumps(report, indent=2, allow_nan=False))
            if report != previous:
                print("Recomputed report differs from the saved report", file=sys.stderr)
            return 0 if report["success"] else 2
        return 0
    except (ValueError, OSError, RuntimeError, KeyError, TypeError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
