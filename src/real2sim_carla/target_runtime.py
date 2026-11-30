"""Run the fixed probe through an unmodified ScenarioRunner v0.9.16 checkout.

The world callback only reads immutable frame snapshots. ScenarioRunner owns
all simulation ticks. Action START markers supply the time origin; no alignment
is estimated from observed positions.
"""
from __future__ import annotations

import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys
import threading
import traceback
from types import SimpleNamespace

from real2sim.models import ClockAnchor, ObservedSample, PreparedScenario, ProbeRun
from real2sim.probe_results import vehicle_specs_match
from .road_capture import import_carla, vehicle_spec

SCENARIO_RUNNER_COMMIT = "94ff3b8af752bad2b9d464ad5105868906aa34c0"


def run_with_deadline(run, stop, seconds: float = 60.0):
    expired = threading.Event()
    def expire():
        expired.set()
        stop()  # Public ScenarioManager.stop_scenario only clears _running.
    timer = threading.Timer(seconds, expire)
    timer.daemon = True
    timer.start()
    try:
        result = run()
        if expired.is_set():
            raise TimeoutError(f"Probe exceeded wall-clock deadline of {seconds:g}s")
        return result
    finally:
        timer.cancel()


def cleanup_operations(operations):
    errors = []
    for label, operation in operations:
        try:
            operation()
        except (Exception, SystemExit) as exc:
            errors.append(f"{label}: {type(exc).__name__}: {exc}")
    return errors


def validate_map_identity(expected: str, actual: str) -> None:
    if actual != expected:
        raise ValueError(f"CARLA map identifier mismatch: expected {expected}, got {actual}")


def check_scenario_runner(root: Path) -> None:
    if not (root / "scenario_runner.py").is_file():
        raise ValueError("ScenarioRunner directory not found or missing scenario_runner.py")
    def git(*args):
        return subprocess.run(["git", "-C", str(root), *args], capture_output=True,
                              text=True, timeout=10, check=True).stdout.strip()
    try:
        head = git("rev-parse", "HEAD")
        if head != SCENARIO_RUNNER_COMMIT or git("rev-parse", "v0.9.16^{commit}") != SCENARIO_RUNNER_COMMIT:
            raise ValueError("ScenarioRunner must use the official v0.9.16 release commit " + SCENARIO_RUNNER_COMMIT)
        git("diff", "--exit-code", "HEAD", "--")
    except subprocess.CalledProcessError as exc:
        raise ValueError("Use an unmodified git checkout of ScenarioRunner v0.9.16") from exc


def runner_arguments(bundle: Path, output: Path, host: str, port: int):
    return SimpleNamespace(
        host=host, port=str(port), timeout=10.0, trafficManagerPort="8000", trafficManagerSeed="0",
        sync=True, frameRate=20.0, scenario=None, openscenario=str((bundle / "probe.xosc").resolve()),
        openscenarioparams=None, openscenario2=None, route=None, route_id="", agent=None,
        agentConfig="", output=False, file=False, junit=False, json=False, outputDir=str(output),
        configFile="", additionalScenario="", debug=False, reloadWorld=False, record="",
        randomize=False, repetitions=1, waitForEgo=False, list=False,
    )


def run_on_target(probe: PreparedScenario, bundle: Path, scenario_runner: Path,
                   output: Path, host: str = "127.0.0.1", port: int = 2000) -> ProbeRun:
    result = ProbeRun(scenario_hash=probe.scenario_hash, evidence_type="unavailable")
    runner = world = saved_settings = None
    callback_id = None
    previous_sr_env = os.environ.get("SCENARIO_RUNNER_ROOT")
    previous_path = list(sys.path)
    try:
        check_scenario_runner(scenario_runner)
        result.scenario_runner_version = "v0.9.16"
        if not probe.road.captured:
            raise ValueError("Synthetic road profile is offline-only; capture a profile from CARLA first")
        carla = import_carla()
        client = carla.Client(host, port)
        client.set_timeout(10.0)
        result.carla_version = client.get_server_version()
        if result.carla_version != "0.9.16" or client.get_client_version() != "0.9.16":
            raise ValueError("CARLA server and Python API must both be 0.9.16")
        result.evidence_type = "carla"
        world = client.get_world()
        saved_settings = world.get_settings()
        if saved_settings.synchronous_mode:
            raise ValueError("Probe needs an idle asynchronous world; ScenarioRunner must be the only tick owner")
        validate_map_identity(probe.road.map_name, world.get_map().name)
        if any(a.type_id.startswith(("vehicle.", "walker.")) for a in world.get_actors()):
            raise ValueError("Probe needs an empty world without existing vehicles or pedestrians")
        os.environ["SCENARIO_RUNNER_ROOT"] = str(scenario_runner)
        sys.path.insert(0, str(scenario_runner))
        spec = importlib.util.spec_from_file_location("real2sim_target_scenario_runner", scenario_runner / "scenario_runner.py")
        if spec is None or spec.loader is None:
            raise RuntimeError("Cannot import ScenarioRunner")
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        from srunner.scenariomanager.timer import GameTime
        import py_trees

        runner = module.ScenarioRunner(runner_arguments(bundle, output, host, port))
        original_run = runner.manager.run_scenario
        records, callback_errors = [], []
        lock = threading.Lock()

        def observed_run():
            nonlocal callback_id
            actors = {a.attributes.get("role_name"): a for a in
                      [*runner.manager.ego_vehicles, *runner.manager.other_actors]}
            if set(actors) != {"ego", "lead"}:
                raise ValueError("Spawned actors do not match ego/lead roles")
            result.vehicles = {role: vehicle_spec(actor) for role, actor in actors.items()}
            for role in actors:
                if not vehicle_specs_match(probe.actors[role].vehicle, result.vehicles[role]):
                    raise ValueError(f"Spawned blueprint/bounding box differs from profile: {role}")
            result.fixed_delta_seconds = world.get_settings().fixed_delta_seconds
            actor_ids = {role: actor.id for role, actor in actors.items()}

            def observe(snapshot):
                try:
                    batch = []
                    for role, actor_id in actor_ids.items():
                        state = snapshot.find(actor_id)
                        if state is None:
                            continue
                        transform, velocity = state.get_transform(), state.get_velocity()
                        batch.append(dict(role=role, frame=snapshot.frame,
                                          world_time=snapshot.timestamp.elapsed_seconds,
                                          x=transform.location.x, y=transform.location.y, z=transform.location.z,
                                          yaw=math.radians(transform.rotation.yaw),
                                          speed=math.sqrt(velocity.x**2 + velocity.y**2 + velocity.z**2)))
                    with lock:
                        if len(records) < 20000:
                            records.extend(batch)
                        else:
                            callback_errors.append("Observer frame buffer exceeded")
                except Exception as exc:
                    with lock:
                        callback_errors.append(f"{type(exc).__name__}: {exc}")

            callback_id = world.on_tick(observe)
            try:
                run_with_deadline(original_run, runner.manager.stop_scenario)
            finally:
                errors = cleanup_operations([("remove observer", lambda: world.remove_on_tick(callback_id))])
                if not errors:
                    callback_id = None
                else:
                    callback_errors.extend(errors)
            result.terminal_status = runner.manager.scenario_tree.status.name
            result.clock_anchor = ClockAnchor(frame=GameTime.get_frame(), world_time=GameTime.get_carla_time(),
                                              game_time=GameTime.get_time())
            blackboard = py_trees.blackboard.Blackboard()
            starts = {role: blackboard.get(f"(ACTION){role}_trajectory-START") for role in ("ego", "lead")}
            if any(value is None for value in starts.values()):
                raise ValueError("ScenarioRunner did not publish both trajectory ACTION START markers")
            result.action_start_times = starts
            result.time_origin = "ScenarioRunner ACTION START blackboard; no fitted offset"
            game_to_world = GameTime.get_carla_time() - GameTime.get_time()
            # One shared epoch for both actors; any actual start skew is reported by evaluation.
            epoch = game_to_world + starts["ego"]
            with lock:
                captured = list(records)
                errors = list(callback_errors)
            if errors:
                raise RuntimeError("; ".join(errors[:3]))
            samples = []
            for row in captured:
                t = row["world_time"] - epoch
                if -1e-7 <= t <= 5.0 + 1e-7:
                    samples.append(ObservedSample(t=max(0.0, min(5.0, t)), **row))
            result.samples = sorted(samples, key=lambda s: (s.frame, s.role))

        runner.manager.run_scenario = observed_run
        succeeded = runner.run()
        if not succeeded:
            raise RuntimeError("ScenarioRunner returned failure; see runtime.log")
        if result.terminal_status != "SUCCESS":
            raise RuntimeError(f"ScenarioRunner behavior tree ended with {result.terminal_status}")
        if not result.samples:
            raise RuntimeError("No frame observations were captured")
        result.status = "completed"
    except (Exception, SystemExit) as exc:
        result.status = "failed"
        result.error = f"{type(exc).__name__}: {exc}"
        traceback.print_exc()
    finally:
        operations = []
        if world is not None and callback_id is not None:
            operations.append(("remove observer", lambda: world.remove_on_tick(callback_id)))
        if runner is not None:
            operations.append(("destroy ScenarioRunner", runner.destroy))
        if world is not None and saved_settings is not None and runner is not None:
            operations.append(("restore world settings", lambda: world.apply_settings(saved_settings)))
        errors = cleanup_operations(operations)
        if errors:
            result.status = "failed"
            result.error = (result.error or "") + " Cleanup: " + "; ".join(errors)
        sys.path[:] = previous_path
        if previous_sr_env is None:
            os.environ.pop("SCENARIO_RUNNER_ROOT", None)
        else:
            os.environ["SCENARIO_RUNNER_ROOT"] = previous_sr_env
    return result
