"""Observe and orchestrate a physical demo on ScenarioRunner's tick thread.

The built-in NPC controller owns throttle, brake and steering. This module
only changes its route and target speed; it never ticks or moves an actor.
"""
from __future__ import annotations

import contextlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import traceback

from real2sim.demo_models import DemoCollision, DemoScene, DemoState
from real2sim.demo_logic import DemoPolicy, evaluate_demo, point_at
from real2sim.probe_results import vehicle_specs_match
from .road_capture import import_carla, vehicle_spec
from .target_runtime import (check_scenario_runner, cleanup_operations,
                             runner_arguments, run_with_deadline, validate_map_identity)


class ViewingPace:
    def __init__(self, clock=time.monotonic, sleep=time.sleep):
        self.clock, self.sleep, self.start = clock, sleep, clock()

    def wait(self, elapsed: float) -> None:
        delay = self.start + elapsed - self.clock()
        if delay > 0:
            self.sleep(min(delay, 0.1))


class CollisionCollector:
    def __init__(self, roles: dict[int, str], epoch: float):
        self.roles, self.epoch = roles, epoch
        self.records: list[DemoCollision] = []
        self.errors: list[str] = []
        self.closed = False
        self.lock = threading.Lock()
        self.last_callback = time.monotonic()

    def callback(self, role: str):
        def receive(event):
            with self.lock:
                self.last_callback = time.monotonic()
                if self.closed:
                    self.errors.append("Late collision callback after sensor drain")
                    return
                try:
                    impulse = event.normal_impulse
                    self.records.append(DemoCollision(
                        role=role, other_role=self.roles.get(event.other_actor.id),
                        t=event.timestamp - self.epoch, frame=event.frame,
                        impulse=(impulse.x, impulse.y, impulse.z),
                        actor_id=next(actor_id for actor_id, name in self.roles.items() if name == role),
                        other_actor_id=event.other_actor.id))
                except Exception as exc:
                    self.errors.append(f"Collision callback: {type(exc).__name__}: {exc}")
        return receive

    def snapshot(self) -> list[DemoCollision]:
        with self.lock:
            return list(self.records)

    def finish(self, sensors, timeout: float = 2.0) -> bool:
        """Best-effort bounded callback drain, with explicit listener-health checks."""
        if len(sensors) != len(self.roles):
            self.errors.append("Collision listener count differs from initialized actor count")
        for sensor in sensors:
            if not getattr(sensor, "is_alive", True) or not getattr(sensor, "is_listening", True):
                self.errors.append(f"Collision listener {sensor.id} disappeared or stopped early")
        deadline = time.monotonic() + timeout
        quiet = False
        # The last simulated frame has already been sent by the sole tick owner.
        time.sleep(0.15)
        while time.monotonic() < deadline:
            with self.lock:
                quiet = time.monotonic() - self.last_callback >= 0.15
            if quiet:
                break
            time.sleep(0.02)
        self.errors.extend(cleanup_operations([(f"stop sensor {s.id}", s.stop) for s in sensors]))
        with self.lock:
            self.closed = True
            if not quiet:
                self.errors.append("Collision callbacks did not become quiet before drain deadline")
            return quiet and not self.errors


def bind_controllers(scene, actors, controls, carla) -> dict:
    """Install only the forward remainder of each captured, connected route."""
    bound = {}
    for spec in scene.actors:
        actor = actors[spec.role]
        controller = controls[actor.id]
        route = scene.routes[spec.route_id]
        distances = [spec.start_s]
        distance = spec.start_s + 2.0
        while distance < route.length:
            distances.append(distance)
            distance += 2.0
        distances.append(route.length)
        points = []
        for along in distances:
            p = point_at(route, along)
            points.append(carla.Transform(
                carla.Location(x=p.x, y=p.y, z=p.z + spec.vehicle.origin_height),
                carla.Rotation(yaw=math.degrees(p.yaw))))
        controller.update_target_speed(0)  # also clears NPC _init_speed velocity forcing
        controller.update_waypoints(points)
        if getattr(spec, "lane_offset", 0.0) != 0:
            controller.update_offset(spec.lane_offset)
        bound[spec.role] = controller
    return bound


def _write(path: Path, value) -> None:
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def verify_spawned_fleet(scene, actors) -> list[dict]:
    """Check the actual CARLA fleet rather than trusting XML appearance fields."""
    inventory = []
    for actor_spec in scene.actors:
        actor = actors[actor_spec.role]
        actual = vehicle_spec(actor)
        if not vehicle_specs_match(actor_spec.vehicle, actual):
            raise ValueError(f"Vehicle dimensions/blueprint differ: {actor_spec.role}")
        category = actor_spec.vehicle_category
        if scene.config.traffic_layout == "multidirectional":
            from .demo_fleet import category_for_blueprint
            category = category_for_blueprint(actual.blueprint)
            if category is None or category != actor_spec.vehicle_category:
                raise ValueError(f"Spawned vehicle category differs: {actor_spec.role}: {actual.blueprint}")
        raw_color = actor.attributes.get("color")
        if actor_spec.color is not None:
            try:
                color = tuple(int(v.strip()) for v in raw_color.split(","))
            except (AttributeError, ValueError) as exc:
                raise ValueError(f"Spawned color unavailable: {actor_spec.role}") from exc
            if color != actor_spec.color:
                raise ValueError(f"Spawned color differs: {actor_spec.role}: {raw_color}")
        inventory.append({"role": actor_spec.role, "actor_id": actor.id,
                          "blueprint": actual.blueprint, "color": raw_color,
                          "vehicle_category": category})
    return inventory


def validate_idle_world(world) -> list:
    """Reject environment state that ScenarioRunner's init would destroy."""
    if world.get_settings().synchronous_mode:
        raise ValueError("Demo needs an idle asynchronous world; stop other tick owners")
    actors = list(world.get_actors())
    if any(a.type_id.startswith(("vehicle.", "walker.")) for a in actors):
        raise ValueError("Demo needs an empty world without vehicles or pedestrians")
    if any(a.type_id == "static.trigger.friction" for a in actors):
        raise ValueError("Demo requires no preexisting friction triggers; ScenarioRunner would replace them")
    return actors


def cleanup_demo_world(world, baseline_ids, roles, sensors, runner, saved_settings,
                       saved_camera, saved_weather, *, incomplete: bool) -> list[str]:
    """Attempt every cleanup independently, including partial SR initialization."""
    operations, errors, remaining = [], [], []
    if world is not None and runner is not None:
        try:
            remaining = [a for a in world.get_actors() if a.id not in baseline_ids and
                (a.type_id == "static.trigger.friction" or
                 (a.type_id.startswith(("vehicle.", "walker.")) and a.attributes.get("role_name") in roles))]
        except Exception as exc:
            errors.append(f"enumerate remaining demo actors: {exc}")
    def destroy(actor):
        if getattr(actor, "is_alive", True) and actor.destroy() is False:
            raise RuntimeError(f"Could not destroy owned actor {actor.id}")
    for sensor in sensors:
        operations.append((f"destroy sensor {sensor.id}", lambda sensor=sensor: destroy(sensor)))
    if runner is not None:
        if incomplete:
            manager = getattr(runner, "manager", None)
            for method in ("stop_scenario", "cleanup"):
                operation = getattr(manager, method, None)
                if operation is not None:
                    operations.append((f"manager {method}", operation))
        operations.append(("destroy ScenarioRunner", runner.destroy))
    for actor in remaining:
        operations.append((f"destroy remaining actor {actor.id}", lambda actor=actor: destroy(actor)))
    if world is not None:
        if saved_weather is not None:
            operations.append(("restore weather", lambda: world.set_weather(saved_weather)))
        if saved_settings is not None:
            operations.append(("restore settings", lambda: world.apply_settings(saved_settings)))
        if saved_camera is not None:
            operations.append(("restore spectator", lambda: world.get_spectator().set_transform(saved_camera)))
    return errors + cleanup_operations(operations)


def run_demo(scene: DemoScene, bundle: Path, scenario_runner: Path, output: Path,
             host: str = "127.0.0.1", port: int = 2000) -> dict:
    output.mkdir(parents=True, exist_ok=False)
    states, events, errors, sensors = [], [], [], []
    spawned_fleet = []
    runner = world = saved_settings = saved_camera = collector = policy = None
    saved_weather, baseline_ids, roles = None, set(), set()
    sensor_drained = runtime_complete = False
    fixed_delta_seconds = None
    evidence_type = "unavailable"
    versions = {"carla_server": "unavailable", "carla_api": "unavailable",
                "scenario_runner": "unavailable"}
    old_path, old_env = list(sys.path), os.environ.get("SCENARIO_RUNNER_ROOT")
    console = sys.stdout
    def progress(message):
        print(message, file=console, flush=True)
        if sys.stdout is not console:
            print(message, flush=True)

    with (output / "runtime.log").open("w", encoding="utf-8") as log:
        with contextlib.redirect_stdout(log), contextlib.redirect_stderr(log):
            try:
                check_scenario_runner(scenario_runner)
                versions["scenario_runner"] = "v0.9.16"
                if not scene.captured:
                    raise ValueError("Demo requires a prepared real-map scene")
                carla = import_carla()
                client = carla.Client(host, port)
                client.set_timeout(15.0)
                versions["carla_server"] = client.get_server_version()
                versions["carla_api"] = client.get_client_version()
                if versions["carla_server"] != "0.9.16" or versions["carla_api"] != "0.9.16":
                    raise ValueError("CARLA server/API must both be exactly 0.9.16")
                world = client.get_world()
                saved_settings = world.get_settings()
                saved_camera = world.get_spectator().get_transform()
                saved_weather = getattr(world, "get_weather", lambda: None)()
                validate_map_identity(scene.map_name, world.get_map().name)
                baseline_ids = {a.id for a in validate_idle_world(world)}
                roles = {a.role for a in scene.actors}
                evidence_type = "carla"
                os.environ["SCENARIO_RUNNER_ROOT"] = str(scenario_runner)
                sys.path.insert(0, str(scenario_runner))
                spec = importlib.util.spec_from_file_location("real2sim_demo_scenario_runner",
                                                            scenario_runner / "scenario_runner.py")
                if spec is None or spec.loader is None:
                    raise RuntimeError("Cannot import ScenarioRunner")
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                import py_trees

                args = runner_arguments(bundle, output, host, port)
                args.openscenario = str((bundle / "demo.xosc").resolve())
                args.frameRate = 1.0 / scene.config.step
                runner = module.ScenarioRunner(args)
                original_run = runner.manager.run_scenario
                policy = DemoPolicy(scene)

                def observed_run():
                    nonlocal collector, sensor_drained, runtime_complete, spawned_fleet, fixed_delta_seconds
                    actors_list = [*runner.manager.ego_vehicles, *runner.manager.other_actors]
                    actors = {a.attributes.get("role_name"): a for a in actors_list}
                    expected = {a.role for a in scene.actors}
                    if len(actors_list) != len(expected) or set(actors) != expected:
                        raise ValueError("Spawned actors do not match all prepared demo roles")
                    spawned_fleet = verify_spawned_fleet(scene, actors)
                    intruder = next(a for a in scene.actors if a.role == "intruder")
                    speed_limit = actors["intruder"].get_speed_limit() / 3.6
                    if not math.isfinite(speed_limit) or speed_limit <= 0 or intruder.target_speed <= speed_limit:
                        raise ValueError("Intruder is not speeding relative to the live approach speed limit")
                    settings = world.get_settings()
                    if not settings.synchronous_mode or abs(settings.fixed_delta_seconds - scene.config.step) > 1e-7:
                        raise ValueError("ScenarioRunner did not establish the demo's synchronous step")
                    fixed_delta_seconds = settings.fixed_delta_seconds
                    epoch = world.get_snapshot().timestamp.elapsed_seconds
                    collector = CollisionCollector({a.id: role for role, a in actors.items()}, epoch)
                    for role, actor in actors.items():
                        sensor = world.spawn_actor(world.get_blueprint_library().find("sensor.other.collision"),
                                                   carla.Transform(), attach_to=actor)
                        sensors.append(sensor)
                        sensor.listen(collector.callback(role))
                    x, y, z = scene.conflict_location
                    world.get_spectator().set_transform(carla.Transform(
                        carla.Location(x=x, y=y, z=z + 90), carla.Rotation(pitch=-90)))
                    progress(f"Demo running: {len(actors)} vehicles, {scene.config.duration:g}s; watch CARLA")
                    original_tick = runner.manager._tick_scenario
                    pace, bound, last_frame = ViewingPace(), {}, None
                    announced = collision_cursor = 0

                    def owned_tick(timestamp):
                        nonlocal bound, last_frame, announced, sensor_drained, collision_cursor
                        snapshot = world.get_snapshot()
                        t = snapshot.timestamp.elapsed_seconds - epoch
                        if snapshot.frame != last_frame:
                            last_frame = snapshot.frame
                            pace.wait(t)
                            current = {}
                            for role, actor in actors.items():
                                state = snapshot.find(actor.id)
                                if state is None:
                                    raise RuntimeError(f"Actor disappeared during run: {role}")
                                transform, v = state.get_transform(), state.get_velocity()
                                current[role] = DemoState(
                                    role=role, t=t, frame=snapshot.frame,
                                    x=transform.location.x, y=transform.location.y, z=transform.location.z,
                                    yaw=math.radians(transform.rotation.yaw), speed=math.sqrt(v.x*v.x+v.y*v.y+v.z*v.z),
                                    speed_limit_mps=(actor.get_speed_limit()/3.6 if role == "intruder" else None))
                            states.extend(current.values())
                            if not bound and t >= 0.5:
                                controls = getattr(py_trees.blackboard.Blackboard(), "ActorsWithController", {})
                                if all(a.id in controls for a in actors.values()):
                                    bound = bind_controllers(scene, actors, controls, carla)
                                elif t > 3:
                                    raise RuntimeError("ScenarioRunner NPC controllers were not initialized")
                            if bound:
                                observed_collisions = collector.snapshot()
                                targets = policy.step(t, current, observed_collisions[collision_cursor:])
                                collision_cursor = len(observed_collisions)
                                for role, speed in targets.items():
                                    bound[role].update_target_speed(speed)
                            for event in policy.events[announced:]:
                                progress(f"t={event['t']:.2f}s {event['kind']}: {event.get('role', '')} {event.get('reason', '')}")
                            announced = len(policy.events)
                        original_tick(timestamp)  # ScenarioRunner owns the only world.tick()
                        # run_scenario() cleans pooled parents immediately after its loop.
                        # Stop/drain attached sensors here, before that cleanup runs.
                        if not runner.manager._running and not collector.closed:
                            sensor_drained = collector.finish(sensors)

                    runner.manager._tick_scenario = owned_tick
                    try:
                        run_with_deadline(original_run, runner.manager.stop_scenario,
                                          seconds=max(180.0, scene.config.duration * 5))
                        terminal = runner.manager.scenario_tree.status.name
                        final_time = max((s.t for s in states), default=0)
                        runtime_complete = terminal == "SUCCESS" and final_time >= scene.config.duration
                        if not runtime_complete:
                            errors.append(f"Incomplete runtime: terminal={terminal}, horizon={final_time:g}s")
                    finally:
                        runner.manager._tick_scenario = original_tick
                        if not collector.closed:
                            sensor_drained = collector.finish(sensors)

                runner.manager.run_scenario = observed_run
                if not runner.run():
                    raise RuntimeError("ScenarioRunner returned failure; see runtime.log")
            except (Exception, SystemExit, KeyboardInterrupt) as exc:
                errors.append(f"{type(exc).__name__}: {exc}")
                traceback.print_exc()
            finally:
                if collector is not None and not collector.closed:
                    sensor_drained = collector.finish(sensors)
                errors.extend(cleanup_demo_world(world, baseline_ids, roles, sensors, runner,
                                                saved_settings, saved_camera, saved_weather,
                                                incomplete=not runtime_complete))
                if collector is not None:
                    errors.extend(collector.errors)
                sys.path[:] = old_path
                if old_env is None:
                    os.environ.pop("SCENARIO_RUNNER_ROOT", None)
                else:
                    os.environ["SCENARIO_RUNNER_ROOT"] = old_env
    collisions = collector.snapshot() if collector else []
    if policy is not None:
        events = policy.events
    report = evaluate_demo(scene, states, collisions, events, runtime_complete, errors,
                           sensor_drained, evidence_type=evidence_type)
    _write(output / "scene.json", scene.model_dump())
    _write(output / "states.json", [s.model_dump() for s in states])
    _write(output / "collisions.json", [c.model_dump() for c in collisions])
    _write(output / "events.json", events)
    _write(output / "runtime.json", {"schema_version": 1, "evidence_type": evidence_type,
                                   "runtime_complete": runtime_complete, "errors": errors,
                                   "sensor_drained": sensor_drained, "versions": versions,
                                   "spawned_fleet": spawned_fleet,
                                   "fixed_delta_seconds": fixed_delta_seconds,
                                   "simulation_fps": 1.0/fixed_delta_seconds if fixed_delta_seconds else None})
    _write(output / "report.json", report)
    return report
