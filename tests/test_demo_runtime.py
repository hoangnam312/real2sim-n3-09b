from types import SimpleNamespace

import pytest


def test_collision_collector_keeps_roles_clock_and_impulse():
    from real2sim_carla.demo_runtime import CollisionCollector

    collector = CollisionCollector({11: "ego", 22: "intruder"}, epoch=100.0)
    event = SimpleNamespace(timestamp=112.5, frame=250, other_actor=SimpleNamespace(id=22),
                            normal_impulse=SimpleNamespace(x=12.0, y=-3.0, z=0.0))
    collector.callback("ego")(event)
    assert collector.records[0].model_dump() == {
        "role": "ego", "other_role": "intruder", "t": 12.5, "frame": 250,
        "impulse": (12.0, -3.0, 0.0),
        "actor_id": 11, "other_actor_id": 22,
    }


def test_collision_collector_does_not_silently_drop_invalid_or_late_events():
    from real2sim_carla.demo_runtime import CollisionCollector

    collector = CollisionCollector({11: "ego"}, epoch=0)
    collector.callback("ego")(SimpleNamespace(timestamp=float("nan")))
    assert collector.errors
    collector.closed = True
    collector.callback("ego")(SimpleNamespace())
    assert any("late" in error.lower() for error in collector.errors)


def test_collision_collector_keeps_carla_environment_actor_zero():
    from real2sim_carla.demo_runtime import CollisionCollector

    collector = CollisionCollector({11: "ego"}, epoch=100.0)
    event = SimpleNamespace(timestamp=112.5, frame=250, other_actor=SimpleNamespace(id=0),
                            normal_impulse=SimpleNamespace(x=12.0, y=-3.0, z=0.0))
    collector.callback("ego")(event)
    assert collector.errors == []
    assert len(collector.records) == 1
    assert collector.records[0].other_actor_id == 0
    assert collector.records[0].other_role is None
    assert collector.records[0].actor_id == 11


def test_collision_contract_still_rejects_negative_environment_actor_id():
    from real2sim.demo_models import DemoCollision

    with pytest.raises(ValueError):
        DemoCollision(role="ego", other_role=None, actor_id=11, other_actor_id=-1,
                      t=0, frame=1, impulse=(1,0,0))


def test_pacing_only_sleeps_when_simulation_is_ahead():
    from real2sim_carla.demo_runtime import ViewingPace

    now = [10.0]
    delays = []
    pace = ViewingPace(clock=lambda: now[0], sleep=delays.append)
    pace.wait(0.05)
    assert delays == pytest.approx([0.05])
    now[0] = 11.0
    pace.wait(0.1)
    assert len(delays) == 1


def test_controller_binding_installs_remaining_route_and_resets_initial_velocity_mode():
    from real2sim_carla.demo_runtime import bind_controllers
    from real2sim.demo_models import DemoRoute
    from real2sim.models import RoadPoint

    route = DemoRoute(route_id="main", conflict_s=20, speed_limit_mps=10,
                      points=[RoadPoint(x=x, y=0, z=0, yaw=0, lane_width=4) for x in (0, 10, 20, 40)])
    class Control:
        def update_waypoints(self, points):
            self.points = points
        def update_target_speed(self, speed):
            self.speed = speed
    controller = Control()
    vehicle = SimpleNamespace(id=11)
    spec = SimpleNamespace(role="ego", route_id="main", start_s=10,
                           vehicle=SimpleNamespace(origin_height=0.1))
    scene = SimpleNamespace(actors=[spec], routes={"main": route})
    carla = SimpleNamespace(Transform=lambda loc, rot: (loc, rot),
                            Location=lambda **kw: kw, Rotation=lambda **kw: kw)
    assert bind_controllers(scene, {"ego": vehicle}, {11: controller}, carla) == {"ego": controller}
    assert controller.speed == 0
    assert controller.points[0][0]["x"] >= 10
    assert controller.points[-1][0]["x"] == 40


def test_failure_before_server_connection_still_saves_partial_evidence(tmp_path, monkeypatch):
    from real2sim_carla import demo_runtime

    def fail(_):
        raise ValueError("bad release")
    monkeypatch.setattr(demo_runtime, "check_scenario_runner", fail)
    scene = SimpleNamespace(config=SimpleNamespace(duration=60), actors=[],
                            model_dump=lambda: {"test": "not runtime evidence"})
    monkeypatch.setattr(demo_runtime, "evaluate_demo", lambda *args, **kwargs: {
        "success": False, "errors": args[5], "runtime_complete": args[4]})
    output = tmp_path / "run"
    report = demo_runtime.run_demo(scene, tmp_path, tmp_path, output, "localhost", 2000)
    assert report["success"] is False
    assert report["runtime_complete"] is False
    assert any("bad release" in error for error in report["errors"])
    assert {p.name for p in output.iterdir()} >= {
        "scene.json", "states.json", "collisions.json", "events.json", "report.json", "runtime.log",
    }


def test_run_output_must_be_fresh(tmp_path):
    from real2sim_carla.demo_runtime import run_demo

    with pytest.raises(FileExistsError):
        run_demo(None, tmp_path, tmp_path, tmp_path, "localhost", 2000)


@pytest.mark.parametrize("sensor_failure", [False, True])
@pytest.mark.parametrize("fps", [20,30])
def test_owner_loop_drains_sensors_before_scenario_runner_cleanup(tmp_path, monkeypatch, sensor_failure, fps):
    """Offline SR/CARLA boundary fixture, never evidence of a physical collision."""
    import sys
    from test_demo_logic import scene_fixture
    from real2sim_carla import demo_runtime as runtime
    from real2sim.demo_logic import point_at

    scene = scene_fixture()
    scene.config.duration = 1.0
    scene.config.step = 1/fps
    operations, sensors, controllers = [], [], {}
    settings = SimpleNamespace(synchronous_mode=False, fixed_delta_seconds=None)
    spectator = SimpleNamespace(get_transform=lambda: "original camera",
                                set_transform=lambda value: operations.append("camera"))
    actors = {}
    for index, spec in enumerate(scene.actors):
        actors[spec.role] = SimpleNamespace(id=index+1, attributes={"role_name": spec.role},
                                           get_speed_limit=lambda: 30.0)
        class Control:
            def update_target_speed(self, value):
                operations.append("target")
            def update_waypoints(self, points):
                operations.append("route")
        controllers[index+1] = Control()
    class World:
        frame = 0
        def get_settings(self):
            return SimpleNamespace(**vars(settings))
        def apply_settings(self, value):
            operations.append("restore")
            settings.synchronous_mode = value.synchronous_mode
        def get_spectator(self):
            return spectator
        def get_map(self):
            return SimpleNamespace(name=scene.map_name)
        def get_actors(self):
            return []
        def get_blueprint_library(self):
            return SimpleNamespace(find=lambda _: "sensor")
        def spawn_actor(self, *args, **kwargs):
            if sensor_failure and len(sensors) == 1:
                raise RuntimeError("sensor spawn failed")
            sensor = SimpleNamespace(id=len(sensors)+100, is_alive=True,
                listen=lambda callback: None, stop=lambda: operations.append("sensor stop"),
                destroy=lambda: operations.append("sensor destroy"))
            sensors.append(sensor)
            return sensor
        def tick(self):
            operations.append("owner tick")
            self.frame += 1
        def get_snapshot(self):
            def find(actor_id):
                spec = scene.actors[actor_id-1]
                p = point_at(scene.routes[spec.route_id], spec.start_s)
                return SimpleNamespace(get_transform=lambda: SimpleNamespace(
                    location=SimpleNamespace(x=p.x, y=p.y, z=p.z), rotation=SimpleNamespace(yaw=0)),
                    get_velocity=lambda: SimpleNamespace(x=0, y=0, z=0))
            return SimpleNamespace(frame=self.frame,
                timestamp=SimpleNamespace(elapsed_seconds=100+self.frame/fps), find=find)
    world = World()
    class Manager:
        _running = True
        ego_vehicles = [actors["ego"]]
        other_actors = [a for role, a in actors.items() if role != "ego"]
        scenario_tree = SimpleNamespace(status=SimpleNamespace(name="RUNNING"))
        def _tick_scenario(self, timestamp):
            if world.frame >= fps+1:
                self._running = False
                self.scenario_tree.status.name = "SUCCESS"
            else:
                world.tick()
        def run_scenario(self):
            while self._running:
                self._tick_scenario(world.get_snapshot().timestamp)
            operations.append("provider cleanup")
            for sensor in sensors:
                sensor.is_alive = False
        def stop_scenario(self):
            self._running = False
    class Runner:
        def __init__(self, args):
            assert args.frameRate == fps
            settings.synchronous_mode, settings.fixed_delta_seconds = True, 1/fps
            self.manager = Manager()
        def run(self):
            self.manager.run_scenario()
            return True
        def destroy(self):
            operations.append("runner destroy")
    client = SimpleNamespace(set_timeout=lambda _: None, get_world=lambda: world,
        get_client_version=lambda: "0.9.16", get_server_version=lambda: "0.9.16")
    carla = SimpleNamespace(Client=lambda *_: client, Transform=lambda *args: args,
                            Location=lambda **kw: kw, Rotation=lambda **kw: kw)
    monkeypatch.setattr(runtime, "import_carla", lambda: carla)
    monkeypatch.setattr(runtime, "check_scenario_runner", lambda _: None)
    monkeypatch.setattr(runtime, "vehicle_spec", lambda _: scene.actors[0].vehicle)
    module = SimpleNamespace(ScenarioRunner=Runner)
    loader = SimpleNamespace(exec_module=lambda _: None)
    monkeypatch.setattr(runtime.importlib.util, "spec_from_file_location", lambda *_: SimpleNamespace(loader=loader))
    monkeypatch.setattr(runtime.importlib.util, "module_from_spec", lambda _: module)
    monkeypatch.setitem(sys.modules, "py_trees", SimpleNamespace(blackboard=SimpleNamespace(
        Blackboard=lambda: SimpleNamespace(ActorsWithController=controllers))))
    monkeypatch.setattr(runtime.ViewingPace, "wait", lambda *_: None)
    deadlines=[]
    def run_with_deadline(run,stop,seconds):
        deadlines.append(seconds)
        return run()
    monkeypatch.setattr(runtime,"run_with_deadline",run_with_deadline)
    def finish(collector, owned_sensors, **kwargs):
        for sensor in owned_sensors:
            sensor.stop()
        collector.closed = True
        return True
    monkeypatch.setattr(runtime.CollisionCollector, "finish", finish)
    report = runtime.run_demo(scene, tmp_path, tmp_path, tmp_path / "run")
    if sensor_failure:
        assert operations.index("sensor stop") < operations.index("sensor destroy")
        assert report["runtime_complete"] is False
        assert operations.count("owner tick") == 0
    else:
        assert operations.index("sensor stop") < operations.index("provider cleanup")
        assert operations.count("owner tick") == fps+1
        assert operations.count("route") == 3
        assert report["runtime_complete"] is True
        assert deadlines == [180.0]
        import json
        raw = json.loads((tmp_path / "run" / "states.json").read_text())
        assert all(s["speed_limit_mps"] == pytest.approx(30/3.6)
                   for s in raw if s["role"] == "intruder")
        metadata = json.loads((tmp_path/"run"/"runtime.json").read_text())
        assert metadata["simulation_fps"] == fps
        assert metadata["fixed_delta_seconds"] == 1/fps
    assert report["success"] is False  # No physical crash in this fake.
    assert settings.synchronous_mode is False


def test_preflight_rejects_existing_friction_before_scenario_runner_can_delete_it():
    from real2sim_carla.demo_runtime import validate_idle_world

    world = SimpleNamespace(get_settings=lambda: SimpleNamespace(synchronous_mode=False),
        get_actors=lambda: [SimpleNamespace(id=5, type_id="static.trigger.friction")])
    with pytest.raises(ValueError, match="friction"):
        validate_idle_world(world)


def test_cleanup_removes_partial_npcs_and_new_friction_and_restores_weather():
    from real2sim_carla.demo_runtime import cleanup_demo_world

    calls = []
    def actor(actor_id, kind, role=None):
        result = SimpleNamespace(id=actor_id, type_id=kind, attributes={"role_name": role}, is_alive=True)
        def destroy():
            result.is_alive = False
            calls.append(actor_id)
            return True
        result.destroy = destroy
        return result
    owned = actor(1, "vehicle.tesla.model3", "ego")
    friction = actor(2, "static.trigger.friction")
    unrelated = actor(3, "vehicle.tesla.model3", "other_client")
    baseline = actor(4, "static.prop.test")
    world = SimpleNamespace(get_actors=lambda: [owned, friction, unrelated, baseline],
        apply_settings=lambda _: calls.append("settings"),
        set_weather=lambda _: calls.append("weather"), get_spectator=lambda: SimpleNamespace(
            set_transform=lambda _: calls.append("spectator")))
    manager = SimpleNamespace(stop_scenario=lambda: calls.append("stop manager"),
                              cleanup=lambda: calls.append("cleanup manager"))
    runner = SimpleNamespace(manager=manager, destroy=lambda: calls.append("runner destroy"))
    errors = cleanup_demo_world(world, {4}, {"ego"}, [], runner,
                               "settings", "camera", "original weather", incomplete=True)
    assert errors == []
    assert not owned.is_alive and not friction.is_alive
    assert unrelated.is_alive and baseline.is_alive
    assert {"stop manager", "cleanup manager", "weather", "settings", "spectator"} <= set(calls)


def test_sensor_drain_refuses_a_listener_that_disappeared():
    from real2sim_carla.demo_runtime import CollisionCollector

    collector = CollisionCollector({1: "ego"}, 0)
    sensor = SimpleNamespace(id=8, is_alive=False, is_listening=False, stop=lambda: None)
    assert collector.finish([sensor]) is False
    assert collector.errors


def test_failed_preflight_cleanup_does_not_delete_existing_friction():
    from real2sim_carla.demo_runtime import cleanup_demo_world

    calls = []
    friction = SimpleNamespace(id=2, type_id="static.trigger.friction", is_alive=True,
                               destroy=lambda: calls.append("destroyed"))
    world = SimpleNamespace(get_actors=lambda: [friction])
    assert cleanup_demo_world(world, set(), set(), [], None, None, None, None, incomplete=True) == []
    assert calls == []


def test_spawned_fleet_checks_actor_color_and_records_actual_blueprint(monkeypatch):
    from test_demo_logic import scene_fixture
    from real2sim_carla import demo_runtime as runtime
    scene = scene_fixture()
    scene.actors[0].color = (0, 90, 255)
    actors = {spec.role: SimpleNamespace(id=i+1, type_id=spec.vehicle.blueprint,
        attributes={"role_name": spec.role, "color": "0,90,255"}) for i,spec in enumerate(scene.actors)}
    monkeypatch.setattr(runtime, "vehicle_spec", lambda _: scene.actors[0].vehicle)
    inventory = runtime.verify_spawned_fleet(scene, actors)
    assert inventory[0]["color"] == "0,90,255"
    assert inventory[0]["blueprint"] == "vehicle.test.car"
    actors["ego"].attributes["color"] = "255,255,255"
    with pytest.raises(ValueError, match="color"):
        runtime.verify_spawned_fleet(scene, actors)


def test_spawned_fleet_rejects_category_labels_swapped_against_actual_blueprints(monkeypatch):
    from test_demo_diversity_contracts import make_diverse_scene
    from real2sim_carla import demo_runtime as runtime
    scene = make_diverse_scene()
    blueprints = {"car":"vehicle.tesla.model3", "van":"vehicle.mercedes.sprinter",
                  "truck":"vehicle.carlamotors.carlacola", "bus":"vehicle.mitsubishi.fusorosa"}
    actors, specs = {}, {}
    for index,spec in enumerate(scene.actors):
        spec.vehicle = spec.vehicle.model_copy(update={"blueprint":blueprints[spec.vehicle_category]})
        specs[index+1] = spec.vehicle
        actors[spec.role] = SimpleNamespace(id=index+1,type_id=spec.vehicle.blueprint,
            attributes={"color":','.join(map(str,spec.color))})
    monkeypatch.setattr(runtime,"vehicle_spec",lambda actor:specs[actor.id])
    runtime.verify_spawned_fleet(scene,actors)
    truck = next(a for a in scene.actors if a.vehicle_category=="truck")
    bus = next(a for a in scene.actors if a.vehicle_category=="bus")
    truck.vehicle_category, bus.vehicle_category = "bus", "truck"
    with pytest.raises(ValueError,match="category"):
        runtime.verify_spawned_fleet(scene,actors)
