"""Real route-search algorithm over a deterministic CARLA waypoint graph."""
import math
from types import SimpleNamespace as NS

import pytest

from real2sim.demo_models import DemoConfig
from real2sim_carla import demo_scene


class Waypoint:
    def __init__(self, route, index, heading):
        self.route, self.index = route, index
        self.id = (heading, index)
        self.s = 1000.0 + index
        self.road_id, self.lane_id, self.section_id = heading + 1, -1, 0
        self.is_junction = -10 <= index <= 10
        self.lane_width = 3.5
        x, y = (index, 0) if heading == 0 else (0, index)
        self.transform = NS(location=NS(x=x, y=y, z=0), rotation=NS(yaw=heading * 90, pitch=0, roll=0))

    def next(self, distance):
        return [self.route[self.index + 1]] if self.index + 1 in self.route else []

    def previous(self, distance):
        return [self.route[self.index - 1]] if self.index - 1 in self.route else []

    def get_junction(self):
        return self.junction


def fake_carla(monkeypatch, approach=400, crossing=True, speed_limit=30, measurement_error=False, bbox_y=0):
    routes = []
    for heading in range(2 if crossing else 1):
        route = {}
        for index in range(-approach, 121):
            route[index] = Waypoint(route, index, heading)
        routes.append(route)
    junction = NS(id=17, get_waypoints=lambda _: [(r[-10], r[10]) for r in routes])
    for route in routes:
        for waypoint in route.values():
            waypoint.junction = junction
    actors = []
    world = NS()
    world.get_settings = lambda: NS(synchronous_mode=False)
    world.get_actors = lambda: [a for a in actors if not a.destroyed]
    world.get_map = lambda: NS(name='/Game/Carla/Maps/Town10HD_Opt', generate_waypoints=lambda _: [r[0] for r in routes])
    blueprint = NS(set_attribute=lambda *_: None)
    world.get_blueprint_library = lambda: NS(find=lambda _: blueprint)

    def spawn(bp, transform):
        assert not world.get_actors(), 'measurement actors must never coexist'
        actor = NS(type_id='vehicle.tesla.model3', destroyed=False)
        actor.bounding_box = NS(extent=NS(x=2.3, y=1, z=.8), location=NS(x=.1, y=bbox_y, z=.7), rotation=NS(yaw=0, pitch=0, roll=0))
        actor.set_simulate_physics = lambda _: None
        def limit():
            if measurement_error:
                raise RuntimeError('sensor evidence failed')
            return speed_limit
        actor.get_speed_limit = limit
        actor.destroy = lambda: setattr(actor, 'destroyed', True)
        actors.append(actor)
        return actor
    world.try_spawn_actor = spawn
    world.wait_for_tick = lambda *_: None
    client = NS(set_timeout=lambda _: None, get_server_version=lambda: '0.9.16', get_client_version=lambda: '0.9.16', get_world=lambda: world)
    carla = NS(Client=lambda *_: client, LaneType=NS(Driving=1), Transform=lambda location, rotation: NS(location=location, rotation=rotation), Location=lambda **kw: NS(**kw), Rotation=lambda **kw: NS(**kw))
    monkeypatch.setattr(demo_scene, 'import_carla', lambda: carla)
    return actors, world, routes


def test_prepares_connected_measured_twenty_vehicle_scene(monkeypatch):
    actors, world, routes = fake_carla(monkeypatch)
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(scene.actors) == 20
    assert scene.map_name == '/Game/Carla/Maps/Town10HD_Opt'
    assert scene.junction_id == 17 and scene.captured
    assert len(scene.routes) == 2
    assert all(a.destroyed for a in actors) and not world.get_actors()
    assert scene.conflict_location == pytest.approx((0, 0, 0))
    for route in scene.routes.values():
        assert route.speed_limit_mps == pytest.approx(30 / 3.6)
        assert all(math.dist((a.x, a.y), (b.x, b.y)) <= 1.01 for a, b in zip(route.points, route.points[1:]))
    ego = next(a for a in scene.actors if a.role == 'ego')
    intruder = next(a for a in scene.actors if a.role == 'intruder')
    assert intruder.target_speed > scene.routes[intruder.route_id].speed_limit_mps
    eta = (scene.routes[ego.route_id].conflict_s - ego.start_s) / ego.target_speed
    assert 10 <= eta <= 25
    assert all(a.vehicle.length == pytest.approx(4.6) for a in scene.actors)
    from real2sim.demo_logic import initial_overlaps
    assert initial_overlaps(scene) == []


@pytest.mark.parametrize('options,reason', [({'approach': 35}, 'capacity'), ({'crossing': False}, 'crossing'), ({'speed_limit': float('nan')}, 'speed'), ({'speed_limit': 0}, 'speed')])
def test_rejects_unsuitable_real_evidence(monkeypatch, options, reason):
    actors, world, _ = fake_carla(monkeypatch, **options)
    with pytest.raises(ValueError, match=reason):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert all(a.destroyed for a in actors)


def test_measurement_exception_cleans_up(monkeypatch):
    actors, world, _ = fake_carla(monkeypatch, measurement_error=True)
    with pytest.raises(RuntimeError, match='evidence failed'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert actors and all(a.destroyed for a in actors)


def test_failed_measurement_destroy_stops_preparation_instead_of_retrying(monkeypatch):
    actors, world, _ = fake_carla(monkeypatch)
    original = world.try_spawn_actor
    def spawn(*args):
        actor = original(*args)
        actor.destroy = lambda: False
        return actor
    world.try_spawn_actor = spawn
    with pytest.raises(RuntimeError, match='destroy'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(actors) == 1


def test_requires_empty_async_exact_version_world(monkeypatch):
    _, world, _ = fake_carla(monkeypatch)
    world.get_settings = lambda: NS(synchronous_mode=True)
    with pytest.raises(ValueError, match='asynchronous'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


def test_rejects_disconnected_junction_exit(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    del routes[0][1]
    with pytest.raises(ValueError, match='crossing'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


def test_rejects_grade_separated_crossings(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    for waypoint in routes[1].values():
        waypoint.transform.location.z = 5
    with pytest.raises(ValueError, match='crossing'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


def test_seed_reproduces_prepared_inputs(monkeypatch):
    fake_carla(monkeypatch)
    first = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=129))
    fake_carla(monkeypatch)
    second = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=129))
    assert first.model_dump() == second.model_dump()


def test_rejects_crossing_outside_selected_junction(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    for waypoint in routes[1].values():
        waypoint.transform.location.x = -100
    with pytest.raises(ValueError, match='crossing'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


def test_continuous_curved_approach_keeps_real_waypoints(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    for index in range(-11, -401, -1):
        wp, following = routes[0][index], routes[0][index+1]
        yaw = -.1 * (-index-10)
        wp.transform.rotation.yaw = yaw
        wp.transform.location.x = following.transform.location.x - math.cos(math.radians(yaw))
        wp.transform.location.y = following.transform.location.y - math.sin(math.radians(yaw))
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(scene.actors) == 20
    assert any(abs(p.yaw) > .3 for route in scene.routes.values() for p in route.points)


def test_followers_do_not_overtake_before_the_initiating_intrusion(monkeypatch):
    fake_carla(monkeypatch)
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    ego = next(a for a in scene.actors if a.role == 'ego')
    primary = [a for a in scene.actors if a.route_id == ego.route_id]
    assert all(a.target_speed == ego.target_speed for a in primary)


def test_lane_fit_accounts_for_measured_local_bbox_offset(monkeypatch):
    actors, _, _ = fake_carla(monkeypatch, bbox_y=1)
    with pytest.raises(ValueError, match='wide'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert all(a.destroyed for a in actors)


def test_initial_body_polygon_must_fit_curved_lane_even_when_width_fits(monkeypatch):
    actors, _, routes = fake_carla(monkeypatch)
    for heading, route in enumerate(routes):
        for wp in route.values():
            wp.lane_width = 2.31  # Wider than measured width plus clearance.
        for index in range(-11, -401, -1):
            wp, following = route[index], route[index+1]
            yaw = heading*90 + 10*math.sin(index*.6)
            wp.transform.rotation.yaw = yaw
            wp.transform.location.x = following.transform.location.x - math.cos(math.radians(yaw))
            wp.transform.location.y = following.transform.location.y - math.sin(math.radians(yaw))
    with pytest.raises(ValueError, match='road footprint'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert all(a.destroyed for a in actors)


def test_coordinate_proximity_cannot_bridge_missing_final_junction_edge(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    # The declared exit remains one metre away, but its incoming edge is absent.
    routes[0][9].next = lambda distance: []
    with pytest.raises(ValueError, match='disconnected'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


@pytest.mark.parametrize('reverse_s', [False, True])
def test_terminal_step_uses_opendrive_s_not_rounded_world_distance(monkeypatch, reverse_s):
    _, _, routes = fake_carla(monkeypatch)
    if reverse_s:
        for wp in routes[0].values():
            wp.s = 1000.0 - wp.index
    # CARLA Transform locations are float32; a rounded chord can exceed the
    # exact remaining OpenDRIVE s and cross into the next lane section.
    current, endpoint = routes[0][9], routes[0][10]
    endpoint.transform.location.x += .000008
    successor = NS(**vars(endpoint))
    successor.section_id = 1
    current.next = lambda distance: [successor if distance > 1.0 else endpoint]
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(scene.actors) == 20


def test_short_lane_section_pairs_are_expanded_to_the_whole_selected_junction(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    junction = routes[0][0].junction
    # The CARLA API enumerates per-lane-section pairs, not necessarily a
    # single entry/exit pair spanning the whole connecting road.
    junction.get_waypoints = lambda _: [(r[-4], r[-2]) for r in routes]
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert scene.conflict_location == pytest.approx((0, 0, 0))
    assert len(scene.actors) == 20


def test_known_terminal_edge_does_not_reject_an_unrelated_successor(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    endpoint = routes[0][10]
    unrelated = routes[1][10]
    routes[0][9].next = lambda distance: [endpoint, unrelated]
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(scene.actors) == 20


def test_expanded_core_cannot_end_inside_junction_without_connected_exit(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    junction = routes[0][0].junction
    junction.get_waypoints = lambda _: [(r[-4], r[-2]) for r in routes]
    for route in routes:
        for index, wp in route.items():
            wp.is_junction = -10 <= index <= 120
    with pytest.raises(ValueError, match='connected exit'):
        demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))


def test_route_stops_before_branches_into_another_junction(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    for route in routes:
        boundary = route[30]
        boundary.is_junction = True
        boundary.junction = NS(id=99)
        other_branch = NS(**vars(boundary))
        other_branch.road_id += 50
        other_branch.get_junction = lambda: NS(id=99)
        route[29].next = lambda distance, boundary=boundary, other_branch=other_branch: [boundary, other_branch]
    scene = demo_scene.prepare_scene('localhost', 2000, DemoConfig(seed=42))
    assert len(scene.actors) == 20
    assert all(route.points[-1].x <= 29 and route.points[-1].y <= 29 for route in scene.routes.values())


def test_connected_turning_junction_movement_is_not_rejected_for_total_heading(monkeypatch):
    _, _, routes = fake_carla(monkeypatch)
    # A supported NPC route can turn inside a real intersection; continuity,
    # rather than a fixed total heading change, determines its validity.
    for index in range(-10, 121):
        wp, previous = routes[0][index], routes[0][index-1]
        yaw = min((index+10)*3, 60)
        wp.transform.rotation.yaw = yaw
        wp.transform.location.x = previous.transform.location.x + math.cos(math.radians(yaw))
        wp.transform.location.y = previous.transform.location.y + math.sin(math.radians(yaw))
    points, core, prefix = demo_scene._sample_route(routes[0][-10], routes[0][10])
    assert len(core) >= 20
    assert prefix > 0


def test_twenty_vehicles_fit_unequal_routes_with_staged_launch(monkeypatch):
    from real2sim_carla.road_capture import vehicle_spec
    import random
    actors, world, graph = fake_carla(monkeypatch)
    points = [demo_scene._sample_route(r[-10], r[10])[0] for r in graph]
    # One short approach and one long approach, typical of Town10 blocks.
    first = [p.model_copy(update={'x': p.x+320}) for p in points[0]]
    second = [p.model_copy(update={'y': p.y+220}) for p in points[1]]
    crossing = (0, 0, 0), 80, 180
    car = NS(bounding_box=NS(extent=NS(x=2.3, y=1, z=.8),
        location=NS(x=0, y=0, z=.7), rotation=NS(yaw=0, pitch=0, roll=0)), type_id='vehicle.tesla.model3')
    spec = vehicle_spec(car)
    # Use actual points for footprint containment; conflict distances, not
    # world axes, determine queue capacity in this focused placement check.
    scene = demo_scene._place('Town10_fixture', 17, DemoConfig(seed=42),
        (first, second), crossing, ((spec, 30/3.6),(spec, 30/3.6)), random.Random(42))
    assert len(scene.actors) == 20
    groups = [sum(a.route_id == f'approach_{i}' for a in scene.actors) for i in range(2)]
    assert groups != [10, 10]
    assert all(a.start_s >= 0 for a in scene.actors)
    assert any(a.activation_time > 0 for a in scene.actors)
