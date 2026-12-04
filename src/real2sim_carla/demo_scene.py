"""Capture connected real-map routes for the physical intersection demo.

Waypoint traversal is deliberately conservative: ambiguous continuation and
inadequate capacity reject a candidate rather than snapping lanes.
No simulator tick, map change or modification of existing actors is performed.
"""
from __future__ import annotations

import math
import random
from collections import Counter
from itertools import combinations
from types import SimpleNamespace

from real2sim.compatibility import footprint_fits
from real2sim.demo_models import DemoActor, DemoConfig, DemoRoute, DemoScene
from real2sim.demo_logic import initial_overlaps, point_at
from real2sim.models import RoadPoint, TrajectorySample
from real2sim_carla.road_capture import import_carla, vehicle_spec


def _distance(a, b):
    return math.dist((a.transform.location.x, a.transform.location.y, a.transform.location.z),
                     (b.transform.location.x, b.transform.location.y, b.transform.location.z))


def _heading_delta(a, b):
    return abs(math.remainder(a.transform.rotation.yaw - b.transform.rotation.yaw, 360))


def _continuation(wp, origin, backwards=False, *, junction_id=None):
    candidates = wp.previous(1.0) if backwards else wp.next(1.0)
    if junction_id is not None:
        # An approach/exit ends before the next junction. Filter those branches
        # before ambiguity checking; they are outside the requested route.
        candidates = [p for p in candidates if not p.is_junction or
                      (wp.is_junction and p.get_junction().id == junction_id)]
    candidates = [p for p in candidates if _heading_delta(p, origin) < 12]
    if len(candidates) > 1:
        raise ValueError('ambiguous connected straight route')
    if not candidates:
        return None
    candidate = candidates[0]
    if not .1 < _distance(wp, candidate) <= 1.6:
        raise ValueError('disconnected waypoint route')
    return candidate


def _sample_route(entry, exit_wp):
    middle, wp = [entry], entry
    junction_id = entry.get_junction().id
    for _ in range(150):
        if wp.id == exit_wp.id:
            break
        # next() advances in OpenDRIVE s, while Transform.location uses rounded
        # XYZ coordinates. A chord can overshoot the last lane-section boundary
        # by micrometres and return a different section or road.
        same_road = wp.road_id == exit_wp.road_id
        remaining = abs(exit_wp.s - wp.s) if same_road else float('inf')
        if remaining <= 1.0 + 1e-8:
            endpoints = wp.next(remaining) if remaining > 1e-9 else []
            matching = [p for p in endpoints
                        if (p.road_id, p.section_id, p.lane_id) ==
                           (exit_wp.road_id, exit_wp.section_id, exit_wp.lane_id)
                        and _distance(p, exit_wp) <= .05
                        and _heading_delta(p, exit_wp) < 12]
            # Only the declared endpoint matters here; another successor does
            # not make an otherwise verified entry/exit edge ambiguous.
            if len(matching) != 1:
                raise ValueError('junction final exit edge is disconnected or ambiguous')
            middle.append(exit_wp)
            break
        wp = _continuation(wp, wp)
        if wp is None:
            raise ValueError('junction exit is disconnected')
        middle.append(wp)
    else:
        raise ValueError('junction exit is unreachable')
    before, wp = [], entry
    for _ in range(450):
        candidate = _continuation(wp, wp, backwards=True, junction_id=junction_id)
        if candidate is None or (candidate.is_junction and
                (not wp.is_junction or candidate.get_junction().id != junction_id)):
            break
        before.append(candidate)
        wp = candidate
    after, wp = [], exit_wp
    for _ in range(120):
        candidate = _continuation(wp, wp, junction_id=junction_id)
        if candidate is None or (candidate.is_junction and
                (not wp.is_junction or candidate.get_junction().id != junction_id)):
            break
        after.append(candidate)
        wp = candidate
    points = []
    waypoints = list(reversed(before)) + middle + after
    for waypoint in waypoints:
        tf = waypoint.transform
        if any(not math.isfinite(a) or abs(math.remainder(a, 360)) > 5
               for a in (tf.rotation.pitch, tf.rotation.roll)):
            raise ValueError('route must be nearly level')
        points.append(RoadPoint(x=tf.location.x, y=tf.location.y, z=tf.location.z,
                                yaw=math.radians(tf.rotation.yaw), lane_width=waypoint.lane_width))
    if sum(not p.is_junction for p in after) < 10:
        raise ValueError('junction route needs a connected exit with at least 10 samples outside the junction')
    # GetJunctionWaypoints enumerates lane SECTION pairs. Expand the core to
    # all connected samples inside the selected junction, rather than searching
    # for a crossing only in an arbitrary, sometimes centimetre-long section.
    inside = [i for i, p in enumerate(waypoints)
              if p.is_junction and p.get_junction().id == junction_id]
    start, end = inside[0], inside[-1] + 1
    approach_length = sum(math.hypot(b.x-a.x, b.y-a.y)
                          for a, b in zip(points[:start+1], points[1:start+1]))
    return points, points[start:end], approach_length


def _crossing(first, second):
    """Return an actual planar segment crossing and route distances, or None."""
    first_s = 0.0
    for a, b in zip(first, first[1:]):
        dx, dy = b.x - a.x, b.y - a.y
        length = math.hypot(dx, dy)
        second_s = 0.0
        for c, d in zip(second, second[1:]):
            ex, ey = d.x - c.x, d.y - c.y
            other_length = math.hypot(ex, ey)
            determinant = dx * ey - dy * ex
            if abs(determinant) > .7 * length * other_length:
                rx, ry = c.x - a.x, c.y - a.y
                u = (rx * ey - ry * ex) / determinant
                v = (rx * dy - ry * dx) / determinant
                if 0 <= u <= 1 and 0 <= v <= 1:
                    z1, z2 = a.z + u * (b.z-a.z), c.z + v * (d.z-c.z)
                    if abs(z1-z2) <= .5:
                        return (a.x+u*dx, a.y+u*dy, (z1+z2)/2), first_s+u*length, second_s+v*other_length
            second_s += other_length
        first_s += length
    return None


def _measure(carla, world, points):
    blueprint = world.get_blueprint_library().find('vehicle.tesla.model3')
    blueprint.set_attribute('role_name', 'real2sim_demo_measurement')
    p = points[max(1, len(points)//8)]
    transform = carla.Transform(carla.Location(x=p.x, y=p.y, z=p.z+1),
                                carla.Rotation(yaw=math.degrees(p.yaw)))
    actor = world.try_spawn_actor(blueprint, transform)
    if actor is None:
        raise ValueError('cannot spawn real measurement vehicle')
    try:
        actor.set_simulate_physics(False)
        world.wait_for_tick(10.0)
        spec = vehicle_spec(actor)
        limit = actor.get_speed_limit() / 3.6
        if not math.isfinite(limit) or limit <= 0:
            raise ValueError('missing or invalid real approach speed-limit evidence')
        if any(p.lane_width < spec.width + 2*abs(spec.bbox_offset[1]) + .3 for p in points):
            raise ValueError('measured vehicle is too wide for route')
        return spec, limit
    finally:
        if actor.destroy() is False:
            raise RuntimeError('cannot destroy road measurement actor; stop preparation')


def _place(map_name, jid, config, points, crossing, measurements, rng):
    location, *distances = crossing
    routes = {f'approach_{i}': DemoRoute(route_id=f'approach_{i}', points=p,
               conflict_s=distances[i], speed_limit_mps=measurements[i][1])
              for i, p in enumerate(points)}
    speeds = [rng.uniform(5.5, 7.5), max(rng.uniform(12, 16), measurements[1][1]*1.2)]
    if speeds[1] > 35:
        raise ValueError('real speed limit exceeds supported intrusion speed')
    counts = [(config.vehicle_count+1)//2, config.vehicle_count//2]
    gaps = [measurements[i][0].length + rng.uniform(2.0, 3.0) for i in range(2)]
    margins = [measurements[i][0].length/2 + abs(measurements[i][0].bbox_offset[0]) + 1 for i in range(2)]
    latest = min((distances[i] - margins[i] - (counts[i]-1)*gaps[i])/speeds[i] for i in range(2))
    if latest < 10:
        # Town blocks have unequal approaches. Find a feasible distribution
        # instead of requiring exactly half the vehicles on each route.
        choices = []
        for first_count in range(2, config.vehicle_count):
            trial = [first_count, config.vehicle_count-first_count]
            travel = min((distances[i]-margins[i]-(trial[i]-1)*gaps[i])/speeds[i] for i in range(2))
            choices.append((travel, trial))
        latest, counts = max(choices, key=lambda item: item[0])
    if latest < 4:
        raise ValueError('insufficient upstream capacity for requested vehicle count and approach time')
    eta = rng.uniform(min(10, max(4, latest*.8)), min(20, latest))
    launch = max(0.0, 10.0-eta)
    # A faster vehicle needs longer to accelerate from rest. Delay the primary
    # queue slightly to align arrivals without forcing any initial velocity.
    alignment_delay = max(0.0, (speeds[1]-speeds[0])/6.0)
    actors = []
    for i in range(2):
        predecessor = None
        for index in range(counts[i]):
            role = ('ego' if i == 0 else 'intruder') if index == 0 else f'traffic_{i}_{index}'
            actors.append(DemoActor(role=role, route_id=f'approach_{i}',
                          start_s=distances[i] - speeds[i]*eta - index*gaps[i],
                          target_speed=speeds[i] if index == 0 else speeds[0],
                          activation_time=launch+(alignment_delay if i == 0 else 0),
                          reaction_delay=rng.uniform(.6, 1.8),
                          predecessor=predecessor, vehicle=measurements[i][0]))
            predecessor = role
    scene = DemoScene(map_name=map_name, captured=True, junction_id=jid, config=config,
                      routes=routes, actors=actors, conflict_location=location)
    for actor in scene.actors:
        route = scene.routes[actor.route_id]
        p = point_at(route, actor.start_s)
        sample = TrajectorySample(t=0, x=p.x, y=p.y,
                                  z=p.z+actor.vehicle.origin_height, yaw=p.yaw, speed=0)
        if not footprint_fits(sample, actor.vehicle, SimpleNamespace(points=route.points)):
            raise ValueError(f'initial road footprint does not fit captured lane: {actor.role}')
    if initial_overlaps(scene):
        raise ValueError('initial measured vehicle footprints overlap')
    return scene


def prepare_scene(host: str, port: int, config: DemoConfig,
                  junction_id: int | None = None) -> DemoScene:
    """Inspect the loaded empty world and capture a feasible crossing scene."""
    carla = import_carla()
    client = carla.Client(host, port)
    client.set_timeout(10.0)
    if client.get_server_version() != '0.9.16' or client.get_client_version() != '0.9.16':
        raise ValueError('CARLA server and Python API must be exactly 0.9.16')
    world = client.get_world()
    if world.get_settings().synchronous_mode:
        raise ValueError('preparation requires an empty asynchronous world')
    if any(a.type_id.startswith(('vehicle.', 'walker.')) for a in world.get_actors()):
        raise ValueError('preparation requires an empty world')
    if config.traffic_layout == 'multidirectional':
        from .demo_multidirectional import prepare_multidirectional_scene
        return prepare_multidirectional_scene(carla, world, config, junction_id)
    carla_map = world.get_map()
    junctions = {}
    for waypoint in carla_map.generate_waypoints(2.0):
        if waypoint.is_junction:
            junction = waypoint.get_junction()
            if junction_id is None or junction.id == junction_id:
                junctions[junction.id] = junction
    rng = random.Random(config.seed)
    candidates = sorted(junctions)
    rng.shuffle(candidates)
    failures = []
    accepted_routes = crossing_candidates = 0
    for jid in candidates:
        sampled = []
        for entry, exit_wp in junctions[jid].get_waypoints(carla.LaneType.Driving):
            try:
                sampled.append(_sample_route(entry, exit_wp))
                accepted_routes += 1
            except ValueError as exc:
                failures.append(str(exc))
        rng.shuffle(sampled)
        for first_data, second_data in combinations(sampled, 2):
            first, first_inside, first_prefix = first_data
            second, second_inside, second_prefix = second_data
            crossing = _crossing(first_inside, second_inside)
            if crossing is None:
                continue
            crossing_candidates += 1
            location, first_s, second_s = crossing
            crossing = location, first_s+first_prefix, second_s+second_prefix
            try:
                measurements = [_measure(carla, world, p) for p in (first, second)]
                return _place(carla_map.name, jid, config, (first, second), crossing, measurements, rng)
            except ValueError as exc:
                failures.append(str(exc))
    rejection_counts = Counter(failures)
    summary = '; '.join(f'{reason} ({count})' for reason, count in rejection_counts.most_common())
    raise ValueError(f'No suitable connected crossing junction: examined {len(candidates)} junctions, '
                     f'{accepted_routes} accepted routes, {crossing_candidates} crossing candidates. '
                     + (summary or 'No crossing route pair within the selected junctions'))
