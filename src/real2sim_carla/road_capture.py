"""Capture a small existing CARLA lane and actual vehicle dimensions."""
from __future__ import annotations

import hashlib
import math

from real2sim.compatibility import build_probe_scenario
from real2sim.models import RoadPoint, RoadProfile, VehicleSpec, canonical_bytes


def sample_lane(start, length: float = 75.0) -> list[RoadPoint]:
    if not math.isfinite(length) or not 65 <= length <= 500:
        raise ValueError("Capture length must be finite and between 65 and 500 metres")
    points, wp = [], start
    count = math.ceil(length / 0.5)
    heading = math.radians(wp.transform.rotation.yaw)
    for i in range(count + 1):
        if wp.is_junction:
            raise ValueError("Selected lane enters a junction")
        tf = wp.transform
        yaw = math.radians(tf.rotation.yaw)
        delta = math.atan2(math.sin(yaw - heading), math.cos(yaw - heading))
        if abs(delta) > math.radians(5) + 1e-8:
            raise ValueError("Selected lane curves by more than 5 degrees")
        # CARLA can represent a level direction as 360 degrees rather than 0.
        if any(not math.isfinite(angle) or abs(math.remainder(angle, 360.0)) > 5
               for angle in (tf.rotation.pitch, tf.rotation.roll)):
            raise ValueError("Probe requires a nearly level lane")
        points.append(RoadPoint(x=tf.location.x, y=tf.location.y, z=tf.location.z,
                                yaw=yaw, lane_width=wp.lane_width))
        if i < count:
            next_points = wp.next(min(0.5, length - i * 0.5))
            if len(next_points) != 1:
                raise ValueError("Selected lane has no unique forward continuation")
            candidate = next_points[0]
            if candidate.lane_id != wp.lane_id:
                raise ValueError("Selected route changes lane")
            wp = candidate
    return points


def vehicle_spec(actor) -> VehicleSpec:
    box = actor.bounding_box
    if any(abs(getattr(box.rotation, axis)) > 1e-4 for axis in ("yaw", "pitch", "roll")):
        raise ValueError("Rotated local bounding boxes are outside the probe scope")
    return VehicleSpec(blueprint=actor.type_id, length=2 * box.extent.x,
                       width=2 * box.extent.y, height=2 * box.extent.z,
                       bbox_offset=(box.location.x, box.location.y, box.location.z),
                       origin_height=max(0.05, box.extent.z - box.location.z + 0.05))


def import_carla():
    try:
        import carla
    except ImportError as exc:
        raise RuntimeError("CARLA Python API is not installed; run this command on the CARLA machine") from exc
    return carla


def capture_candidates(carla_map, spawn_index: str):
    """Prefer spawn points, then scan other lane positions in automatic mode."""
    spawn_points = carla_map.get_spawn_points()
    indices = range(len(spawn_points)) if spawn_index == "auto" else [int(spawn_index)]
    for index in indices:
        if not 0 <= index < len(spawn_points):
            raise ValueError("spawn-index is outside the map spawn-point range")
        yield f"spawn {index}", carla_map.get_waypoint(spawn_points[index].location)
    if spawn_index == "auto":
        for index, waypoint in enumerate(carla_map.generate_waypoints(5.0)):
            yield f"waypoint {index}", waypoint


def capture_road_profile(host: str = "127.0.0.1", port: int = 2000,
                         spawn_index: str = "auto", length: float = 75.0,
                         ego_blueprint: str = "vehicle.tesla.model3",
                         lead_blueprint: str = "vehicle.tesla.model3") -> RoadProfile:
    carla = import_carla()
    client = carla.Client(host, port)
    client.set_timeout(10.0)
    if client.get_server_version() != "0.9.16" or client.get_client_version() != "0.9.16":
        raise ValueError("Both CARLA server and Python API must be exactly 0.9.16")
    world = client.get_world()
    if world.get_settings().synchronous_mode:
        raise ValueError("Capture needs an idle asynchronous world; stop other tick owners first")
    if any(a.type_id.startswith(("vehicle.", "walker.")) for a in world.get_actors()):
        raise ValueError("Capture needs an empty world without existing vehicles or pedestrians")
    carla_map = world.get_map()
    failures = []
    for label, waypoint in capture_candidates(carla_map, spawn_index):
        try:
            if waypoint is None:
                raise ValueError("Spawn point has no driving lane")
            points = sample_lane(waypoint, length)
        except ValueError as exc:
            failures.append(f"{label}: {exc}")
            continue
        specs = {}
        for role, blueprint_id in (("ego", ego_blueprint), ("lead", lead_blueprint)):
            blueprint = world.get_blueprint_library().find(blueprint_id)
            blueprint.set_attribute("role_name", f"real2sim_capture_{role}")
            p = points[10]
            transform = carla.Transform(carla.Location(x=p.x, y=p.y, z=p.z + 1),
                                        carla.Rotation(yaw=math.degrees(p.yaw)))
            actor = world.try_spawn_actor(blueprint, transform)
            if actor is None:
                raise ValueError("Cannot spawn measurement vehicle; capture left existing world actors untouched")
            try:
                actor.set_simulate_physics(False)
                specs[role] = vehicle_spec(actor)
            finally:
                actor.destroy()
        identity = {"map_name": carla_map.name, "points": [p.model_dump() for p in points],
                    "vehicles": {k: v.model_dump() for k, v in specs.items()}}
        profile = RoadProfile(profile_id="carla-" + hashlib.sha256(canonical_bytes(identity)).hexdigest()[:16],
                              map_name=carla_map.name, captured=True, points=points, vehicles=specs)
        try:
            build_probe_scenario(profile)
        except ValueError as exc:
            failures.append(f"{label}: {exc}")
            continue
        return profile
    raise ValueError("No eligible lane found. " + "; ".join(failures[-5:]))
