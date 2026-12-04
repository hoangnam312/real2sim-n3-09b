"""Discover recolorable installed vehicles and measure their real footprints.

CARLA is supplied by the caller so offline imports do not need its Python API.
The catalogue is deliberately small and curated: arbitrary vehicle blueprints
can include motorcycles or unusual footprints unsuitable for lane traffic.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass

from real2sim.models import RoadPoint, VehicleSpec
from real2sim_carla.road_capture import vehicle_spec


@dataclass(frozen=True)
class FleetVehicle:
    category: str
    vehicle: VehicleSpec
    color_supported: bool = True


# Ordered by preference within a category; limits keep live capture inexpensive.
_CANDIDATES = {
    "car": (3, ("vehicle.tesla.model3", "vehicle.audi.a2", "vehicle.audi.tt",
                "vehicle.lincoln.mkz_2020", "vehicle.lincoln.mkz_2017",
                "vehicle.nissan.micra")),
    "van": (2, ("vehicle.mercedes.sprinter", "vehicle.volkswagen.t2_2021",
                "vehicle.volkswagen.t2")),
    "truck": (1, ("vehicle.carlamotors.carlacola",
                  "vehicle.carlamotors.european_hgv", "vehicle.carlamotors.firetruck")),
    "bus": (1, ("vehicle.mitsubishi.fusorosa",)),
}

_PALETTE = ((255, 170, 0), (0, 200, 90), (180, 40, 255), (0, 200, 220),
            (255, 40, 160), (240, 220, 0), (60, 80, 255), (255, 90, 20))


def category_for_blueprint(blueprint_id: str) -> str | None:
    """Classify a known blueprint identity independently of recorded labels."""
    return next((category for category, (_, names) in _CANDIDATES.items()
                 if blueprint_id in names), None)


def _destroy_measurement(actor, world, blueprint_id: str) -> None:
    failure = None
    try:
        if not actor.destroy():
            failure = RuntimeError("Actor.destroy returned False")
    except Exception as exc:
        failure = exc
    if failure is not None:
        # Try to release the actor after the server advances, but keep the
        # original cleanup failure terminal even if this recovery succeeds.
        for operation in (lambda: world.wait_for_tick(10.0), actor.destroy):
            try:
                operation()
            except Exception:
                pass
        raise RuntimeError(f"Cannot destroy fleet measurement vehicle {blueprint_id}") from failure
    try:
        world.wait_for_tick(10.0)
    except Exception as exc:
        raise RuntimeError(f"Cannot confirm fleet measurement cleanup for {blueprint_id}") from exc


def _eligible(blueprint) -> bool:
    if not blueprint.has_attribute("color"):
        return False
    if not blueprint.get_attribute("color").is_modifiable:
        return False
    if not blueprint.has_attribute("number_of_wheels"):
        return False
    try:
        return int(blueprint.get_attribute("number_of_wheels")) >= 4
    except (TypeError, ValueError):
        return False


def capture_fleet(carla, world, point: RoadPoint) -> list[FleetVehicle]:
    """Measure actual local bounding boxes, using one temporary actor at a time.

    The caller supplies an empty asynchronous world. Missing supported classes,
    unavailable recoloring, spawn failures, and invalid geometry fail explicitly;
    no class is replaced with another vehicle's measurements.
    """
    library = {bp.id: bp for bp in world.get_blueprint_library().filter("vehicle.*")}
    selected = []
    missing = []
    for category, (limit, names) in _CANDIDATES.items():
        candidates = [library[name] for name in names
                      if name in library and _eligible(library[name])][:limit]
        if not candidates:
            missing.append(category)
        selected.extend((category, bp) for bp in candidates)
    if missing:
        raise ValueError("Missing installed recolorable four-wheel vehicle categories: "
                         + ", ".join(missing))

    fleet = []
    for category, blueprint in selected:
        blueprint.set_attribute("role_name", "real2sim_capture_fleet")
        transform = carla.Transform(
            carla.Location(x=point.x, y=point.y, z=point.z + 1),
            carla.Rotation(yaw=math.degrees(point.yaw)))
        actor = world.try_spawn_actor(blueprint, transform)
        if actor is None:
            raise ValueError(f"Cannot spawn fleet measurement vehicle {blueprint.id}")
        try:
            actor.set_simulate_physics(False)
            world.wait_for_tick(10.0)
            measured = vehicle_spec(actor)
            if measured.blueprint != blueprint.id:
                raise ValueError(f"Fleet measurement blueprint mismatch: {blueprint.id}")
            fleet.append(FleetVehicle(category, measured))
        finally:
            # In asynchronous mode, let destruction reach the server before
            # reusing the same position for the next measured blueprint.
            _destroy_measurement(actor, world, blueprint.id)
    return fleet


def vehicle_mix(count: int, rng: random.Random) -> list[str]:
    """Keep the two conflict actors as cars, with all classes in seeded traffic."""
    if isinstance(count, bool) or not isinstance(count, int) or count < 5:
        raise ValueError("Vehicle mix requires at least five actors for four categories")
    traffic = ["van", "truck", "bus"]
    categories = ("car", "car", "car", "van", "truck", "bus")
    traffic.extend(rng.choice(categories) for _ in range(count - 5))
    rng.shuffle(traffic)
    return ["car", "car", *traffic]


def actor_color(role: str, index: int) -> tuple[int, int, int]:
    """Return conspicuous RGB colors independently of blueprint recommendations."""
    if role == "ego":
        return (0, 90, 255)
    if role == "intruder":
        return (255, 30, 30)
    return _PALETTE[index % len(_PALETTE)]
