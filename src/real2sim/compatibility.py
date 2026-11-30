"""Small, fixed probe; not a generic scenario or variant exporter."""
from __future__ import annotations

import math

from .models import PreparedScenario, ProbeActor, RoadProfile, TrajectorySample, VehicleSpec


def project_to_road(road: RoadProfile, x: float, y: float) -> tuple[float, float, float]:
    """Return nearest segment distance, interpolated elevation and half width."""
    best = (math.inf, 0.0, 0.0)
    for a, b in zip(road.points, road.points[1:]):
        dx, dy = b.x - a.x, b.y - a.y
        u = ((x - a.x) * dx + (y - a.y) * dy) / (dx * dx + dy * dy)
        u = max(0.0, min(1.0, u))
        distance = math.hypot(x - a.x - u * dx, y - a.y - u * dy)
        if distance < best[0]:
            best = (distance, a.z + u * (b.z - a.z), min(a.lane_width, b.lane_width) / 2)
    return best


def footprint(sample: TrajectorySample, vehicle: VehicleSpec) -> list[tuple[float, float]]:
    c, s = math.cos(sample.yaw), math.sin(sample.yaw)
    ox, oy, _ = vehicle.bbox_offset
    return [
        (sample.x + c * (ox + dx) - s * (oy + dy),
         sample.y + s * (ox + dx) + c * (oy + dy))
        for dx in (-vehicle.length / 2, vehicle.length / 2)
        for dy in (-vehicle.width / 2, vehicle.width / 2)
    ]


def footprint_fits(sample: TrajectorySample, vehicle: VehicleSpec, road: RoadProfile) -> bool:
    a, b = road.points[0], road.points[-1]
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    end = (b.x - a.x) * c + (b.y - a.y) * s
    for x, y in footprint(sample, vehicle):
        progress = (x - a.x) * c + (y - a.y) * s
        distance, _, half_width = project_to_road(road, x, y)
        if progress < -1e-7 or progress > end + 1e-7 or distance > half_width + 1e-7:
            return False
    return True


def build_probe_scenario(road: RoadProfile) -> PreparedScenario:
    """Two cars at 5 m/s, 20 m bumper gap, 101 reference samples over 5 s."""
    origin = road.points[0]
    c, s = math.cos(origin.yaw), math.sin(origin.yaw)
    ego, lead = road.vehicles["ego"], road.vehicles["lead"]
    ego_centre = 5.0 + ego.length / 2
    centres = {"ego": ego_centre, "lead": ego_centre + ego.length / 2 + 20.0 + lead.length / 2}
    actors = {}
    for role, centre in centres.items():
        vehicle = road.vehicles[role]
        ox, oy, _ = vehicle.bbox_offset
        samples = []
        for i in range(101):
            t = round(i * 0.05, 8)
            along = centre + 5 * t - ox
            x = origin.x + along * c + oy * s
            y = origin.y + along * s - oy * c
            _, z, _ = project_to_road(road, x, y)
            sample = TrajectorySample(t=t, x=x, y=y, z=z + vehicle.origin_height,
                                      yaw=origin.yaw, speed=5.0)
            if not footprint_fits(sample, vehicle, road):
                raise ValueError(f"ROAD_FOOTPRINT: {role} at t={t:g}s does not fit the captured lane")
            samples.append(sample)
        actors[role] = ProbeActor(vehicle=vehicle, samples=samples)
    return PreparedScenario(road=road, actors=actors)
