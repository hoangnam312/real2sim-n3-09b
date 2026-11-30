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
    # A lane can narrow between body corners. Check polygon containment,
    # including boundary crossings, instead of only point-to-centreline distance.
    left, right = [], []
    for p in road.points:
        nx, ny = -math.sin(p.yaw) * p.lane_width / 2, math.cos(p.yaw) * p.lane_width / 2
        left.append((p.x + nx, p.y + ny))
        right.append((p.x - nx, p.y - ny))
    lane = left + list(reversed(right))
    corners = footprint(sample, vehicle)
    body = [corners[i] for i in (0, 2, 3, 1)]
    if not all(_inside(point, lane) for point in body):
        return False
    return not any(_proper_crossing(a, b, c, d)
                   for a, b in _edges(body) for c, d in _edges(lane))


def _edges(polygon):
    return zip(polygon, polygon[1:] + polygon[:1])


def _orientation(a, b, c):
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])


def _proper_crossing(a, b, c, d):
    ab_c, ab_d = _orientation(a, b, c), _orientation(a, b, d)
    cd_a, cd_b = _orientation(c, d, a), _orientation(c, d, b)
    return ab_c * ab_d < -1e-12 and cd_a * cd_b < -1e-12


def _inside(point, polygon):
    x, y = point
    inside = False
    for a, b in _edges(polygon):
        if abs(_orientation(a, b, point)) < 1e-8 and (
            min(a[0], b[0]) - 1e-8 <= x <= max(a[0], b[0]) + 1e-8
            and min(a[1], b[1]) - 1e-8 <= y <= max(a[1], b[1]) + 1e-8
        ):
            return True
        if (a[1] > y) != (b[1] > y):
            crossing_x = a[0] + (y - a[1]) * (b[0] - a[0]) / (b[1] - a[1])
            if x < crossing_x:
                inside = not inside
    return inside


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
