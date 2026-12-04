"""Finite contracts for captured intersection demos; yaw is in radians."""
from __future__ import annotations

import math
from collections import Counter
from typing import Annotated, Literal

from pydantic import Field, model_validator

from .models import Contract, Number, Positive, RoadPoint, VehicleSpec

Nonnegative = Annotated[float, Field(ge=0, allow_inf_nan=False)]
Identity = Annotated[str, Field(pattern=r"^[A-Za-z][A-Za-z0-9_-]*$")]
Uint8 = Annotated[int, Field(ge=0, le=255, strict=True)]


class DemoConfig(Contract):
    duration: Positive = 60.0
    vehicle_count: int = Field(default=20, ge=3, le=30, strict=True)
    traffic_layout: Literal["legacy_two_route", "multidirectional"] = "legacy_two_route"
    seed: int = Field(strict=True)
    step: Positive = 0.05

    @model_validator(mode="after")
    def check_clock(self):
        if self.step > self.duration:
            raise ValueError("step exceeds duration")
        if self.traffic_layout == "multidirectional" and self.vehicle_count < 20:
            raise ValueError("multidirectional traffic requires 20..30 vehicles")
        return self


class DemoRoute(Contract):
    route_id: Identity
    points: list[RoadPoint] = Field(min_length=2)
    conflict_s: Nonnegative
    speed_limit_mps: Positive
    approach_id: str | None = None
    lane_key: str | None = None
    corridor_points: list[RoadPoint] | None = Field(default=None, min_length=2)
    corridor_lane_keys: list[str] | None = None

    @property
    def length(self) -> float:
        return sum(math.hypot(b.x-a.x, b.y-a.y) for a, b in zip(self.points, self.points[1:]))

    @model_validator(mode="after")
    def check_route(self):
        if any(math.hypot(b.x-a.x, b.y-a.y) < 1e-5 for a, b in zip(self.points, self.points[1:])):
            raise ValueError("route contains duplicate points")
        if self.conflict_s > self.length:
            raise ValueError("conflict lies beyond route")
        return self


class DemoActor(Contract):
    role: Identity
    route_id: Identity
    start_s: Nonnegative
    target_speed: Positive
    activation_time: Nonnegative
    reaction_delay: Nonnegative
    predecessor: Identity | None = None
    vehicle: VehicleSpec
    color: tuple[Uint8, Uint8, Uint8] | None = None
    vehicle_category: Literal["car", "van", "truck", "bus"] = "car"
    lane_offset: Number = 0


class DemoScene(Contract):
    schema_version: Literal[1] = 1
    map_name: str = Field(pattern=r"^[A-Za-z0-9_/]+$")
    captured: Literal[True] = True
    carla_version: Literal["0.9.16"] = "0.9.16"
    junction_id: int = Field(ge=0, strict=True)
    config: DemoConfig
    routes: dict[str, DemoRoute]
    actors: list[DemoActor] = Field(min_length=3)
    conflict_location: tuple[Number, Number, Number]

    @model_validator(mode="after")
    def check_references(self):
        roles = {a.role for a in self.actors}
        if len(roles) != len(self.actors) or not {"ego", "intruder"} <= roles:
            raise ValueError("unique roles including ego and intruder required")
        if len(self.actors) != self.config.vehicle_count:
            raise ValueError("actor count differs from requested vehicle_count")
        if any(key != route.route_id for key, route in self.routes.items()):
            raise ValueError("route dictionary key differs from route_id")
        by_role = {a.role: a for a in self.actors}
        for actor in self.actors:
            if actor.route_id not in self.routes:
                raise ValueError("unknown actor route")
            if actor.start_s > self.routes[actor.route_id].length:
                raise ValueError("actor starts beyond route")
            if actor.activation_time >= self.config.duration:
                raise ValueError("actor activates after observation horizon")
            seen = {actor.role}
            previous = actor.predecessor
            while previous is not None:
                if previous not in roles or previous in seen:
                    raise ValueError("invalid or cyclic predecessor reference")
                if by_role[previous].route_id != actor.route_id:
                    raise ValueError("predecessor must share route")
                seen.add(previous)
                previous = by_role[previous].predecessor
        if by_role["ego"].route_id == by_role["intruder"].route_id:
            raise ValueError("intruder must use a crossing route")
        if self.config.traffic_layout == "multidirectional":
            active_routes = [self.routes[actor.route_id] for actor in self.actors]
            if any(not route.lane_key or not route.approach_id for route in active_routes):
                raise ValueError("active routes require lane_key and approach_id")
            lane_counts = Counter(route.lane_key for route in active_routes)
            if len(lane_counts) < 4:
                raise ValueError("multidirectional traffic requires at least four active lane keys")
            if len({route.approach_id for route in active_routes}) < 3:
                raise ValueError("multidirectional traffic requires at least three active approaches")
            if max(lane_counts.values()) * 2 > len(self.actors):
                raise ValueError("no inbound lane may contain more than half the actors")
            if {actor.vehicle_category for actor in self.actors} != {"car", "van", "truck", "bus"}:
                raise ValueError("multidirectional traffic requires all four vehicle categories")
            if any(actor.color is None for actor in self.actors):
                raise ValueError("multidirectional actors require explicit color")
            colors = {actor.color for actor in self.actors if actor.color != (255, 255, 255)}
            if len(colors) < 6:
                raise ValueError("multidirectional traffic requires six distinct nonwhite colors")
        return self


class DemoState(Contract):
    role: Identity
    t: Nonnegative
    frame: int = Field(ge=0, strict=True)
    x: Number
    y: Number
    z: Number
    yaw: Number
    speed: Nonnegative
    speed_limit_mps: Positive | None = None


class DemoCollision(Contract):
    role: Identity
    other_role: Identity | None
    actor_id: Annotated[int, Field(gt=0, strict=True)] | None = None
    # CARLA can report environment/fake actors with sentinel ID 0.
    other_actor_id: Annotated[int, Field(ge=0, strict=True)] | None = None
    t: Nonnegative
    frame: int = Field(ge=0, strict=True)
    impulse: tuple[Number, Number, Number]

    @model_validator(mode="after")
    def check_counterpart(self):
        if self.other_role == self.role:
            raise ValueError("self collision is invalid")
        return self
