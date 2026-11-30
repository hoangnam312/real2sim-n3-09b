"""Versioned, finite-valued contracts for the compatibility probe.

Positions are CARLA actor origins in metres; yaw is radians in CARLA's
left-handed XY plane. Bounding-box offsets are in the actor's local frame.
"""
from __future__ import annotations

import hashlib
import json
import math
from typing import Annotated, Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator

Number = Annotated[float, Field(allow_inf_nan=False)]
Positive = Annotated[float, Field(gt=0, allow_inf_nan=False)]
Role = Literal["ego", "lead"]


def canonical_bytes(value: dict) -> bytes:
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


class Contract(BaseModel):
    model_config = ConfigDict(extra="forbid", validate_assignment=True)


class VehicleSpec(Contract):
    blueprint: str = Field(pattern=r"^vehicle\.[a-zA-Z0-9_.]+$")
    length: Positive
    width: Positive
    height: Positive
    bbox_offset: tuple[Number, Number, Number]
    origin_height: Number = 0.05


class RoadPoint(Contract):
    x: Number
    y: Number
    z: Number
    yaw: Number
    lane_width: Positive


class RoadProfile(Contract):
    schema_version: Literal[1] = 1
    profile_id: str = Field(min_length=1)
    map_name: str = Field(pattern=r"^[A-Za-z0-9_/]+$")
    carla_version: Literal["0.9.16"] = "0.9.16"
    captured: bool = False
    points: list[RoadPoint] = Field(min_length=2)
    vehicles: dict[Role, VehicleSpec]

    @model_validator(mode="after")
    def check_geometry(self):
        if set(self.vehicles) != {"ego", "lead"}:
            raise ValueError("Road profile must describe ego and lead blueprints")
        origin = self.points[0]
        for p in self.points:
            delta = math.atan2(math.sin(p.yaw - origin.yaw), math.cos(p.yaw - origin.yaw))
            if abs(delta) > math.radians(5) + 1e-8:
                raise ValueError("Road heading deviation exceeds 5 degrees")
        for a, b in zip(self.points, self.points[1:]):
            dx, dy = b.x - a.x, b.y - a.y
            if math.hypot(dx, dy) < 1e-5:
                raise ValueError("Duplicate road points")
            direction = math.atan2(dy, dx)
            delta = math.atan2(math.sin(direction - origin.yaw), math.cos(direction - origin.yaw))
            if abs(delta) > math.radians(5) + 1e-8:
                raise ValueError("Road centreline is not straight and forward")
        return self


class TrajectorySample(Contract):
    t: Number
    x: Number
    y: Number
    z: Number
    yaw: Number
    speed: Annotated[float, Field(ge=0, allow_inf_nan=False)]


class ProbeActor(Contract):
    vehicle: VehicleSpec
    samples: list[TrajectorySample] = Field(min_length=2)


class PreparedScenario(Contract):
    schema_version: Literal[1] = 1
    scenario_id: Literal["compatibility-probe-v1"] = "compatibility-probe-v1"
    road: RoadProfile
    duration: Literal[5.0] = 5.0
    step: Literal[0.05] = 0.05
    actors: dict[Role, ProbeActor]

    @property
    def scenario_hash(self) -> str:
        return hashlib.sha256(canonical_bytes(self.model_dump())).hexdigest()


class ObservedSample(TrajectorySample):
    role: Role
    frame: Annotated[int, Field(ge=0)]
    world_time: Number


class ClockAnchor(Contract):
    frame: Annotated[int, Field(ge=0)]
    world_time: Number
    game_time: Annotated[float, Field(ge=0, allow_inf_nan=False)]


class ProbeRun(Contract):
    schema_version: Literal[1] = 1
    scenario_hash: str
    evidence_type: Literal["carla", "synthetic", "unavailable"]
    carla_version: str = "unavailable"
    scenario_runner_version: str = "unavailable"
    status: Literal["completed", "failed"] = "failed"
    fixed_delta_seconds: Number | None = None
    action_start_times: dict[Role, Number] = Field(default_factory=dict)
    clock_anchor: ClockAnchor | None = None
    terminal_status: str | None = None
    time_origin: str = "unavailable"
    vehicles: dict[Role, VehicleSpec] = Field(default_factory=dict)
    samples: list[ObservedSample] = Field(default_factory=list)
    error: str | None = None


class ActorMetrics(Contract):
    coverage: Number = 0.0
    ade: Number | None = None
    final_position_error: Number | None = None
    heading_error_deg: Number | None = None
    speed_error: Number | None = None
    travelled_distance: Number | None = None
    complete: bool = False


class CompatibilityReport(Contract):
    schema_version: Literal[1] = 1
    scenario_hash: str
    passed: bool
    actors: dict[Role, ActorMetrics]
    reasons: list[str]
    error: str | None = None
