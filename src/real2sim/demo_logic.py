"""Offline geometry and evidence classification, independent of CARLA imports."""
from __future__ import annotations

import math
from collections import Counter
from types import SimpleNamespace

from .demo_models import DemoCollision, DemoRoute, DemoScene, DemoState
from .models import RoadPoint, TrajectorySample
from .compatibility import footprint_fits


def point_at(route: DemoRoute, s: float) -> RoadPoint:
    if not math.isfinite(s) or s < 0 or s > route.length + 1e-8:
        raise ValueError("distance outside validated route")
    remaining = min(s, route.length)
    for a, b in zip(route.points, route.points[1:]):
        length = math.hypot(b.x-a.x, b.y-a.y)
        if remaining <= length + 1e-8:
            fraction = min(1.0, remaining / length)
            turn = math.atan2(math.sin(b.yaw-a.yaw), math.cos(b.yaw-a.yaw))
            return RoadPoint(x=a.x+(b.x-a.x)*fraction, y=a.y+(b.y-a.y)*fraction,
                             z=a.z+(b.z-a.z)*fraction, yaw=a.yaw+turn*fraction,
                             lane_width=a.lane_width+(b.lane_width-a.lane_width)*fraction)
        remaining -= length
    return route.points[-1].model_copy()


def project_route(route: DemoRoute, x: float, y: float) -> tuple[float, float]:
    if not math.isfinite(x) or not math.isfinite(y):
        raise ValueError("projection requires finite coordinates")
    best = (0.0, float("inf"))
    along = 0.0
    for a, b in zip(route.points, route.points[1:]):
        dx, dy = b.x-a.x, b.y-a.y
        length = math.hypot(dx, dy)
        fraction = max(0.0, min(1.0, ((x-a.x)*dx+(y-a.y)*dy)/length**2))
        distance = math.hypot(x-a.x-fraction*dx, y-a.y-fraction*dy)
        if distance < best[1]:
            best = (along+fraction*length, distance)
        along += length
    return best


def initial_overlaps(scene: DemoScene) -> list[tuple[str, str]]:
    """Separating-axis test of oriented boxes, including local bbox offsets."""
    boxes = []
    for actor in scene.actors:
        p = point_at(scene.routes[actor.route_id], actor.start_s)
        v = actor.vehicle
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        offset = getattr(actor, "lane_offset", 0.0)
        cx = p.x+c*v.bbox_offset[0]-s*(v.bbox_offset[1]+offset)
        cy = p.y+s*v.bbox_offset[0]+c*(v.bbox_offset[1]+offset)
        corners = [(cx+c*x-s*y, cy+s*x+c*y) for x, y in
                   [(-v.length/2, -v.width/2), (-v.length/2, v.width/2),
                    (v.length/2, v.width/2), (v.length/2, -v.width/2)]]
        boxes.append((actor.role, corners, [(c, s), (-s, c)], p.z+v.origin_height+v.bbox_offset[2], v.height))
    overlaps = []
    for index, (role, corners, axes, z, height) in enumerate(boxes):
        for other, other_corners, other_axes, oz, oh in boxes[index+1:]:
            if abs(z-oz) >= (height+oh)/2:
                continue
            for ax, ay in axes+other_axes:
                first = [x*ax+y*ay for x, y in corners]
                second = [x*ax+y*ay for x, y in other_corners]
                if max(first) <= min(second) or max(second) <= min(first):
                    break
            else:
                overlaps.append((role, other))
    return overlaps


def _unique_collisions(collisions):
    seen = set()
    for impact in sorted(collisions, key=lambda c: (c.t, c.frame)):
        if impact.actor_id is not None and impact.other_actor_id is not None:
            pair = tuple(sorted((impact.actor_id, impact.other_actor_id)))
        else:
            pair = tuple(sorted((impact.role, impact.other_role))) if impact.other_role else (impact.role, impact.other_actor_id)
        key = (impact.frame, pair)
        if key not in seen:
            seen.add(key)
            yield impact


class DemoPolicy:
    def __init__(self, scene: DemoScene):
        self.scene = scene
        self.events: list[dict] = []
        self.conflict_time: float | None = None
        self._brakes: dict[str, tuple[float, str]] = {}
        self._last_t = -1.0
        self._actors = {a.role: a for a in scene.actors}
        self._corridor_roles = {a.role for a in scene.actors
            if scene.routes[a.route_id].corridor_points is not None and
            (a.lane_offset != 0 or a.vehicle.width + 2*abs(a.vehicle.bbox_offset[1]) >
             min(p.lane_width for p in scene.routes[a.route_id].points))}

    def _schedule(self, role, t, reason):
        if role not in self._brakes or t < self._brakes[role][0]:
            self._brakes[role] = (t, reason)

    def _threat(self, states):
        arrivals = []
        conflict_points = []
        for role in ("ego", "intruder"):
            state = states.get(role)
            if state is None or state.speed <= 0.1:
                return False
            route = self.scene.routes[self._actors[role].route_id]
            if role == "intruder" and (state.speed_limit_mps is None or state.speed <= state.speed_limit_mps):
                return False
            along, lateral = project_route(route, state.x, state.y)
            p = point_at(route, along)
            if lateral > p.lane_width/2 or along > route.conflict_s + self._actors[role].vehicle.length/2:
                return False
            distance = route.conflict_s-along
            arrivals.append(max(0.0, distance/state.speed))
            conflict_points.append(point_at(route, route.conflict_s))
        a, b = conflict_points
        return (math.dist((a.x, a.y, a.z), (b.x, b.y, b.z)) <= 3.0
                and abs(math.sin(a.yaw-b.yaw)) > 0.3
                and max(arrivals) <= 4.0 and abs(arrivals[0]-arrivals[1]) <= 1.5)

    def step(self, t: float, states: dict[str, DemoState], collisions: list[DemoCollision]) -> dict[str, float]:
        if not math.isfinite(t) or t < 0 or t < self._last_t:
            raise ValueError("policy clock must be finite, nonnegative and monotonic")
        self._last_t = t
        for role, state in states.items():
            if role not in self._actors or role != state.role or abs(state.t-t) > self.scene.config.step+1e-6:
                raise ValueError("unknown role or stale state timestamp")
        if self.conflict_time is None and self._threat(states):
            self.conflict_time = t
            self.events.append({"kind": "intrusion", "t": t, "frame": states["ego"].frame,
                                "role": "intruder", "reason": "crossing_arrival"})
            self._schedule("ego", t, "intrusion")
        for impact in _unique_collisions(collisions):
            if impact.t > t+1e-6:
                raise ValueError("collision is ahead of policy clock")
            for role in (impact.role, impact.other_role):
                if role in self._actors:
                    self._schedule(role, impact.t+self._actors[role].reaction_delay, "collision")
        for role, state in states.items():
            actor = self._actors[role]
            route = self.scene.routes[actor.route_id]
            along, lateral = project_route(route, state.x, state.y)
            stopping = state.speed**2/12 + actor.vehicle.length/2 + abs(actor.vehicle.bbox_offset[0]) + 1
            if route.length-along <= stopping or lateral > point_at(route, along).lane_width:
                self._schedule(role, t, "route_boundary")
            if role in self._corridor_roles:
                # A wide body may use connected lanes of the same carriageway,
                # but it must stop before that measured corridor narrows.
                ahead = point_at(route, min(route.length, along+stopping))
                offset = actor.lane_offset
                predicted = TrajectorySample(t=t,
                    x=ahead.x-math.sin(ahead.yaw)*offset,
                    y=ahead.y+math.cos(ahead.yaw)*offset,
                    z=ahead.z+actor.vehicle.origin_height,yaw=ahead.yaw,speed=state.speed)
                current = TrajectorySample(t=t,x=state.x,y=state.y,z=state.z,
                                           yaw=state.yaw,speed=state.speed)
                corridor = SimpleNamespace(points=route.corridor_points)
                if not all(footprint_fits(pose,actor.vehicle,corridor) for pose in (current,predicted)):
                    self._schedule(role,t,"route_boundary")
        # Propagate through arbitrary queue ordering, retaining each driver's delay.
        for _ in self.scene.actors:
            for actor in self.scene.actors:
                if actor.predecessor in self._brakes:
                    self._schedule(actor.role, self._brakes[actor.predecessor][0]+actor.reaction_delay, "predecessor")
        targets = {}
        recorded = {e["role"] for e in self.events if e["kind"] == "brake"}
        for actor in self.scene.actors:
            braking = actor.role in self._brakes and self._brakes[actor.role][0] <= t+1e-8
            targets[actor.role] = 0.0 if braking or t < actor.activation_time else actor.target_speed
            if braking and actor.role not in recorded:
                when, reason = self._brakes[actor.role]
                event = {"kind": "brake", "t": t, "role": actor.role, "reason": reason}
                if actor.role in states:
                    event["frame"] = states[actor.role].frame
                self.events.append(event)
        return targets


def evaluate_demo(scene, states, collisions, events, runtime_complete, errors, sensor_drained, *, evidence_type="unavailable") -> dict:
    """Classify supplied observations; only explicit CARLA provenance permits success."""
    states = [s if isinstance(s, DemoState) else DemoState.model_validate(s) for s in states]
    collisions = [c if isinstance(c, DemoCollision) else DemoCollision.model_validate(c) for c in collisions]
    roles = {a.role for a in scene.actors}
    reasons = list(errors)
    valid_clock = True
    by_role = {role: [] for role in roles}
    for s in states:
        if s.role not in roles:
            valid_clock = False
        elif s.t > scene.config.duration + 1e-6:
            continue
        else:
            previous = by_role[s.role]
            if previous and (s.t <= previous[-1].t or s.frame <= previous[-1].frame
                             or s.t-previous[-1].t > scene.config.step*1.5):
                valid_clock = False
            previous.append(s)
    coverage = all(samples and samples[0].t <= scene.config.step+1e-6 and
                   samples[-1].t >= scene.config.duration-scene.config.step-1e-6 for samples in by_role.values())
    valid_events = []
    for event in events:
        t = event.get("t")
        if (not isinstance(t, (int, float)) or not math.isfinite(t) or t < 0
                or event.get("role") not in roles or event.get("kind") not in {"intrusion", "brake"}):
            valid_clock = False
        elif t <= scene.config.duration + 1e-6:
            valid_events.append(event)
    # Commands are claims: confirm the measured threat at the event snapshot.
    actors = {a.role: a for a in scene.actors}
    def at(role, t):
        samples = by_role[role]
        nearest = min(samples, key=lambda s: abs(s.t-t), default=None)
        return nearest if nearest and abs(nearest.t-t) <= scene.config.step/2+1e-6 else None

    verified_intrusions = []
    threat_policy = DemoPolicy(scene)
    for event in valid_events:
        if event["kind"] != "intrusion" or event["role"] != "intruder":
            continue
        observed = {role: at(role, event["t"]) for role in ("ego", "intruder")}
        if (all(observed.values()) and observed["ego"].frame == observed["intruder"].frame
                and event.get("frame", observed["ego"].frame) == observed["ego"].frame
                and threat_policy._threat(observed)):
            verified_intrusions.append(event["t"])
    intrusion = min(verified_intrusions, default=None)
    impacts = list(_unique_collisions(collisions))
    if any(c.role not in roles or (c.other_role is not None and c.other_role not in roles)
           for c in impacts):
        valid_clock = False
    impacts = [c for c in impacts if c.t <= scene.config.duration + 1e-6]
    if any(at(c.role, c.t) is None or at(c.role, c.t).frame != c.frame for c in impacts if c.role in roles):
        valid_clock = False
    vehicle_impacts = [c for c in impacts if c.role in roles and c.other_role in roles]
    response = response_frame = slowing_time = None
    for event in sorted(valid_events, key=lambda e: e["t"]):
        if not (event["kind"] == "brake" and event["role"] == "ego"
                and event.get("reason") == "intrusion" and intrusion is not None
                and intrusion <= event["t"] <= intrusion+scene.config.step*1.5):
            continue
        start = at("ego", event["t"])
        if start is None or event.get("frame", start.frame) != start.frame:
            continue
        first_impact = min((c.t for c in impacts if "ego" in (c.role, c.other_role)
                            and c.t >= event["t"]), default=float("inf"))
        slowing = next((s for s in by_role["ego"] if start.t < s.t <= start.t+2 and s.t < first_impact-1e-6
                        and s.speed <= start.speed-max(0.5, start.speed*0.1)), None)
        if slowing is not None:
            response, response_frame, slowing_time = event["t"], start.frame, slowing.t
            break

    # A bounded temporal attribution, not proof of physical causality. Reciprocal
    # sensor callbacks are required for every edge used as chain evidence.
    callback_directions = {}
    for c in collisions:
        if c.role in roles and c.other_role in roles:
            key = (c.frame, tuple(sorted((c.role, c.other_role))))
            callback_directions.setdefault(key, set()).add((c.role, c.other_role))
    connected = {"ego"}
    connected_at = {"ego": response}
    chain_pairs = set()
    reciprocal_complete = True
    if response is not None:
        frames = sorted({c.frame for c in vehicle_impacts})
        for frame in frames:
            pending = [c for c in vehicle_impacts if c.frame == frame]
            # Closure over a simultaneous frame prevents sensor delivery order
            # from deciding whether A-B plus B-C is connected to A.
            changed = True
            while changed:
                changed = False
                for c in pending[:]:
                    pair = tuple(sorted((c.role, c.other_role)))
                    if c.frame <= response_frame or c.t < slowing_time or c.t > scene.config.duration:
                        pending.remove(c)
                        continue
                    if not any(role in connected and 0 <= c.t-connected_at[role] <= 4
                               for role in pair):
                        continue
                    blocked = any(e["kind"] == "brake" and e["role"] in pair and e["t"] <= c.t
                                  and (e.get("reason") == "route_boundary" or
                                       (e.get("reason") == "collision" and e["t"] < response))
                                  for e in valid_events)
                    blocked = blocked or any(old.t < response and
                                             set((old.role, old.other_role)).intersection(pair)
                                             for old in impacts)
                    supported = all(role in connected or role == "intruder" or
                                    (actors[role].predecessor in connected and
                                     any(e["kind"] == "brake" and e["role"] == role
                                         and e.get("reason") == "predecessor"
                                         and response <= e["t"] <= c.t+actors[role].reaction_delay+scene.config.step
                                         for e in valid_events)) for role in pair)
                    if blocked or not supported:
                        pending.remove(c)
                        continue
                    directions = callback_directions.get((frame, pair), set())
                    if not {(pair[0], pair[1]), (pair[1], pair[0])} <= directions:
                        reciprocal_complete = False
                        pending.remove(c)
                        continue
                    new_roles = set(pair)-connected
                    for role in new_roles:
                        connected_at[role] = c.t
                    connected.update(pair)
                    chain_pairs.add(pair)
                    pending.remove(c)
                    changed = True
    complete = bool(runtime_complete and coverage and valid_clock and not errors)
    evidence_complete = bool(sensor_drained and valid_clock and reciprocal_complete)
    chain = bool(evidence_complete and len(connected) >= 3 and len(chain_pairs) >= 2)
    if not coverage:
        reasons.append("observation horizon missing for one or more actors")
    if not valid_clock:
        reasons.append("invalid observation clock or event identity")
    if not sensor_drained:
        reasons.append("collision sensor callbacks not drained")
    if evidence_type != "carla":
        reasons.append("live CARLA evidence provenance unavailable")
    if intrusion is None:
        reasons.append("no intersection intrusion observed")
    if response is None:
        reasons.append("no emergency response to intrusion observed")
    if not reciprocal_complete:
        reasons.append("missing reciprocal collision callbacks for candidate chain")
    if not chain:
        reasons.append("no ego-rooted collision chain of three vehicles and two pairs")
    report = {"schema_version": 1, "evidence_type": evidence_type, "setup_success": bool(states and all(by_role.values())),
            "runtime_complete": complete, "intrusion_observed": intrusion is not None,
            "emergency_response": response is not None, "any_collision": bool(impacts),
            "distinct_vehicle_pairs": len({tuple(sorted((c.role, c.other_role))) for c in vehicle_impacts}),
            "chain_vehicle_roles": sorted(connected) if chain_pairs else [], "chain_pair_count": len(chain_pairs),
            "chain_collision": chain, "sensor_drained": bool(sensor_drained),
            "reciprocal_callbacks_complete": reciprocal_complete,
            "causal_attribution": "bounded temporal and predecessor evidence; not proof of causality",
            "success": bool(evidence_type == "carla" and complete and chain and response is not None), "reasons": reasons}
    if scene.config.traffic_layout == "multidirectional":
        active = {a.route_id for a in scene.actors}
        report["planned_traffic"] = {
            "vehicle_count": len(scene.actors),
            "categories": dict(Counter(a.vehicle_category for a in scene.actors)),
            "color_count": len({a.color for a in scene.actors}),
            "inbound_lane_count": len({scene.routes[r].lane_key for r in active}),
            "approach_count": len({scene.routes[r].approach_id for r in active}),
        }
    return report
