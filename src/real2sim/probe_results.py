"""Evaluate only the fixed compatibility probe, without fitting space or time."""
from __future__ import annotations

import bisect
import math

from .compatibility import footprint_fits
from .models import ActorMetrics, CompatibilityReport, PreparedScenario, ProbeRun


def vehicle_specs_match(expected, actual, tolerance: float = 0.01) -> bool:
    if expected.blueprint != actual.blueprint:
        return False
    a = (expected.length, expected.width, expected.height, *expected.bbox_offset)
    b = (actual.length, actual.width, actual.height, *actual.bbox_offset)
    return all(abs(x - y) <= tolerance for x, y in zip(a, b))


def _distance(a, b):
    return math.sqrt((a.x - b.x)**2 + (a.y - b.y)**2 + (a.z - b.z)**2)


def _reference_at(samples, t):
    times = [s.t for s in samples]
    if t < times[0] - 1e-7 or t > times[-1] + 1e-7:
        raise ValueError("Observation is outside reference time support")
    t = max(times[0], min(times[-1], t))
    i = min(max(1, bisect.bisect_left(times, t)), len(times) - 1)
    a, b = samples[i - 1], samples[i]
    u = (t - a.t) / (b.t - a.t)
    return a.model_copy(update={
        k: getattr(a, k) + u * (getattr(b, k) - getattr(a, k))
        for k in ("t", "x", "y", "z", "yaw", "speed")
    })


def _initial_overlap(probe, first):
    """Separating-axis test of the two oriented blueprint bounding boxes."""
    centres, boxes = [], []
    for role in ("ego", "lead"):
        p, v = first[role], probe.actors[role].vehicle
        c, s = math.cos(p.yaw), math.sin(p.yaw)
        ox, oy, _ = v.bbox_offset
        centres.append((p.x + c * ox - s * oy, p.y + s * ox + c * oy))
        boxes.append((c, s, v.length / 2, v.width / 2))
    for c, s, _, _ in boxes:
        for ax, ay in ((c, s), (-s, c)):
            distance = abs((centres[1][0] - centres[0][0]) * ax + (centres[1][1] - centres[0][1]) * ay)
            radii = sum(l * abs(c1 * ax + s1 * ay) + w * abs(-s1 * ax + c1 * ay)
                        for c1, s1, l, w in boxes)
            if distance > radii:
                return False
    return True


def evaluate_probe(probe: PreparedScenario, run: ProbeRun) -> CompatibilityReport:
    if run.scenario_hash != probe.scenario_hash:
        raise ValueError("Scenario hash mismatch")
    reasons = []
    if run.evidence_type != "carla":
        reasons.append("SYNTHETIC_EVIDENCE" if run.evidence_type == "synthetic" else "NO_CARLA_EVIDENCE")
    if not probe.road.captured:
        reasons.append("ROAD_NOT_CAPTURED")
    if run.carla_version != "0.9.16" or run.scenario_runner_version != "v0.9.16":
        reasons.append("TARGET_VERSION_MISMATCH")
    if run.status != "completed":
        reasons.append("RUNTIME_FAILED")
    if run.terminal_status != "SUCCESS":
        reasons.append("RUNTIME_TREE_NOT_SUCCESS")
    if run.fixed_delta_seconds is None or abs(run.fixed_delta_seconds - 0.05) > 1e-6:
        reasons.append("TICK_RATE_MISMATCH")
    if set(run.action_start_times) != {"ego", "lead"}:
        reasons.append("MISSING_ACTION_TIME_ORIGIN")
    elif abs(run.action_start_times["ego"] - run.action_start_times["lead"]) > 1e-6:
        reasons.append("ACTOR_START_DESYNCHRONIZED")
    metrics = {role: ActorMetrics() for role in ("ego", "lead")}
    if not run.samples and run.status == "failed":
        return CompatibilityReport(scenario_hash=probe.scenario_hash, passed=False, actors=metrics,
                                   reasons=reasons, error=run.error)
    if set(s.role for s in run.samples) != {"ego", "lead"}:
        raise ValueError("Runtime observations must contain exactly ego and lead")
    if run.clock_anchor is None or set(run.action_start_times) != {"ego", "lead"}:
        raise ValueError("Missing measured clock anchor or action markers")
    if run.time_origin != "ScenarioRunner ACTION START blackboard; no fitted offset":
        raise ValueError("Unrecognized measured time origin")
    anchor = run.clock_anchor
    start = run.action_start_times["ego"]
    if any(t < 0 or t > anchor.game_time for t in run.action_start_times.values()):
        raise ValueError("Action markers are outside the measured GameTime clock")
    epoch = anchor.world_time - anchor.game_time + start
    frame_clock = {}
    offsets = []
    first = {}
    for role, actor in probe.actors.items():
        if role not in run.vehicles or not vehicle_specs_match(actor.vehicle, run.vehicles[role]):
            raise ValueError(f"Blueprint or bounding-box mismatch: {role}")
        samples = [s for s in run.samples if s.role == role]
        for a, b in zip(samples, samples[1:]):
            if b.t <= a.t or b.frame <= a.frame or b.world_time <= a.world_time:
                raise ValueError(f"Non-monotonic time/frame for {role}")
            if abs((b.world_time - a.world_time) - 0.05 * (b.frame - a.frame)) > 1e-5:
                raise ValueError(f"World time does not match the 20Hz frame clock: {role}")
        errors, heading, speed, bins = [], [], [], set()
        for sample in samples:
            expected_world_time = anchor.world_time + (sample.frame - anchor.frame) * 0.05
            if abs(sample.world_time - expected_world_time) > 1e-5:
                raise ValueError("Observation frame disagrees with the measured world clock anchor")
            if abs(sample.t - (sample.world_time - epoch)) > 1e-5:
                raise ValueError("Observation time differs from the action marker time origin")
            previous = frame_clock.setdefault(sample.frame, (sample.t, sample.world_time))
            if abs(previous[0] - sample.t) > 1e-6 or abs(previous[1] - sample.world_time) > 1e-6:
                raise ValueError("Actors disagree on the frame clock")
            offsets.append(sample.world_time - sample.t)
            reference = _reference_at(actor.samples, sample.t)
            errors.append(_distance(sample, reference))
            delta = sample.yaw - reference.yaw
            heading.append(abs(math.degrees(math.atan2(math.sin(delta), math.cos(delta)))))
            speed.append(abs(sample.speed - reference.speed))
            index = round(sample.t / 0.05)
            if 0 <= index <= 100 and abs(sample.t - index * 0.05) <= 0.025 + 1e-7:
                bins.add(index)
            if not footprint_fits(sample, actor.vehicle, probe.road):
                if f"OFFROAD_{role.upper()}" not in reasons:
                    reasons.append(f"OFFROAD_{role.upper()}")
        coverage = len(bins) / 101
        complete = coverage >= 0.95 and abs(samples[0].t) <= 1e-6 and abs(samples[-1].t - 5.0) <= 1e-6
        end_error = _distance(samples[-1], actor.samples[-1])
        travelled = _distance(samples[0], samples[-1])
        result = ActorMetrics(coverage=coverage, ade=sum(errors) / len(errors),
                              final_position_error=end_error, heading_error_deg=sum(heading) / len(heading),
                              speed_error=sum(speed) / len(speed), travelled_distance=travelled, complete=complete)
        metrics[role] = result
        first[role] = samples[0]
        if not complete:
            reasons.append(f"INCOMPLETE_{role.upper()}")
        if result.ade > 1.0 + 1e-7 or end_error > 1.0 + 1e-7 or travelled < 24.0 - 1e-7:
            reasons.append(f"REPLAY_ERROR_{role.upper()}")
    if max(offsets) - min(offsets) > 1e-6:
        raise ValueError("Time origin varies between observations")
    if abs(first["ego"].t - first["lead"].t) > 1e-6:
        reasons.append("INITIAL_FRAME_DESYNCHRONIZED")
    if _initial_overlap(probe, first):
        reasons.append("INITIAL_OVERLAP")
    return CompatibilityReport(scenario_hash=probe.scenario_hash, passed=not reasons,
                               actors=metrics, reasons=reasons, error=run.error)
