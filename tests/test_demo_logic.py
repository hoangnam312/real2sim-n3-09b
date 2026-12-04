"""Offline algorithm checks; these fixtures are never live runtime evidence."""
import math

import pytest
from pydantic import ValidationError

from real2sim.demo_models import DemoActor, DemoCollision, DemoConfig, DemoRoute, DemoScene, DemoState
from real2sim.demo_logic import DemoPolicy, evaluate_demo, initial_overlaps, point_at, project_route
from real2sim.models import RoadPoint, VehicleSpec


def scene_fixture():
    vehicle = VehicleSpec(blueprint="vehicle.test.car", length=4, width=2, height=1.5, bbox_offset=(0, 0, 0))
    def route(name, points):
        return DemoRoute(route_id=name, points=[RoadPoint(x=x, y=y, z=0, yaw=yaw, lane_width=3.5) for x, y, yaw in points], conflict_s=100, speed_limit_mps=10)
    return DemoScene(map_name="/Game/Carla/Maps/Town10HD_Opt", junction_id=1,
        config=DemoConfig(seed=7, vehicle_count=3), conflict_location=(0, 0, 0),
        routes={"main": route("main", [(-100, 0, 0), (100, 0, 0)]), "cross": route("cross", [(0, -100, math.pi/2), (0, 100, math.pi/2)])},
        actors=[DemoActor(role="ego", route_id="main", start_s=40, target_speed=6, activation_time=0, reaction_delay=0, vehicle=vehicle),
                DemoActor(role="follower", route_id="main", start_s=30, target_speed=6, activation_time=0, reaction_delay=1, predecessor="ego", vehicle=vehicle),
                DemoActor(role="intruder", route_id="cross", start_s=20, target_speed=15, activation_time=0, reaction_delay=0, vehicle=vehicle)])


def state(role, t, x, y, speed=6, speed_limit_mps=10):
    return DemoState(role=role, t=t, frame=round(t*20), x=x, y=y, z=0, yaw=0, speed=speed,
                     speed_limit_mps=speed_limit_mps)


@pytest.mark.parametrize("field,value", [("duration", float("nan")), ("step", float("inf")), ("vehicle_count", 2), ("seed", 1.5)])
def test_config_rejects_invalid_parameters(field, value):
    with pytest.raises(ValidationError):
        DemoConfig(**{"seed": 7, field: value})


def test_roundtrip_seed_and_invalid_actor_reference():
    scene = scene_fixture()
    assert DemoScene.model_validate_json(scene.model_dump_json()).config.seed == 7
    raw = scene.model_dump()
    raw["actors"][1]["predecessor"] = "missing"
    with pytest.raises(ValidationError):
        DemoScene.model_validate(raw)


def test_route_interpolation_projection_and_boundary():
    route = scene_fixture().routes["main"]
    assert point_at(route, 75).x == -25
    assert project_route(route, -25, 4) == pytest.approx((75, 4))
    with pytest.raises(ValueError):
        point_at(route, 201)


def test_footprints_include_local_bbox_offsets_and_rotation():
    scene = scene_fixture()
    scene.actors[1].start_s = 43
    assert initial_overlaps(scene) == [("ego", "follower")]
    scene.actors[1].vehicle = scene.actors[1].vehicle.model_copy(update={"bbox_offset": (-10, 0, 0)})
    assert initial_overlaps(scene) == []


def test_conflict_uses_live_route_arrivals_then_delays_follower():
    scene = scene_fixture()
    policy = DemoPolicy(scene)
    states = {"ego": state("ego", 10, -12, 0), "intruder": state("intruder", 10, 0, -30, 15), "follower": state("follower", 10, -22, 0)}
    assert policy.step(10, states, [])["ego"] == 0
    assert policy.conflict_time == 10
    assert policy.step(10, states, [])["follower"] == 6
    assert policy.step(11, {role: s.model_copy(update={"t": 11, "frame": 220}) for role, s in states.items()}, [])["follower"] == 0
    assert [e["kind"] for e in policy.events].count("intrusion") == 1


def test_nearby_unrelated_geometry_and_passed_conflict_do_not_trigger():
    scene = scene_fixture()
    for x, y in [(20, -12), (0, 15)]:
        policy = DemoPolicy(scene)
        policy.step(10, {"ego": state("ego", 10, -12, 0), "intruder": state("intruder", 10, x, y, 15)}, [])
        assert policy.conflict_time is None


def test_boundary_and_activation_stop_targets():
    scene = scene_fixture()
    scene.actors[1].activation_time = 20
    targets = DemoPolicy(scene).step(10, {"ego": state("ego", 10, 98, 0)}, [])
    assert targets["ego"] == 0
    assert targets["follower"] == 0


def collision(a, b, t=12, frame=240):
    return DemoCollision(role=a, other_role=b, t=t, frame=frame, impulse=(1, 0, 0))


def physical_samples():
    samples = []
    for frame in range(1201):
        t = frame/20
        d = max(0, min(1, t-10))
        samples.extend([state("ego", t, -72+6*min(t, 10)+6*d-3*d*d, 0, max(0, 6-6*d)),
                        state("follower", t, -82+6*t, 0),
                        state("intruder", t, 0, -180+15*t, 15)])
    return samples


def physical_events():
    return [{"kind": "intrusion", "t": 10, "role": "intruder"},
            {"kind": "brake", "t": 10, "role": "ego", "reason": "intrusion"},
            {"kind": "brake", "t": 11, "role": "follower", "reason": "predecessor"}]


def reciprocal(a, b, t=12, frame=240):
    return [collision(a, b, t, frame), collision(b, a, t, frame)]


def test_evaluator_deduplicates_callbacks_and_requires_ego_rooted_ordered_chain():
    scene = scene_fixture()
    states = physical_samples()
    events = physical_events()
    impacts = reciprocal("ego", "follower") + reciprocal("follower", "intruder", 13, 260)
    report = evaluate_demo(scene, states, impacts, events, True, [], True)
    assert report["distinct_vehicle_pairs"] == 2
    assert report["chain_collision"] is True
    assert report["runtime_complete"] is True
    assert report["success"] is False  # No live evidence provenance supplied.
    assert evaluate_demo(scene, states, impacts, events, True, [], False)["chain_collision"] is False
    unrelated = [collision("follower", "intruder"), collision("ego", "follower", 9, 180)]
    assert evaluate_demo(scene, states, unrelated, events, True, [], True)["chain_collision"] is False


def test_collision_response_is_idempotent_and_delayed():
    policy = DemoPolicy(scene_fixture())
    impacts = [collision("follower", None, 2, 40)]
    assert policy.step(2, {}, impacts)["follower"] == 6
    assert policy.step(3, {}, impacts)["follower"] == 0
    policy.step(4, {}, impacts)
    assert len([e for e in policy.events if e["role"] == "follower"]) == 1


def test_state_rejects_nonfinite_and_negative_clock():
    with pytest.raises(ValidationError):
        state("ego", -1, 0, 0)
    with pytest.raises(ValidationError):
        state("ego", 0, float("nan"), 0)


def test_evaluation_rejects_future_events_unknown_collisions_and_sparse_observations():
    scene = scene_fixture()
    states = [state(a.role, t, -20, 0) for t in (0, 60) for a in scene.actors]
    report = evaluate_demo(scene, states, [collision("ego", "unknown")],
                           [{"kind": "intrusion", "t": 61, "role": "intruder"}], True, [], True, evidence_type="carla")
    assert report["runtime_complete"] is False
    assert report["intrusion_observed"] is False


def test_full_physical_evidence_gates_success():
    scene = scene_fixture()
    samples = physical_samples()
    events = physical_events()
    impacts = reciprocal("ego", "follower") + reciprocal("follower", "intruder", 13, 260)
    assert evaluate_demo(scene, samples, impacts, events, True, [], True, evidence_type="carla")["success"] is True
    assert evaluate_demo(scene, samples, impacts, events, False, [], True, evidence_type="carla")["success"] is False


def test_post_horizon_records_do_not_invalidate_complete_observation():
    scene = scene_fixture()
    samples = [state(a.role, frame/20, -20, 0) for frame in range(1221) for a in scene.actors]
    report = evaluate_demo(scene, samples, [collision("ego", "follower", 60.5, 1210)],
                           [{"kind": "intrusion", "t": 60.5, "role": "intruder"}], True, [], True, evidence_type="carla")
    assert report["runtime_complete"] is True
    assert report["any_collision"] is False
    assert report["intrusion_observed"] is False
    assert report["reasons"]


def test_slow_intruder_and_forged_events_cannot_establish_intrusion():
    scene = scene_fixture()
    current = {"ego": state("ego", 10, -12, 0), "intruder": state("intruder", 10, 0, -12, 6)}
    policy = DemoPolicy(scene)
    assert policy.step(10, current, [])["ego"] == 6
    samples = [s.model_copy(update={"speed": 6}) if s.role == "intruder" else s for s in physical_samples()]
    assert evaluate_demo(scene, samples, [], physical_events(), True, [], True)["intrusion_observed"] is False


def test_commands_without_measured_slowing_are_not_emergency_response():
    samples = [s.model_copy(update={"speed": 6}) if s.role == "ego" else s for s in physical_samples()]
    assert evaluate_demo(scene_fixture(), samples, [], physical_events(), True, [], True)["emergency_response"] is False


@pytest.mark.parametrize("t,frame", [(10, 200), (30, 600)])
def test_same_command_frame_or_late_unrelated_pileup_cannot_root_chain(t, frame):
    impacts = reciprocal("ego", "follower", t, frame) + reciprocal("follower", "intruder", t+.05, frame+1)
    report = evaluate_demo(scene_fixture(), physical_samples(), impacts, physical_events(), True, [], True)
    assert report["chain_collision"] is False


def test_same_frame_chain_order_is_stable_and_missing_reciprocal_fails():
    first = reciprocal("ego", "follower")
    second = reciprocal("follower", "intruder")
    for impacts in (first+second, second+first):
        assert evaluate_demo(scene_fixture(), physical_samples(), impacts, physical_events(), True, [], True)["chain_collision"] is True
    assert evaluate_demo(scene_fixture(), physical_samples(), first+second[:1], physical_events(), True, [], True)["chain_collision"] is False


def test_prior_boundary_brake_cannot_participate_in_chain():
    events = physical_events()+[{"kind": "brake", "t": 9, "role": "follower", "reason": "route_boundary"}]
    impacts = reciprocal("ego", "follower") + reciprocal("follower", "intruder", 13, 260)
    assert evaluate_demo(scene_fixture(), physical_samples(), impacts, events, True, [], True)["chain_collision"] is False


def test_external_collision_actor_ids_preserve_distinct_contacts():
    from real2sim.demo_logic import _unique_collisions
    a = DemoCollision(role="ego", other_role=None, actor_id=1, other_actor_id=10, t=1, frame=20, impulse=(1, 0, 0))
    b = a.model_copy(update={"other_actor_id": 11})
    assert len(list(_unique_collisions([a, b]))) == 2
    with pytest.raises(ValidationError):
        DemoCollision(role="ego", other_role=None, actor_id=0, t=1, frame=20, impulse=(1, 0, 0))


def test_inconsistent_event_frame_or_collision_clock_cannot_establish_chain():
    events = physical_events()
    events[0]["frame"] = 199
    impacts = reciprocal("ego", "follower")+reciprocal("follower", "intruder", 13, 260)
    assert evaluate_demo(scene_fixture(), physical_samples(), impacts, events, True, [], True)["intrusion_observed"] is False
    events = physical_events()
    bad_impacts = reciprocal("ego", "follower", 12, 201)+reciprocal("follower", "intruder", 13, 202)
    assert evaluate_demo(scene_fixture(), physical_samples(), bad_impacts, events, True, [], True)["chain_collision"] is False


def test_impact_induced_speed_drop_is_not_braking_evidence():
    samples = [s.model_copy(update={"speed": 6 if s.t < 12 else 0}) if s.role == "ego" else s for s in physical_samples()]
    assert evaluate_demo(scene_fixture(), samples, reciprocal("ego", "follower"), physical_events(), True, [], True)["emergency_response"] is False


def test_prior_impact_blocks_both_participants_regardless_of_callback_direction():
    scene = scene_fixture()
    extra = scene.actors[1].model_copy(update={"role": "other", "start_s": 10, "predecessor": None})
    scene.config.vehicle_count = 4
    scene.actors.append(extra)
    samples = physical_samples()+[state("other", frame/20, -90, 0) for frame in range(1201)]
    chain = reciprocal("ego", "follower")+reciprocal("follower", "intruder", 13, 260)
    events = physical_events()+[{"kind": "brake", "role": "follower", "t": 10.5, "reason": "collision"}]
    prior = reciprocal("other", "follower", 9.5, 190)
    for callbacks in (prior, prior[::-1]):
        report = evaluate_demo(scene, samples, callbacks+chain, events, True, [], True)
        assert report["chain_collision"] is False


@pytest.mark.parametrize("limit,speed,expected", [(20, 15, False), (8, 9, True), (None, 15, False)])
def test_threat_uses_current_live_speed_limit_instead_of_prepared_limit(limit, speed, expected):
    scene = scene_fixture()
    states = {"ego": state("ego", 10, -12, 0),
              "intruder": state("intruder", 10, 0, -2*speed, speed, limit)}
    policy = DemoPolicy(scene)
    policy.step(10, states, [])
    assert (policy.conflict_time is not None) is expected
    samples = [s.model_copy(update={"speed": speed, "speed_limit_mps": limit, "y": -2*speed})
               if s.role == "intruder" and s.t == 10 else s for s in physical_samples()]
    assert evaluate_demo(scene, samples, [], physical_events(), True, [], True)["intrusion_observed"] is expected
