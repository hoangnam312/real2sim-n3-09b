"""Exercise CARLA fleet discovery at the external actor boundary."""
import math
import random
from types import SimpleNamespace as NS

import pytest

from real2sim.models import RoadPoint
from real2sim_carla.demo_fleet import actor_color, capture_fleet, vehicle_mix


class Attribute:
    def __init__(self, value, modifiable=True):
        self.value, self.is_modifiable = value, modifiable

    def __int__(self):
        return int(self.value)


class Blueprint:
    def __init__(self, name, *, color=True, wheels=4):
        self.id = name
        self.attributes = {"number_of_wheels": Attribute(wheels)}
        if color is not None:
            self.attributes["color"] = Attribute("0,0,0", color)

    def has_attribute(self, name):
        return name in self.attributes

    def get_attribute(self, name):
        return self.attributes[name]

    def set_attribute(self, name, value):
        self.attributes[name] = Attribute(value)


class Library(list):
    def filter(self, pattern):
        assert pattern == "vehicle.*"
        return self


class World:
    def __init__(self, *, missing=None, bad_color=None, invalid=None, fail=None):
        self.lengths = {"vehicle.tesla.model3": 4.7, "vehicle.audi.a2": 3.8,
                        "vehicle.mercedes.sprinter": 6.0,
                        "vehicle.carlamotors.carlacola": 8.0,
                        "vehicle.mitsubishi.fusorosa": 9.0}
        self.library = Library(Blueprint(name, color=name != bad_color)
                               for name in self.lengths if name != missing)
        self.live, self.destroyed, self.transforms = [], [], []
        self.invalid, self.fail = invalid, fail

    def get_blueprint_library(self):
        return self.library

    def try_spawn_actor(self, blueprint, transform):
        assert not self.live, "measure one actor at a time"
        self.transforms.append(transform)
        if self.fail == "spawn":
            return None
        length = self.lengths[blueprint.id]
        actor = NS(type_id=blueprint.id,
                   bounding_box=NS(extent=NS(x=length / 2, y=1, z=1.5),
                                   location=NS(x=.4, y=0, z=1.1),
                                   rotation=NS(yaw=0, pitch=0, roll=0)))
        if blueprint.id == self.invalid:
            actor.bounding_box.extent.x = float("nan")

        def physics(enabled):
            assert enabled is False
            if self.fail == "physics":
                raise RuntimeError("physics failed")

        def destroy():
            self.live.remove(actor)
            self.destroyed.append(blueprint.id)
            return True

        actor.set_simulate_physics, actor.destroy = physics, destroy
        self.live.append(actor)
        return actor

    def wait_for_tick(self, timeout):
        assert timeout > 0
        if self.fail == "wait" and self.live:
            raise RuntimeError("wait failed")
        return NS()


CARLA = NS(Location=lambda **kw: NS(**kw), Rotation=lambda **kw: NS(**kw),
           Transform=lambda location, rotation: NS(location=location, rotation=rotation))
POINT = RoadPoint(x=10, y=20, z=3, yaw=math.pi / 2, lane_width=3.5)


def test_capture_records_each_real_blueprint_footprint_and_cleans_up():
    world = World()
    fleet = capture_fleet(CARLA, world, POINT)
    assert {entry.category for entry in fleet} == {"car", "van", "truck", "bus"}
    assert sum(entry.category == "car" for entry in fleet) >= 2
    for entry in fleet:
        assert entry.vehicle.length == world.lengths[entry.vehicle.blueprint]
        assert entry.vehicle.bbox_offset == (.4, 0, 1.1)
        assert entry.color_supported
    assert not world.live
    assert len(world.destroyed) == len(fleet)
    assert all(tf.location.z == 4 and tf.rotation.yaw == 90 for tf in world.transforms)


@pytest.mark.parametrize("missing", ["vehicle.mercedes.sprinter",
                                    "vehicle.carlamotors.carlacola",
                                    "vehicle.mitsubishi.fusorosa"])
def test_missing_category_fails_before_spawning(missing):
    world = World(missing=missing)
    with pytest.raises(ValueError, match="categor"):
        capture_fleet(CARLA, world, POINT)
    assert not world.transforms


@pytest.mark.parametrize("color", [False, None])
def test_unrecolorable_category_is_rejected(color):
    world = World()
    world.library = Library(Blueprint(bp.id, color=color if "sprinter" in bp.id else True)
                            for bp in world.library)
    with pytest.raises(ValueError, match="categor"):
        capture_fleet(CARLA, world, POINT)
    assert not world.live


def test_two_wheel_blueprint_cannot_supply_a_category():
    world = World()
    for bp in world.library:
        if "fusorosa" in bp.id:
            bp.attributes["number_of_wheels"] = Attribute(2)
    with pytest.raises(ValueError, match="categor"):
        capture_fleet(CARLA, world, POINT)


@pytest.mark.parametrize("failure", ["physics", "wait", "spawn"])
def test_capture_failure_leaves_no_measurement_actor(failure):
    world = World(fail=failure)
    with pytest.raises((ValueError, RuntimeError)):
        capture_fleet(CARLA, world, POINT)
    assert not world.live
    assert len(world.destroyed) == (0 if failure == "spawn" else 1)


def test_invalid_measured_geometry_is_rejected_and_actor_destroyed():
    world = World(invalid="vehicle.tesla.model3")
    with pytest.raises(ValueError):
        capture_fleet(CARLA, world, POINT)
    assert not world.live
    assert world.destroyed == ["vehicle.tesla.model3"]


@pytest.mark.parametrize("count", [20, 30])
def test_seeded_vehicle_mix_preserves_ego_intruder_and_four_categories(count):
    mix = vehicle_mix(count, random.Random(41))
    assert len(mix) == count
    assert mix[:2] == ["car", "car"]
    assert set(mix) == {"car", "van", "truck", "bus"}
    assert mix == vehicle_mix(count, random.Random(41))
    assert mix != vehicle_mix(count, random.Random(42))


def test_mix_rejects_counts_that_cannot_hold_all_four_categories():
    with pytest.raises(ValueError):
        vehicle_mix(4, random.Random(1))


def test_palette_is_saturated_and_preserves_signal_roles():
    assert actor_color("ego", 0) == (0, 90, 255)
    assert actor_color("intruder", 1) == (255, 30, 30)
    colors = {actor_color("npc", index) for index in range(30)}
    assert len(colors) >= 6
    assert all(max(color) - min(color) >= 150 and min(color) < 100 for color in colors)
    assert all(type(channel) is int and 0 <= channel <= 255 for c in colors for channel in c)


@pytest.mark.parametrize("recovers", [False, True])
def test_failed_destroy_is_terminal_even_if_cleanup_retry_recovers(recovers):
    world = World()
    original_spawn = world.try_spawn_actor
    attempts = []

    def spawn(blueprint, transform):
        actor = original_spawn(blueprint, transform)
        original_destroy = actor.destroy

        def destroy():
            attempts.append(blueprint.id)
            if recovers and len(attempts) > 1:
                return original_destroy()
            return False

        actor.destroy = destroy
        return actor

    world.try_spawn_actor = spawn
    with pytest.raises(RuntimeError, match="destroy.*measurement"):
        capture_fleet(CARLA, world, POINT)
    assert len(world.transforms) == 1
    assert len(attempts) >= 2
    assert bool(world.live) is not recovers


@pytest.mark.parametrize("blueprint, category", [
    ("vehicle.tesla.model3", "car"),
    ("vehicle.mercedes.sprinter", "van"),
    ("vehicle.volkswagen.t2", "van"),
    ("vehicle.volkswagen.t2_2021", "van"),
    ("vehicle.carlamotors.carlacola", "truck"),
    ("vehicle.carlamotors.european_hgv", "truck"),
    ("vehicle.carlamotors.firetruck", "truck"),
    ("vehicle.mitsubishi.fusorosa", "bus"),
    ("vehicle.harley-davidson.low_rider", None),
    ("vehicle.unknown.example", None),
])
def test_blueprint_category_comes_from_known_vehicle_identity(blueprint, category):
    from real2sim_carla.demo_fleet import category_for_blueprint

    assert category_for_blueprint(blueprint) == category
