from types import SimpleNamespace

import pytest


class Waypoint:
    def __init__(self, x=0.0, junction_at=1000.0, branch_at=1000.0):
        self.x = x
        self.junction_at, self.branch_at = junction_at, branch_at
        self.is_junction = x >= junction_at
        self.road_id, self.lane_id = 1, -1
        self.lane_width = 4.0
        self.transform = SimpleNamespace(location=SimpleNamespace(x=x, y=0.0, z=0.0),
                                         rotation=SimpleNamespace(yaw=0.0, pitch=0.0, roll=0.0))

    def next(self, step):
        wp = Waypoint(self.x + step, self.junction_at, self.branch_at)
        return [wp, wp] if self.x >= self.branch_at else [wp]


def test_capture_samples_forward_lane_without_carla_import():
    from real2sim_carla.road_capture import sample_lane

    points = sample_lane(Waypoint(), length=75.0)
    assert len(points) == 151
    assert points[0].x == 0.0
    assert points[-1].x == 75.0


@pytest.mark.parametrize("waypoint", [Waypoint(junction_at=20), Waypoint(branch_at=20)])
def test_capture_rejects_junction_or_ambiguous_branch(waypoint):
    from real2sim_carla.road_capture import sample_lane

    with pytest.raises(ValueError):
        sample_lane(waypoint, length=75.0)


def test_capture_rejects_nonfinite_or_too_short_length():
    from real2sim_carla.road_capture import sample_lane

    for length in (float("nan"), float("inf"), -1.0, 10.0):
        with pytest.raises(ValueError):
            sample_lane(Waypoint(), length=length)


class InclinedWaypoint(Waypoint):
    def __init__(self, pitch, roll, x=0.0):
        super().__init__(x=x)
        self.pitch, self.roll = pitch, roll
        self.transform.rotation.pitch = pitch
        self.transform.rotation.roll = roll

    def next(self, step):
        return [InclinedWaypoint(self.pitch, self.roll, self.x + step)]


@pytest.mark.parametrize("pitch,roll", [
    (360.0, 0.0), (0.0, 360.0), (359.0, -359.0),
    (355.0, 365.0), (-365.0, -355.0),
])
def test_capture_accepts_wrapped_nearly_level_angles(pitch, roll):
    from real2sim_carla.road_capture import sample_lane

    points = sample_lane(InclinedWaypoint(pitch, roll), length=65.0)
    assert len(points) == 131
    assert points[-1].x == 65.0


@pytest.mark.parametrize("angle", [6.0, -6.0, 354.0, 366.0, float("nan"), float("inf")])
@pytest.mark.parametrize("axis", ["pitch", "roll"])
def test_capture_rejects_real_inclination_or_nonfinite_angle(angle, axis):
    from real2sim_carla.road_capture import sample_lane

    angles = {"pitch": 0.0, "roll": 0.0}
    angles[axis] = angle
    waypoint = InclinedWaypoint(**angles)
    with pytest.raises(ValueError, match="nearly level"):
        sample_lane(waypoint, length=65.0)


class CaptureMap:
    def __init__(self):
        self.scans = []

    def get_spawn_points(self):
        return [SimpleNamespace(location=0.0), SimpleNamespace(location=10.0)]

    def get_waypoint(self, location):
        return Waypoint(x=location)

    def generate_waypoints(self, distance):
        self.scans.append(distance)
        return [Waypoint(x=20.0)]


def test_automatic_capture_scans_lanes_only_after_spawn_points():
    from real2sim_carla.road_capture import capture_candidates

    road_map = CaptureMap()
    candidates = capture_candidates(road_map, "auto")
    assert next(candidates)[0] == "spawn 0"
    assert next(candidates)[0] == "spawn 1"
    assert road_map.scans == []
    label, waypoint = next(candidates)
    assert (label, waypoint.x) == ("waypoint 0", 20.0)
    assert road_map.scans == [5.0]
    assert list(candidates) == []


def test_explicit_spawn_selection_never_scans_other_positions():
    from real2sim_carla.road_capture import capture_candidates

    road_map = CaptureMap()
    candidates = list(capture_candidates(road_map, "1"))
    assert [(label, wp.x) for label, wp in candidates] == [("spawn 1", 10.0)]
    assert road_map.scans == []


@pytest.mark.parametrize("index", ["-1", "2"])
def test_explicit_spawn_selection_rejects_out_of_range_index(index):
    from real2sim_carla.road_capture import capture_candidates

    road_map = CaptureMap()
    with pytest.raises(ValueError, match="spawn-index"):
        list(capture_candidates(road_map, index))
    assert road_map.scans == []
