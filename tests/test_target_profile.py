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
