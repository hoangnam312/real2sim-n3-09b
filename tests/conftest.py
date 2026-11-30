import pytest


@pytest.fixture
def road_dict():
    # Synthetic straight CARLA-coordinate lane. NOT a captured runtime profile.
    return {
        "schema_version": 1,
        "profile_id": "synthetic-straight",
        "map_name": "Town01",
        "carla_version": "0.9.16",
        "captured": False,
        "points": [
            {"x": float(x), "y": 0.0, "z": 0.0, "yaw": 0.0, "lane_width": 4.0}
            for x in range(0, 101)
        ],
        "vehicles": {
            role: {
                "blueprint": "vehicle.tesla.model3",
                "length": 4.8,
                "width": 1.9,
                "height": 1.5,
                "bbox_offset": [0.1, 0.0, 0.75],
                "origin_height": 0.05,
            }
            for role in ("ego", "lead")
        },
    }
