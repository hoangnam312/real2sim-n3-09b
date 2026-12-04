from types import SimpleNamespace

from test_demo_logic import scene_fixture, state
from real2sim.demo_logic import DemoPolicy, initial_overlaps
from real2sim.models import RoadPoint


def test_initial_overlap_includes_actual_lateral_control_offset():
    scene = scene_fixture()
    scene.actors[1].start_s = scene.actors[0].start_s
    scene.actors[1].lane_offset = 3
    assert initial_overlaps(scene) == []
    scene.actors[1].lane_offset = .5
    assert initial_overlaps(scene) == [("ego", "follower")]


def test_npc_receives_physical_lane_offset_without_repositioning_waypoints():
    from real2sim_carla.demo_runtime import bind_controllers
    scene = scene_fixture()
    scene.actors[0].lane_offset = .5
    scene = SimpleNamespace(actors=[scene.actors[0]], routes=scene.routes)
    class Control:
        def update_target_speed(self, value):
            pass
        def update_waypoints(self, points):
            self.points = points
        def update_offset(self, value):
            self.offset = value
    control = Control()
    actor = SimpleNamespace(id=1)
    carla = SimpleNamespace(Transform=lambda loc, rot: (loc,rot),
                            Location=lambda **kw: kw, Rotation=lambda **kw: kw)
    bind_controllers(scene, {"ego":actor}, {1:control}, carla)
    assert control.offset == .5
    assert all(p[0]["y"] == 0 for p in control.points)


def test_wide_vehicle_brakes_before_actual_drivable_corridor_narrows():
    scene = scene_fixture()
    route = scene.routes["main"]
    route.corridor_points = [
        RoadPoint(x=x,y=y,z=0,yaw=0,lane_width=width)
        for x,y,width in [(-100,1.75,7),(-10,1.75,7),(0,0,3.5),(100,0,3.5)]]
    scene.actors[0].vehicle = scene.actors[0].vehicle.model_copy(update={"width":3.94})
    scene.actors[0].lane_offset = .5
    policy = DemoPolicy(scene)
    assert policy.step(10, {"ego":state("ego",10,-8,.5,4)}, [])["ego"] == 0
    assert policy.events[-1]["reason"] == "route_boundary"
