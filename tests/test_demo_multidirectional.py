"""Exercise real traversal and packing over an offline CARLA waypoint graph."""
import math
from collections import Counter
from types import SimpleNamespace as NS

import pytest

from real2sim.demo_models import DemoConfig
from real2sim.demo_logic import initial_overlaps
from real2sim.models import VehicleSpec
from real2sim.models import RoadPoint
from real2sim_carla import demo_scene


def graph_world(monkeypatch, approach=180, directions=(0, 0, 1, 2, 3), bad_bus=False):
    from real2sim_carla import demo_fleet
    routes = []
    class Waypoint:
        def next(self, distance):
            return [self.route[self.index+1]] if self.index+1 in self.route else []
        def previous(self, distance):
            return [self.route[self.index-1]] if self.index-1 in self.route else []
        def get_junction(self):
            return junction
    for number, heading in enumerate(directions):
        route = {}
        yaw = heading*math.pi/2
        lateral = 2 + (4 if number == 1 and heading == 0 else 0)
        for index in range(-approach, 81):
            wp = Waypoint()
            wp.route, wp.index, wp.id, wp.s = route, index, (number,index), 1000+index
            wp.road_id = 100+number if -10 <= index <= 10 else number+1
            wp.lane_id, wp.section_id = -1, 0
            wp.is_junction, wp.lane_width = -10 <= index <= 10, 3.8
            wp.transform = NS(location=NS(x=index*math.cos(yaw)-lateral*math.sin(yaw),
                y=index*math.sin(yaw)+lateral*math.cos(yaw), z=0),
                rotation=NS(yaw=heading*90,pitch=0,roll=0))
            route[index] = wp
        routes.append(route)
    junction = NS(id=17, get_waypoints=lambda _: [(r[-10], r[10]) for r in routes])
    queries = []
    def waypoint(location):
        wp = min((w for r in routes for w in r.values()), key=lambda w:
            math.hypot(w.transform.location.x-location.x,w.transform.location.y-location.y))
        queries.append(wp)
        return wp
    map_ = NS(name='Town10_fixture', generate_waypoints=lambda _: [r[0] for r in routes], get_waypoint=waypoint)
    carla = NS(LaneType=NS(Driving=1), Location=lambda **kw:NS(**kw))
    world = NS(get_map=lambda:map_)
    fleet = []
    for i,(category,length,width) in enumerate([('car',4.5,1.8),('car',4.9,1.9),('van',6,2),('truck',9,2.3),('bus',13,2.4)]):
        fleet.append(demo_fleet.FleetVehicle(category=category, vehicle=VehicleSpec(
            blueprint='vehicle.fake.'+str(i), length=length, width=20 if bad_bus and category=='bus' else width,
            height=2, bbox_offset=(1.5 if category=='bus' else .2,0,1), origin_height=.3)))
    monkeypatch.setattr(demo_fleet, 'capture_fleet', lambda *_: fleet)
    measurements = []
    def measure(carla,world,points):
        measurements.append(points)
        return fleet[0].vehicle, 8.33
    monkeypatch.setattr(demo_scene, '_measure', measure)
    return carla,world,routes,queries,measurements


@pytest.mark.parametrize('count',[20,30])
def test_real_graph_packs_measured_heterogeneous_traffic(monkeypatch,count):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,_,queries,measurements = graph_world(monkeypatch)
    config = DemoConfig(seed=42,vehicle_count=count,traffic_layout='multidirectional')
    scene = prepare_multidirectional_scene(carla,world,config)
    counts = Counter(scene.routes[a.route_id].lane_key for a in scene.actors)
    assert len(scene.actors)==count and len(counts)>=4 and max(counts.values())<=count//2
    assert len({r.approach_id for r in scene.routes.values()})>=3
    assert {a.vehicle_category for a in scene.actors}=={'car','van','truck','bus'}
    assert len({a.color for a in scene.actors})>=6
    assert initial_overlaps(scene)==[]
    assert queries and any(not w.is_junction for w in queries)
    assert all(r.lane_key in {f'lane_{i}_0_-1' for i in range(1,6)} for r in scene.routes.values())
    assert len(measurements)<=len(scene.routes)
    actors = {a.role:a for a in scene.actors}
    ego_followers=[a for a in scene.actors if a.route_id==actors['ego'].route_id and a.role!='ego']
    assert len(ego_followers)>=2
    assert all(a.vehicle_category=='car' for a in sorted(ego_followers,key=lambda a:-a.start_s)[:2])
    assert all(a.vehicle.blueprint==actors['ego'].vehicle.blueprint
               for a in sorted(ego_followers,key=lambda a:-a.start_s)[:2])
    assert actors['intruder'].target_speed > scene.routes[actors['intruder'].route_id].speed_limit_mps
    assert all(a.vehicle.length==13 for a in scene.actors if a.vehicle_category=='bus')
    for actor in scene.actors:
        if actor.predecessor:
            predecessor = actors[actor.predecessor]
            assert actor.activation_time>=predecessor.activation_time
            assert actor.target_speed<=predecessor.target_speed
    assert scene.model_dump()==prepare_multidirectional_scene(carla,world,config).model_dump()


def test_rejects_too_few_distinct_inbound_lanes(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,routes,_,_ = graph_world(monkeypatch,directions=(0,1,2))
    junction = routes[0][0].get_junction()
    original = junction.get_waypoints(1)
    junction.get_waypoints = lambda _: original+original  # duplicate movements cannot count as lanes
    with pytest.raises(ValueError,match='lane|direction'):
        prepare_multidirectional_scene(carla,world,DemoConfig(seed=1,traffic_layout='multidirectional'))


@pytest.mark.parametrize('options',[{'approach':25},{'bad_bus':True}])
def test_rejects_insufficient_measured_capacity(monkeypatch,options):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,_,_,_ = graph_world(monkeypatch,**options)
    with pytest.raises(ValueError,match='capacity|footprint|fit'):
        prepare_multidirectional_scene(carla,world,DemoConfig(seed=4,vehicle_count=30,traffic_layout='multidirectional'))


def test_short_crossing_lane_can_be_ego_while_intruder_uses_long_lane(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,routes,_,_ = graph_world(monkeypatch,directions=(0,0,1,2))
    for index in list(routes[2]):
        if index < -45:
            del routes[2][index]
    scene = prepare_multidirectional_scene(carla,world,DemoConfig(seed=42,traffic_layout='multidirectional'))
    ego = next(a for a in scene.actors if a.role=='ego')
    intruder=next(a for a in scene.actors if a.role=='intruder')
    # Activation staging can now make either orientation feasible. Preserve
    # the behavioral gate instead of pinning an arbitrary direction label.
    assert scene.routes[ego.route_id].approach_id != scene.routes[intruder.route_id].approach_id
    assert len([a for a in scene.actors if a.route_id==ego.route_id])>=3
    assert all(a.start_s>=0 for a in scene.actors)


def test_failed_route_measurement_is_cached_across_crossing_attempts(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,_,_,_ = graph_world(monkeypatch)
    calls = []
    def fail(*args):
        calls.append(args[-1])
        raise ValueError('invalid speed-limit evidence')
    monkeypatch.setattr(demo_scene,'_measure',fail)
    with pytest.raises(ValueError,match='speed-limit'):
        prepare_multidirectional_scene(carla,world,DemoConfig(seed=42,traffic_layout='multidirectional'))
    assert len(calls)==1


def test_long_bodies_search_upstream_when_front_position_does_not_fit(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    from real2sim.demo_logic import point_at
    carla,world,routes,_,_ = graph_world(monkeypatch,approach=300)
    # A narrowing just before the junction fits cars, but long/wide bodies
    # must be staged farther back in the same connected inbound lane.
    for route in routes:
        for index,wp in route.items():
            if index > -230:
                wp.lane_width = 2.15
    scene = prepare_multidirectional_scene(carla,world,DemoConfig(seed=42,vehicle_count=30,traffic_layout='multidirectional'))
    for actor in scene.actors:
        if actor.vehicle_category=='bus':
            assert point_at(scene.routes[actor.route_id],actor.start_s).lane_width==3.8
    assert initial_overlaps(scene)==[]


@pytest.mark.parametrize('neighbor_heading,driving,expected_width',[(0,True,7),(180,True,None),(0,False,None)])
def test_corridor_uses_only_actual_adjacent_same_direction_driving_lane(neighbor_heading,driving,expected_width):
    from real2sim_carla.demo_multidirectional import _capture_corridor
    carla = NS(Location=lambda **kw:NS(**kw),LaneType=NS(Driving=1))
    points = [RoadPoint(x=x,y=0,z=0,yaw=0,lane_width=3.5) for x in range(3)]
    def get_waypoint(location):
        primary = NS(road_id=1,section_id=0,lane_id=-1,lane_type=1,lane_width=3.5,
            transform=NS(location=NS(x=location.x,y=0,z=0),rotation=NS(yaw=0)))
        neighbor = NS(road_id=1,section_id=0,lane_id=-2,lane_type=1 if driving else 2,lane_width=3.5,
            transform=NS(location=NS(x=location.x,y=3.5,z=0),rotation=NS(yaw=neighbor_heading)))
        primary.get_left_lane=lambda:None
        primary.get_right_lane=lambda:neighbor
        neighbor.get_left_lane=lambda:primary
        neighbor.get_right_lane=lambda:None
        return primary
    corridor = _capture_corridor(carla,NS(get_waypoint=get_waypoint),points)
    if expected_width is None:
        assert corridor is None
    else:
        assert all(p.lane_width==expected_width and p.y==1.75 for p in corridor)


def test_wide_bus_uses_proven_adjacent_corridor_with_recorded_offset(monkeypatch):
    from real2sim_carla import demo_fleet
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene,_fits
    carla,world,routes,_,_ = graph_world(monkeypatch)
    fleet = demo_fleet.capture_fleet(carla,world,None)
    fleet = [demo_fleet.FleetVehicle(category=f.category,vehicle=f.vehicle.model_copy(update={
        'width':3.944,'length':10.273,'bbox_offset':(-.445,-.121,1)})) if f.category=='bus' else f for f in fleet]
    monkeypatch.setattr(demo_fleet,'capture_fleet',lambda *_:fleet)
    for number,route in enumerate(routes):
        for index,wp in route.items():
            wp.lane_width=3.5
            wp.lane_type=1
            if number==1:
                wp.transform.location.y-=.5
                if not wp.is_junction:
                    wp.road_id=routes[0][index].road_id
                    wp.lane_id=-2
            wp.get_left_lane=lambda:None
            wp.get_right_lane=lambda:None
            if number in (0,1):
                other=routes[1-number][index]
                if number==0:
                    wp.get_right_lane=lambda other=other:other
                else:
                    wp.get_left_lane=lambda other=other:other
    scene=prepare_multidirectional_scene(carla,world,DemoConfig(seed=42,vehicle_count=30,traffic_layout='multidirectional'))
    buses=[a for a in scene.actors if a.vehicle_category=='bus']
    assert buses and all(abs(a.lane_offset)>1 for a in buses)
    assert all(_fits(scene.routes[a.route_id],a.start_s,a.vehicle,a.lane_offset) for a in scene.actors)
    assert all(scene.routes[a.route_id].corridor_lane_keys for a in buses)
    assert initial_overlaps(scene)==[]


def test_normal_car_cannot_shift_into_adjacent_lane_to_avoid_blocked_slot():
    from real2sim.demo_models import DemoRoute
    from real2sim_carla.demo_multidirectional import _offsets
    points=[RoadPoint(x=x,y=0,z=0,yaw=0,lane_width=3.5) for x in (0,10,20)]
    corridor=[p.model_copy(update={'y':1.75,'lane_width':7}) for p in points]
    route=DemoRoute(route_id='lane',points=points,conflict_s=10,speed_limit_mps=8,
        corridor_points=corridor)
    car=VehicleSpec(blueprint='vehicle.fake.car',length=4.5,width=1.8,height=1.5,bbox_offset=(0,0,0))
    assert list(_offsets(route,10,car))==[0.]


def test_background_bus_cannot_block_primary_eighteen_metres_after_spawn():
    from real2sim.demo_models import DemoActor,DemoRoute
    from real2sim_carla.demo_multidirectional import _primary_sweep,_clear_of_primary_sweep
    points=[RoadPoint(x=x,y=0,z=0,yaw=0,lane_width=7) for x in (0,100)]
    route=DemoRoute(route_id='primary',points=points,conflict_s=72,speed_limit_mps=8)
    car=VehicleSpec(blueprint='vehicle.fake.car',length=4.5,width=1.8,height=1.5,bbox_offset=(0,0,0))
    bus=car.model_copy(update={'length':10.273,'width':3.944})
    leader=DemoActor(role='intruder',route_id='primary',start_s=10,target_speed=14,
        activation_time=0,reaction_delay=1,vehicle=car)
    blocker=DemoActor(role='traffic',route_id='primary',start_s=28,target_speed=4,
        activation_time=20,reaction_delay=1,vehicle=bus,lane_offset=1)
    routes={'primary':route}
    assert not initial_overlaps(NS(actors=[leader,blocker],routes=routes))
    protected=_primary_sweep([leader],routes)
    assert not _clear_of_primary_sweep(blocker,routes,protected)
    assert _clear_of_primary_sweep(blocker.model_copy(update={'start_s':2}),routes,protected)


def test_near_parallel_inbound_headings_do_not_inflate_approach_count(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    carla,world,routes,_,_=graph_world(monkeypatch,directions=(0,0,2,2))
    for number,(route,heading) in enumerate(zip(routes,(22.4,22.6,202.4,202.6))):
        for wp in route.values():
            wp.transform.rotation.yaw=heading
            if number==3:
                wp.transform.location.y-=4
    with pytest.raises(ValueError,match='three approach'):
        prepare_multidirectional_scene(carla,world,DemoConfig(seed=42,traffic_layout='multidirectional'))


def test_primary_followers_use_ego_blueprint_instead_of_smallest_car(monkeypatch):
    from real2sim_carla.demo_multidirectional import prepare_multidirectional_scene
    from real2sim_carla import demo_fleet
    carla,world,_,_,_=graph_world(monkeypatch)
    fleet=demo_fleet.capture_fleet(carla,world,None)
    # Force the shuffled leader to be the compact model; the globally shortest
    # model must not be selected independently for the two physical followers.
    cars=[f for f in fleet if f.category=='car']
    cars[0].vehicle.length=5.5
    for seed in range(3):
        scene=prepare_multidirectional_scene(carla,world,DemoConfig(seed=seed,traffic_layout='multidirectional'))
        actors={a.role:a for a in scene.actors}
        assert all(actors[f'traffic_ego_{i}'].vehicle.blueprint==actors['ego'].vehicle.blueprint
                   for i in (1,2))
