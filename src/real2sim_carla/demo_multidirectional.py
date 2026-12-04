"""Connected inbound-lane planning with measured heterogeneous vehicle bodies.

This module imports no CARLA runtime and creates no client. The caller owns
world validation; temporary measurement actors are owned by the capture helpers.
"""
from __future__ import annotations

import math
import random
from collections import Counter, defaultdict
from dataclasses import dataclass
from itertools import combinations
from types import SimpleNamespace

from real2sim.compatibility import footprint_fits
from real2sim.demo_logic import initial_overlaps, point_at
from real2sim.demo_models import DemoActor, DemoConfig, DemoRoute, DemoScene
from real2sim.models import RoadPoint, TrajectorySample


@dataclass
class _Movement:
    points: list[RoadPoint]
    core: list[RoadPoint]
    prefix: float
    lane_key: str
    approach_id: str
    corridor_points: list[RoadPoint] | None = None
    corridor_lane_keys: list[str] | None = None
    inbound_heading: float = 0


def _capture_corridor(carla, map_, points, provenance=None):
    """Capture only geometrically adjacent, same-direction Driving lanes.

    A large body may occupy two adjacent lanes. Sidewalks, oncoming lanes,
    nearby disconnected roads and separated carriageways never widen this
    corridor. The original nominal route and inbound identity remain intact.
    """
    captured = []
    widened = False
    for p in points:
        wp = map_.get_waypoint(carla.Location(x=p.x,y=p.y,z=p.z))
        low,high = -p.lane_width/2,p.lane_width/2
        if wp is not None:
            if provenance is not None:
                provenance.add(f'lane_{wp.road_id}_{wp.section_id}_{wp.lane_id}')
            visited = {(wp.road_id,wp.section_id,wp.lane_id)}
            for method in ('get_left_lane','get_right_lane'):
                current = wp
                for _ in range(8):
                    neighbor = getattr(current,method,lambda:None)()
                    if neighbor is None:
                        break
                    identity = neighbor.road_id,neighbor.section_id,neighbor.lane_id
                    if identity in visited:
                        break
                    visited.add(identity)
                    a,b = current.transform.location,neighbor.transform.location
                    if (neighbor.lane_type!=carla.LaneType.Driving or
                        identity[:2]!=(wp.road_id,wp.section_id) or
                        abs(math.remainder(neighbor.transform.rotation.yaw-math.degrees(p.yaw),360))>=15 or
                        abs(b.z-p.z)>.5):
                        break
                    distance = math.hypot(b.x-a.x,b.y-a.y)
                    if abs(distance-(current.lane_width+neighbor.lane_width)/2)>.15:
                        break
                    offset = -(b.x-p.x)*math.sin(p.yaw)+(b.y-p.y)*math.cos(p.yaw)
                    low = min(low,offset-neighbor.lane_width/2)
                    high = max(high,offset+neighbor.lane_width/2)
                    if provenance is not None:
                        provenance.add(f'lane_{neighbor.road_id}_{neighbor.section_id}_{neighbor.lane_id}')
                    current = neighbor
        shift = (low+high)/2
        widened |= high-low>p.lane_width+.01
        captured.append(p.model_copy(update={'x':p.x-math.sin(p.yaw)*shift,
            'y':p.y+math.cos(p.yaw)*shift,'lane_width':high-low}))
    return captured if widened else None


def _identity(carla, map_, points, prefix):
    """Query the actual upstream road, never a junction connecting-road ID."""
    if prefix < 4:
        raise ValueError('inbound lane needs at least four metres before junction')
    temporary = DemoRoute(route_id='identity', points=points, conflict_s=prefix, speed_limit_mps=1)
    point = point_at(temporary, prefix-3)
    wp = map_.get_waypoint(carla.Location(x=point.x, y=point.y, z=point.z))
    if wp is None or wp.is_junction:
        raise ValueError('cannot identify a real nonjunction inbound lane')
    lane = f'lane_{wp.road_id}_{wp.section_id}_{wp.lane_id}'
    return lane, wp.transform.rotation.yaw % 360


def _cluster_approaches(movements):
    """Group actual inbound headings by circular proximity, without bin edges."""
    parents = list(range(len(movements)))
    def root(index):
        while parents[index]!=index:
            index=parents[index]
        return index
    for i,j in combinations(range(len(movements)),2):
        if abs(math.remainder(movements[i].inbound_heading-movements[j].inbound_heading,360))<=45:
            parents[root(j)]=root(i)
    groups=defaultdict(list)
    for i,movement in enumerate(movements):
        groups[root(i)].append(movement)
    for group in groups.values():
        angle=math.atan2(sum(math.sin(math.radians(m.inbound_heading)) for m in group),
            sum(math.cos(math.radians(m.inbound_heading)) for m in group))
        name=f'direction_{round(math.degrees(angle)/45)%8}'
        for movement in group:
            movement.approach_id=name


def _primary_sweep(leaders,routes):
    """Cache nominal leader bodies from spawn through the conflict exit."""
    protected=[]
    for leader in leaders:
        route=routes[leader.route_id]
        end=min(route.length,route.conflict_s+leader.vehicle.length)
        count=max(1,math.ceil((end-leader.start_s)/1.5))
        fixed=leader.model_copy(update={'start_s':0.,'route_id':'protected'})
        for index in range(count+1):
            distance=leader.start_s+(end-leader.start_s)*index/count
            point=point_at(route,distance)
            protected.append((fixed,point))
    return protected


def _clear_of_primary_sweep(candidate,routes,protected):
    p=point_at(routes[candidate.route_id],candidate.start_s)
    fixed=candidate.model_copy(update={'start_s':0.,'route_id':'candidate'})
    candidate_route=SimpleNamespace(points=[p],length=0.)
    radius=lambda actor: math.hypot(actor.vehicle.length/2,actor.vehicle.width/2)+math.hypot(
        actor.vehicle.bbox_offset[0],actor.vehicle.bbox_offset[1])+abs(actor.lane_offset)
    candidate_radius=radius(candidate)
    for leader,point in protected:
        if math.hypot(p.x-point.x,p.y-point.y)>candidate_radius+radius(leader):
            continue
        scene=SimpleNamespace(actors=[fixed,leader],routes={'candidate':candidate_route,
            'protected':SimpleNamespace(points=[point],length=0.)})
        if initial_overlaps(scene):
            return False
    return True


def _fits(route, s, vehicle, lane_offset=0):
    margin = vehicle.length/2+abs(vehicle.bbox_offset[0])+.5
    if s < margin or s+margin > route.length:
        return False
    p = point_at(route,s)
    corridor = route.corridor_points
    if corridor is None and vehicle.width+2*abs(vehicle.bbox_offset[1]+lane_offset) > p.lane_width:
        return False
    sample = TrajectorySample(t=0,x=p.x-math.sin(p.yaw)*lane_offset,
        y=p.y+math.cos(p.yaw)*lane_offset,z=p.z+vehicle.origin_height,yaw=p.yaw,speed=0)
    return footprint_fits(sample,vehicle,SimpleNamespace(points=corridor or route.points))


def _offsets(route,s,vehicle):
    yield 0.
    if route.corridor_points and 0<=s<=route.length:
        p = point_at(route,s)
        if vehicle.width+2*abs(vehicle.bbox_offset[1]) <= p.lane_width:
            return
        c = min(route.corridor_points,key=lambda c:math.hypot(c.x-p.x,c.y-p.y))
        shift = -(c.x-p.x)*math.sin(p.yaw)+(c.y-p.y)*math.cos(p.yaw)-vehicle.bbox_offset[1]
        if abs(shift)>.01:
            yield shift


def _pack(map_name,jid,config,movements,pair,crossing,limits,fleet,rng):
    from .demo_fleet import actor_color, vehicle_mix
    first,second = pair
    location,first_s,second_s = crossing
    routes = {}
    for index,m in enumerate(movements):
        rid = f'approach_{index}'
        conflict = first_s if index==first else second_s if index==second else m.prefix
        routes[rid] = DemoRoute(route_id=rid,points=m.points,conflict_s=conflict,
            speed_limit_mps=limits[index],lane_key=m.lane_key,approach_id=m.approach_id,
            corridor_points=m.corridor_points,corridor_lane_keys=m.corridor_lane_keys)
    cars = [f for f in fleet if f.category=='car' and f.color_supported]
    if not cars:
        raise ValueError('recolorable car capacity unavailable')
    speeds = [rng.uniform(5.5,7), max(rng.uniform(12,16),limits[second]*1.2)]
    if speeds[1] > 35:
        raise ValueError('real speed limit exceeds supported intrusion speed')
    # Both leaders start from rest. Align their nominal ETAs and compensate
    # the slower leader for the faster car's longer acceleration time.
    follower_space=max(f.vehicle.length+2*abs(f.vehicle.bbox_offset[0]) for f in cars)
    ego_space=max(f.vehicle.length/2+abs(f.vehicle.bbox_offset[0]) for f in cars)
    ego_space+=2*(follower_space+2.5)+1
    eta = min(10.,(first_s-ego_space)/speeds[0],(second_s-8)/speeds[1])
    if eta < 3:
        raise ValueError('insufficient upstream capacity for crossing approach time')
    launch = max(0.,10.-eta)
    actors = []
    counts = Counter()
    tails = {i:m.prefix-8 for i,m in enumerate(movements)}
    previous = {}
    protected=[]
    def add(index,entry,role,s,speed,activation,lane_offset=0):
        vehicle = entry.vehicle
        route = routes[f'approach_{index}']
        if not _fits(route,s,vehicle,lane_offset):
            return False
        if index in previous:
            leader = next(a for a in actors if a.role==previous[index])
            speed = min(speed,leader.target_speed)
            activation = max(activation,leader.activation_time)
        actor = DemoActor(role=role,route_id=route.route_id,start_s=s,target_speed=speed,
            activation_time=activation,reaction_delay=rng.uniform(.6,1.8),
            predecessor=previous.get(index),vehicle=vehicle,vehicle_category=entry.category,
            color=actor_color(role,len(actors)),lane_offset=lane_offset)
        if initial_overlaps(SimpleNamespace(actors=actors+[actor],routes=routes)):
            return False
        if protected and not _clear_of_primary_sweep(actor,routes,protected):
            return False
        actors.append(actor)
        counts[index]+=1
        tails[index]=s+vehicle.bbox_offset[0]-vehicle.length/2-2.5
        previous[index]=role
        return True
    for leader,(index,conflict) in enumerate(((first,first_s),(second,second_s))):
        choices = list(cars)
        rng.shuffle(choices)
        if not any(add(index,entry,('ego','intruder')[leader],conflict-speeds[leader]*eta,
            speeds[leader],launch+(max(0.,(speeds[1]-speeds[0])/6) if leader==0 else 0)) for entry in choices):
            raise ValueError('crossing leader footprint does not fit')
    protected=_primary_sweep(actors,routes)
    # Reserve the physical braking chain before long background bodies consume
    # upstream capacity. Both immediate followers are measured cars and cruise
    # with the ego, so a long nominal ETA cannot grow their bumper gaps.
    ego=actors[0]
    follower_car=next(f for f in cars if f.vehicle.blueprint==ego.vehicle.blueprint)
    for number in range(2):
        v=follower_car.vehicle
        s=tails[first]-v.bbox_offset[0]-v.length/2
        if not add(first,follower_car,f'traffic_ego_{number+1}',s,speeds[0],ego.activation_time):
            raise ValueError('insufficient measured capacity for two ego car followers')
    categories = vehicle_mix(config.vehicle_count-2,rng)[2:]
    # Place long bodies before short ones; alternate blueprints and lanes are
    # tried before declaring capacity failure. A small car cannot consume the
    # only remaining location that accommodates a bus.
    categories.sort(key=lambda category:max(f.vehicle.length for f in fleet if f.category==category),reverse=True)
    for number,category in enumerate(categories):
        entries = [f for f in fleet if f.category==category and f.color_supported]
        rng.shuffle(entries)
        order = list(range(len(movements)))
        rng.shuffle(order)
        order.sort(key=lambda i:(category in {'bus','truck'} and i in pair,counts[i],-tails[i]))
        placed = False
        # Try every lane at its current queue tail before leaving an unused
        # gap. A long body may straddle a bend there yet fit on the straight
        # connected approach a few metres farther upstream.
        steps = math.ceil(max(tails.values())/1.5)+1
        for step in range(steps):
            for index in order:
                if counts[index]>=config.vehicle_count//2:
                    continue
                for entry in entries:
                    v = entry.vehicle
                    s = tails[index]-v.bbox_offset[0]-v.length/2-step*1.5
                    speed = rng.uniform(4,5.5) if category in {'bus','truck'} else rng.uniform(5,6)
                    # Followers of the ego remain at or below its cruise speed.
                    speed = min(speed,speeds[0])
                    activation = launch if index in pair else 12+index*.7+counts[index]*.5
                    for offset in _offsets(routes[f'approach_{index}'],s,v):
                        if add(index,entry,f'traffic_{number}',s,speed,activation,offset):
                            placed = True
                            break
                    if placed:
                        break
                if placed:
                    break
            if placed:
                break
        if not placed:
            raise ValueError(f'insufficient measured footprint capacity for {category}')
    active = {i for i,n in counts.items() if n}
    if len(active)<4 or len({movements[i].approach_id for i in active})<3:
        raise ValueError('insufficient active inbound lane/direction capacity')
    scene = DemoScene(map_name=map_name,junction_id=jid,config=config,routes=routes,
        actors=actors,conflict_location=location)
    if initial_overlaps(scene):
        raise ValueError('initial measured vehicle footprints overlap')
    return scene


def prepare_multidirectional_scene(carla,world,config:DemoConfig,junction_id:int|None=None)->DemoScene:
    """Prepare exactly the requested traffic, or explicitly reject the layout."""
    from .demo_scene import _sample_route, _crossing, _measure
    from .demo_fleet import capture_fleet
    if config.traffic_layout!='multidirectional' or not 20<=config.vehicle_count<=30:
        raise ValueError('multidirectional layout requires 20..30 vehicles')
    map_ = world.get_map()
    junctions = {}
    for wp in map_.generate_waypoints(2.):
        if wp.is_junction:
            junction = wp.get_junction()
            if junction_id is None or junction.id==junction_id:
                junctions[junction.id]=junction
    rng = random.Random(config.seed)
    candidates = sorted(junctions)
    rng.shuffle(candidates)
    failures = Counter()
    fleet = None
    measured = {}
    for jid in candidates:
        by_lane = defaultdict(list)
        seen = set()
        for entry,exit_wp in junctions[jid].get_waypoints(carla.LaneType.Driving):
            try:
                points,core,prefix = _sample_route(entry,exit_wp)
                lane,heading = _identity(carla,map_,points,prefix)
                key = tuple((round(p.x,3),round(p.y,3),round(p.z,3)) for p in points)
                if key not in seen:
                    by_lane[lane].append(_Movement(points,core,prefix,lane,'',inbound_heading=heading))
                    seen.add(key)
            except ValueError as exc:
                failures[str(exc)]+=1
        all_movements=[m for group in by_lane.values() for m in group]
        _cluster_approaches(all_movements)
        if len(by_lane)<4 or len({m.approach_id for m in all_movements})<3:
            failures['need four distinct inbound lanes and three approach directions']+=1
            continue
        # Prefer long real approaches; keep alternative connected movements
        # from an entry lane available for subsequent attempts.
        for group in by_lane.values():
            group.sort(key=lambda m:-m.prefix)
        lanes = sorted(by_lane,key=lambda lane:-by_lane[lane][0].prefix)[:8]
        for variant in range(max(len(by_lane[lane]) for lane in lanes)):
            movements = [by_lane[lane][variant % len(by_lane[lane])] for lane in lanes]
            for movement in movements:
                if movement.corridor_points is None:
                    provenance = set()
                    movement.corridor_points=_capture_corridor(carla,map_,movement.points,provenance)
                    movement.corridor_lane_keys=sorted(provenance) if movement.corridor_points else None
            pairs = []
            for first,second in combinations(range(len(movements)),2):
                a,b = movements[first],movements[second]
                if a.approach_id==b.approach_id:
                    continue
                cross = _crossing(a.core,b.core)
                if cross:
                    loc,s1,s2 = cross
                    pairs.append(((first,second),(loc,s1+a.prefix,s2+b.prefix)))
                    pairs.append(((second,first),(loc,s2+b.prefix,s1+a.prefix)))
            pairs.sort(key=lambda item:-min(item[1][1:]))
            for pair,cross in pairs:
                try:
                    limits=[]
                    for m in movements:
                        key=tuple((p.x,p.y,p.z) for p in m.points)
                        if key not in measured:
                            try:
                                measured[key]=_measure(carla,world,m.points)
                            except ValueError as exc:
                                measured[key]=exc
                        if isinstance(measured[key],ValueError):
                            raise measured[key]
                        limits.append(measured[key][1])
                    if fleet is None:
                        fleet=capture_fleet(carla,world,movements[pair[0]].points[10])
                        if {f.category for f in fleet if f.color_supported}!={'car','van','truck','bus'}:
                            raise ValueError('recolorable measured fleet requires car, van, truck and bus')
                    for _ in range(3):
                        try:
                            return _pack(map_.name,jid,config,movements,pair,cross,limits,fleet,rng)
                        except ValueError as exc:
                            failures[str(exc)]+=1
                except ValueError as exc:
                    failures[str(exc)]+=1
    summary='; '.join(f'{reason} ({n})' for reason,n in failures.most_common(8))
    raise ValueError('No suitable multidirectional crossing layout: '+(summary or 'no connected crossing capacity'))
