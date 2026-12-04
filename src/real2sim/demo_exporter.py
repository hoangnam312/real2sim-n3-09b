"""OpenSCENARIO setup and horizon artifacts for the physical intersection demo.

The runtime binds source routes and owns all moving target speeds through
ScenarioRunner's physical NPC controller; no XML action replays actor poses.
"""
from __future__ import annotations

import math

from lxml import etree

from .demo_logic import point_at
from .demo_models import DemoScene
from .exporter import _node, _position, _speed, _trigger, validate_xml


def export_demo_xml(scene: DemoScene) -> bytes:
    """Export deterministic, schema-validated XML for the prepared scene."""
    scene = DemoScene.model_validate(scene.model_dump())
    root = etree.Element("OpenSCENARIO")
    # The CARLA: prefix selects CARLA's left-handed coordinates in ScenarioRunner.
    _node(root, "FileHeader", revMajor=1, revMinor=0, date="2026-12-04T00:00:00",
          description=f"CARLA:Real2Sim intersection demo seed={scene.config.seed}",
          author="Real2Sim N3-09B")
    _node(root, "ParameterDeclarations")
    _node(root, "CatalogLocations")
    # SR compares LogicFile directly with world.map.name.split('/')[-1]. A
    # full asset path triggers its reload loop; scene.json retains full identity.
    _node(_node(root, "RoadNetwork"), "LogicFile", filepath=scene.map_name.split("/")[-1])
    entities = _node(root, "Entities")
    for actor in scene.actors:
        spec = actor.vehicle
        vehicle = _node(_node(entities, "ScenarioObject", name=actor.role), "Vehicle",
                        name=spec.blueprint, vehicleCategory=actor.vehicle_category)
        box = _node(vehicle, "BoundingBox")
        _node(box, "Center", x=spec.bbox_offset[0], y=spec.bbox_offset[1], z=spec.bbox_offset[2])
        _node(box, "Dimensions", width=spec.width, length=spec.length, height=spec.height)
        _node(vehicle, "Performance", maxSpeed=max(30, actor.target_speed),
              maxAcceleration=6, maxDeceleration=10)
        axles = _node(vehicle, "Axles")
        for name, position in (("FrontAxle", 1.4), ("RearAxle", -1.4)):
            _node(axles, name, maxSteering=0.5 if name == "FrontAxle" else 0,
                  wheelDiameter=0.6, trackWidth=1.6, positionX=position, positionZ=0.3)
        properties = _node(vehicle, "Properties")
        _node(properties, "Property", name="type",
              value="ego_vehicle" if actor.role == "ego" else "simulation")
        color = ",".join(str(component) for component in actor.color) if actor.color is not None else {
            "ego": "0,90,255", "intruder": "255,30,30",
        }.get(actor.role, "180,180,180")
        _node(properties, "Property", name="color", value=color)

    storyboard = _node(root, "Storyboard")
    init = _node(_node(storyboard, "Init"), "Actions")
    for actor in scene.actors:
        private = _node(init, "Private", entityRef=actor.role)
        start = point_at(scene.routes[actor.route_id], actor.start_s)
        if actor.lane_offset:
            start = start.model_copy(update={
                "x": start.x - math.sin(start.yaw) * actor.lane_offset,
                "y": start.y + math.cos(start.yaw) * actor.lane_offset,
            })
        _position(_node(_node(private, "PrivateAction"), "TeleportAction"),
                  start.model_copy(update={"z": start.z + actor.vehicle.origin_height}))
        controller = _node(_node(private, "PrivateAction"), "ControllerAction")
        properties = _node(_node(_node(controller, "AssignControllerAction"), "Controller",
                                 name=f"{actor.role}_controller"), "Properties")
        _node(properties, "Property", name="module", value="npc_vehicle_control")
        override = _node(controller, "OverrideControllerValueAction")
        for name in ("Throttle", "Brake", "Clutch", "ParkingBrake", "SteeringWheel"):
            _node(override, name, value=0, active="false")
        _node(override, "Gear", number=0, active="false")
        # ScenarioRunner only calls set_init_speed for strictly positive init
        # speeds. Zero leaves the NPC controller's velocity-forcing flag unset.
        _speed(_node(private, "PrivateAction"), 0)

    act = _node(_node(storyboard, "Story", name="IntersectionDemo"), "Act", name="DemoAct")
    for actor in scene.actors:
        group = _node(act, "ManeuverGroup", name=f"{actor.role}_group", maximumExecutionCount=1)
        _node(_node(group, "Actors", selectTriggeringEntities="false"), "EntityRef", entityRef=actor.role)
        maneuver = _node(group, "Maneuver", name=f"{actor.role}_maneuver")
        # v0.9.16 ChangeActorWaypoints calls len(times) even when the route
        # parser passes None. Runtime binds scene.json routes directly through
        # ActorControl.update_waypoints; keep routing atomics out of this tree.
        # A pending event holds the Act through the observation horizon.
        horizon = _node(maneuver, "Event", name=f"{actor.role}_observation_horizon",
                        priority="parallel", maximumExecutionCount=1)
        _speed(_node(_node(horizon, "Action", name=f"{actor.role}_horizon_stop"), "PrivateAction"), 0)
        _trigger(horizon, "StartTrigger", f"{actor.role}_horizon", scene.config.duration + 0.5)
    _trigger(act, "StartTrigger", "demo_act_start", 0)
    _trigger(act, "StopTrigger", "demo_act_budget", scene.config.duration + 1)
    _trigger(storyboard, "StopTrigger", "demo_timeout", scene.config.duration + 1)
    result = etree.tostring(root, xml_declaration=True, encoding="UTF-8", pretty_print=True)
    validate_xml(result)
    return result
