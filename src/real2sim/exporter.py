"""Probe-only OpenSCENARIO XML 1.0 with official schema validation."""
from __future__ import annotations

from importlib.resources import files

from lxml import etree

from .models import PreparedScenario


def _node(parent, tag, **attrs):
    return etree.SubElement(parent, tag, **{k: str(v) for k, v in attrs.items()})


def validate_xml(xml: bytes) -> None:
    parser = etree.XMLParser(resolve_entities=False, no_network=True, load_dtd=False)
    try:
        document = etree.fromstring(xml, parser)
        if document.getroottree().docinfo.doctype:
            raise ValueError("OpenSCENARIO schema: DTDs are not accepted")
        schema_bytes = files("real2sim").joinpath("schemas/OpenSCENARIO.xsd").read_bytes()
        schema = etree.XMLSchema(etree.fromstring(schema_bytes, parser))
        schema.assertValid(document)
    except (etree.XMLSyntaxError, etree.DocumentInvalid) as exc:
        raise ValueError(f"OpenSCENARIO schema validation failed: {exc}") from exc


def _position(parent, sample):
    _node(_node(parent, "Position"), "WorldPosition", x=sample.x, y=sample.y,
          z=sample.z, h=sample.yaw, p=0, r=0)


def _trigger(parent, tag, name, time):
    condition = _node(_node(_node(parent, tag), "ConditionGroup"), "Condition",
                      name=name, delay=0, conditionEdge="rising")
    _node(_node(condition, "ByValueCondition"), "SimulationTimeCondition", value=time, rule="greaterThan")


def _speed(parent, value):
    action = _node(_node(parent, "LongitudinalAction"), "SpeedAction")
    _node(action, "SpeedActionDynamics", dynamicsShape="step", value=0, dynamicsDimension="time")
    _node(_node(action, "SpeedActionTarget"), "AbsoluteTargetSpeed", value=value)


def export_probe_xml(probe: PreparedScenario) -> bytes:
    root = etree.Element("OpenSCENARIO")
    _node(root, "FileHeader", revMajor=1, revMinor=0, date="2026-11-30T00:00:00",
          description=f"CARLA:Real2Sim compatibility probe {probe.scenario_hash}", author="Real2Sim N3-09B")
    _node(root, "ParameterDeclarations")
    _node(root, "CatalogLocations")
    _node(_node(root, "RoadNetwork"), "LogicFile", filepath=probe.road.map_name.split("/")[-1])
    entities = _node(root, "Entities")
    for role, actor in probe.actors.items():
        spec = actor.vehicle
        vehicle = _node(_node(entities, "ScenarioObject", name=role), "Vehicle",
                        name=spec.blueprint, vehicleCategory="car")
        bbox = _node(vehicle, "BoundingBox")
        _node(bbox, "Center", x=spec.bbox_offset[0], y=spec.bbox_offset[1], z=spec.bbox_offset[2])
        _node(bbox, "Dimensions", width=spec.width, length=spec.length, height=spec.height)
        _node(vehicle, "Performance", maxSpeed=30, maxAcceleration=6, maxDeceleration=6)
        axles = _node(vehicle, "Axles")
        for axle, position in (("FrontAxle", 1.4), ("RearAxle", -1.4)):
            _node(axles, axle, maxSteering=0.5 if axle == "FrontAxle" else 0,
                  wheelDiameter=0.6, trackWidth=1.6, positionX=position, positionZ=0.3)
        properties = _node(vehicle, "Properties")
        _node(properties, "Property", name="type", value="ego_vehicle" if role == "ego" else "simulation")
    storyboard = _node(root, "Storyboard")
    init = _node(_node(storyboard, "Init"), "Actions")
    for role, actor in probe.actors.items():
        private = _node(init, "Private", entityRef=role)
        _position(_node(_node(private, "PrivateAction"), "TeleportAction"), actor.samples[0])
        controller = _node(_node(private, "PrivateAction"), "ControllerAction")
        properties = _node(_node(_node(controller, "AssignControllerAction"), "Controller",
                                 name=f"{role}_controller"), "Properties")
        for name, value in {"module": "simple_vehicle_control", "consider_obstacles": "false",
                            "consider_trafficlights": "false", "attach_camera": "false",
                            "waypoint_reached_threshold": "0.2"}.items():
            _node(properties, "Property", name=name, value=value)
        override = _node(controller, "OverrideControllerValueAction")
        for tag in ("Throttle", "Brake", "Clutch", "ParkingBrake", "SteeringWheel"):
            _node(override, tag, value=0, active="false")
        _node(override, "Gear", number=0, active="false")
        _speed(_node(private, "PrivateAction"), 0)
    act = _node(_node(storyboard, "Story", name="ProbeStory"), "Act", name="ProbeAct")
    for role, actor in probe.actors.items():
        group = _node(act, "ManeuverGroup", name=f"{role}_group", maximumExecutionCount=1)
        _node(_node(group, "Actors", selectTriggeringEntities="false"), "EntityRef", entityRef=role)
        event = _node(_node(group, "Maneuver", name=f"{role}_maneuver"), "Event",
                      name=f"{role}_event", priority="overwrite", maximumExecutionCount=1)
        _speed(_node(_node(event, "Action", name=f"{role}_speed"), "PrivateAction"), 5)
        routing = _node(_node(_node(event, "Action", name=f"{role}_trajectory"), "PrivateAction"), "RoutingAction")
        follow = _node(routing, "FollowTrajectoryAction")
        trajectory = _node(follow, "Trajectory", name=f"{role}_path", closed="false")
        line = _node(_node(trajectory, "Shape"), "Polyline")
        for sample in actor.samples:
            _position(_node(line, "Vertex", time=sample.t), sample)
        _node(_node(follow, "TimeReference"), "Timing", domainAbsoluteRelative="relative", scale=1, offset=0)
        _node(follow, "TrajectoryFollowingMode", followingMode="position")
        _trigger(event, "StartTrigger", f"{role}_start", 0.25)
        # Keep the Act alive after the controller consumes its final waypoint,
        # so the observer can capture the actual t=5 endpoint.
        horizon = _node(event.getparent(), "Event", name=f"{role}_observation_horizon",
                        priority="parallel", maximumExecutionCount=1)
        _speed(_node(_node(horizon, "Action", name=f"{role}_horizon_stop"), "PrivateAction"), 0)
        _trigger(horizon, "StartTrigger", f"{role}_horizon", 5.5)
    _trigger(act, "StartTrigger", "act_start", 0)
    _trigger(act, "StopTrigger", "act_budget", 6.0)
    _trigger(storyboard, "StopTrigger", "probe_timeout", 6.0)
    result = etree.tostring(root, xml_declaration=True, encoding="UTF-8", pretty_print=True)
    validate_xml(result)
    return result
