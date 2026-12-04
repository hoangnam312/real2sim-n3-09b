# CARLA physics accident demo

Status: superseded proposal, not approved for implementation. The user requested a larger physical chain collision initiated by a speeding intersection intruder rather than a scheduled lead-car brake. See `2026-12-04-intersection-chain-collision-design.md` for the current proposed design. The content below preserves the earlier proposal only.

## Intent

The user wants to watch a longer scenario with more objects and an accident in CARLA, after successfully running the existing compatibility probe. The user selected a collision produced by CARLA physics rather than a scripted trajectory overlap.

## Proposed behavior

- Run for 30 seconds of simulation time at 20 Hz. Pace execution for observation so the run does not finish substantially faster than real time; a slow simulator can take longer.
- Spawn six vehicles: ego, lead, and four stationary background vehicles on valid nearby driving-lane positions. Stationary vehicles provide additional visible objects without uncontrolled traffic entering the crash.
- Use the existing captured 65 m Town10HD_Opt road profile for the main pair. Start ego behind lead with a proposed 6 m bumper gap and a target speed of 3 m/s. Initial transforms account for measured blueprint bounding boxes and avoid overlap.
- After approximately 8 seconds of scenario time, command lead to brake and hold its brakes. Ego continues until the intended rear-end impact. Configure control so obstacle avoidance does not prevent the intended crash.
- On an observed ego/lead collision, command both vehicles to brake. Continue displaying the aftermath until the 30-second horizon. Physics, not teleportation or forced transforms, determines impact and subsequent motion.
- These speeds and trigger times are implementation defaults, not a promise of impact timing. If no ego/lead collision occurs, report the demo as unsuccessful rather than claim an accident.
- Automatically place an overhead spectator camera to include the main pair and nearby background vehicles. Console output identifies preparation, braking, collision, completion, and cleanup.

## Approaches

1. Physics-based collision: selected by the user. CARLA computes the physical response; exact collision timing may vary between runs.
2. Scripted overlapping trajectories: easier to repeat timing, but rejected because the user chose physical contact and response.

Implementation choice: retain Python, CARLA 0.9.16, OpenSCENARIO 1.0 and unmodified ScenarioRunner v0.9.16 with supported built-in controllers. Add separate demo authoring/runtime entry points rather than changing the fixed compatibility-probe contract. Do not introduce a custom teleport replay controller or modify ScenarioRunner source.

## Main components

- Separate demo contracts for configurable duration, named actors, initial placement, braking schedule and collision expectation. Keep them separate from the fixed two-role, five-second probe schema.
- Scenario builder/exporter using supported speed/control actions. Validate the generated XML against the bundled XSD. Reference the captured map and measured vehicle dimensions; do not label synthetic geometry as captured evidence.
- CARLA preflight checks exact map identity, server/API versions, an empty asynchronous world and the required ScenarioRunner release. Resolve four additional nonoverlapping background placements from the real map near the main segment, with full vehicle footprints on suitable road surfaces. If six valid visible placements cannot be found, fail preparation with a clear reason instead of silently reducing the actor count or placing cars off-road.
- ScenarioRunner remains the sole synchronous tick owner. Collision sensors observe events without ticking the world or influencing vehicle movement. Collect actor states and collision events throughout the run. Sensor callbacks must be drained before final reporting so a late callback cannot silently change the collision result.
- Restrict setup teleport actions to initial placement. After movement starts, apply physical vehicle control; validate empirically that the selected built-in controller permits a physical collision instead of repositioning actors.
- Before movement, confirm that intended main-pair motion and stopping positions fit the captured road. Brake ego and report failure if it approaches the usable segment boundary without colliding. Avoid requiring a 150 m straight road merely to display a 30-second scenario.
- Track and clean up every vehicle and sensor created by this run. Restore world settings and spectator transform on completion, error or interruption. Leave unrelated actors untouched.

## Outputs and success

Use a fresh output directory containing the scenario/configuration, raw actor observations, collision events, runtime log and a demo report. Keep generated artifacts ignored by Git.

- A successful demo requires six successfully initialized vehicles, completion of the configured horizon, and a sensor-confirmed collision between ego and lead after the braking trigger.
- Record simulation timestamps, actor IDs and roles, collision counterpart, and normal impulse. Distinguish unintended collisions and setup contacts from the intended event.
- Report runtime completion separately from expected-collision success. No event, unavailable evidence or runtime failure must never be marked as success.
- This is a staged visual accident demonstration, not a compatibility-probe pass, nuScenes reconstruction or autonomous-driving safety evaluation.
- Automatic video recording is outside this initial change. The user watches the CARLA server window; logs support subsequent inspection.

## Validation and delivery

- Add regression tests for duration/count validation, scene placement and overlap rejection, action timing, XSD validity, collision classification, segment-boundary stopping, evidence reporting and cleanup paths. Run the existing full suite to preserve the fixed probe.
- Add Windows CMD instructions for building/running the new demo, camera behavior, output inspection and fresh output names.
- Offline tests establish authoring and reporting behavior only. A fresh run on the user's CARLA server must establish that all six vehicles are visible and the intended physical collision occurs. If the simulator is unreachable, deliver runnable code and explicitly report live verification as pending.

## Decisions left to implementation

CLI command names, module layout, safe background-placement search order, controller-compatible action details and error wording can be selected by the implementer. Significant incompatibility with the available controller or map must be surfaced rather than hidden by a synthetic success.
