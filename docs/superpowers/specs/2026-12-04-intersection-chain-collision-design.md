# Intersection intrusion and physical chain-collision demo

Status: approved by the user 2026-12-04; implemented and live-validated on CARLA 0.9.16 Town10HD_Opt with 20 vehicles, seed42, and a 60-second observation horizon. See docs/implementation-status.md for exact evidence and limits.

## Intent and scope

The user wants to watch more vehicles and a longer, less predictable physical chain collision in CARLA. They selected CARLA physics, clarified that no fire/explosion effects are needed, and described a speeding vehicle cutting across an intersection, causing emergency braking and subsequent crashes.

Proposed defaults chosen by the implementer: **20 vehicles, 60 seconds of simulation time, synchronous 20 Hz**, with wall-clock pacing for observation. These replace the earlier six-car/30-second proposal. The existing fixed compatibility probe remains separate.

## Visible sequence

1. An overhead spectator view shows a real intersection and approaching traffic. All 20 vehicles participate as moving traffic: the primary queue, an intruder and other approach traffic.
2. A crossing vehicle approaches at an unsafe speed while ego and following vehicles approach from another arm. Sample entry side, start offsets, speeds, following gaps and driver response delays using a recorded seed.
3. When live positions and velocities predict a near-term conflict at the crossing routes, ego brakes. The intruder continues without yielding. Emergency braking is conditional on the intruder, not an unexplained fixed timestamp.
4. Following drivers respond with different delays. Late responses may produce rear-end collisions and a pileup. Other traffic continues reacting; do not freeze all vehicles at the first contact.
5. Impacted vehicles brake after their reaction delay, while other vehicles respond to the developing obstruction. Keep the aftermath visible until the observation horizon ends, then clean up.

Proposed normal approach speeds are 5–8 m/s (18–28.8 km/h); proposed intruder speeds are 12–16 m/s (43.2–57.6 km/h). Validate that the selected intruder speed exceeds the real approach speed limit, adjusting supported bounds or rejecting the junction if necessary. Choose feasible nonoverlapping gaps and reaction delays during implementation.

Plan start positions/activation times for a visible approach before the conflict, approximately 10–25 seconds into the run. The response trigger still uses live conflict detection. If no hazardous encounter or pileup occurs, report that outcome honestly.

## Approaches

- Selected by user: a speeding intersection intruder causes emergency responses and a physical collision chain.
- Rejected by user: a scheduled lead-car brake as the initial cause; it is too predictable.
- Excluded: forced trajectory overlap, artificial impulses, explosions and fire effects.

The seed reproduces sampled inputs, not necessarily identical physics, event timing or collision order across machines. Expose `--seed`; print and store the effective value. A fresh seed may be selected by default. No seed is guaranteed to produce a pileup before live validation.

## Scene preparation

- Discover a suitable intersection on the loaded map, initially Town10HD_Opt. Do not assume a particular junction is suitable or automatically switch maps.
- The existing straight 65 m road profile cannot describe this scene. Add separate junction preparation that records full map identity, real connected waypoint routes, conflict geometry, vehicle blueprints and measured bounding boxes.
- Require crossing routes with exits and enough upstream space for 20 vehicles. Check full initial footprints, nonoverlap, route continuity, approach distance, vehicle dimensions and local bounding-box offsets.
- Frame the intersection and main accident region. Distant approaching vehicles can enter view over time; all 20 need not fit in one frame.
- If space, connectivity, speed-limit evidence or conflict geometry is inadequate, fail preparation with a clear reason. Do not silently reduce the requested count, switch map, place vehicles off-road or substitute synthetic evidence.

## Architecture and control

Retain Python, CARLA server/API 0.9.16, OpenSCENARIO 1.0 and unmodified ScenarioRunner v0.9.16. Use supported built-in controllers for physical movement; do not introduce teleport replay or alter ScenarioRunner source. Check controller/action support before committing to action details.

- Add demo-specific contracts for arbitrary actor roles, duration, junction routes, driver responses and results. Preserve fixed probe models, commands and evaluator gates.
- Build/export supported route, speed and emergency-response actions and validate generated XML with the bundled XSD. Configure intentional intruder yielding violations and response delays without automatic avoidance silently defeating the scenario.
- Detect conflict from live distances along routes to their common conflict region, measured speeds, occupancy and a configurable arrival-time window. Avoid treating unrelated nearby vehicles as a crossing threat.
- Followers react to the relevant preceding vehicle or obstruction after their sampled delay. Brake and report a boundary condition if a vehicle cannot continue within the validated route, rather than extrapolating off-road.
- ScenarioRunner remains the only synchronous tick owner. Sensors and observers never tick the world. Pace the owner loop for viewing; a slow simulator may take longer than 60 wall-clock seconds.
- Setup teleportation is allowed only before movement. Physics determines contact and subsequent motion. Live verification must show that the chosen controller neither forces overlap nor erases impact response by repositioning actors.

## Evidence and acceptance

Keep setup success, runtime completion, observed intrusion, emergency response, any collision and chain-collision success as separate results.

A successful default demo requires 20 initialized vehicles, the 60-second observation horizon, recorded intrusion followed by an emergency response, and a collision group connecting **at least three vehicles through at least two distinct vehicle-pair impacts** after the initiating conflict. Record unrelated impacts separately; they cannot establish the requested causal chain.

Capture timestamped actor poses/speeds; conflict/braking events; collision frames, simulation timestamps, actor IDs/roles, counterparts and normal impulses. Deduplicate reciprocal collision sensor callbacks when counting impacts. Distinguish setup contacts, static-world collisions and unrelated vehicle collisions from the intended chain. Use response and event ordering evidence when classifying the chain.

Preserve sampled configuration, effective seed, map/version identity, prepared routes, raw observations, collision events, runtime log and derived report in a fresh ignored output directory. Account for sensor callbacks in flight with a bounded drain before final reporting. Missing evidence must not become a success claim. Impulse is not an injury/damage assessment.

This is a staged accident demonstration, not a compatibility-probe pass, nuScenes reconstruction or autonomous-driving safety evaluation. Automatic video generation is outside this initial change; the user watches the CARLA server window.

## Lifecycle

Preflight requires an empty asynchronous world, exact scene/map identity and required versions. Track all owned actors and sensors. On completion, error or interruption, stop sensors, clean up owned actors, restore spectator/world settings and preserve partial evidence with a failure reason. Leave unrelated actors untouched.

## Validation and delivery

- Regression tests cover finite parameter bounds, duration/count, seed/config persistence, overlap rejection, connected routes, conflict prediction, delayed responses, action/XSD validity, collision deduplication and chain classification, report gates, route-boundary stopping and cleanup.
- Run the existing full test suite. Synthetic fixtures validate algorithms and reporting, not physical pileup success.
- Document Windows CMD preparation/build/run commands, explicit seeds, camera behavior, fresh output paths and report inspection.
- Live acceptance requires a fresh run on the user's server showing the crossing conflict and physical chain collision. If unreachable, deliver runnable implementation and report live verification as pending.

## Decisions left to implementation

CLI/module names, route-search order, bounded sampling details, supported controller actions and camera placement can be selected by the implementer. Surface any map/controller incompatibility instead of silently changing the scene or fabricating success.
