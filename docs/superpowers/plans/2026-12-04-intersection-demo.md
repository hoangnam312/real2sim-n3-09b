# Intersection demo implementation plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox syntax for tracking.

**Goal:** Deliver a runnable 20-vehicle, 60-second CARLA intersection intrusion demo with physical pileup evidence.

**Architecture:** Separate demo contracts/policy/evaluation, real-map scene preparation, XSD-validated exporter and ScenarioRunner runtime. Built-in npc_vehicle_control applies physical controls; ScenarioRunner owns ticks. Preserve all fixed-probe code and existing uncommitted work.

**Tech stack:** Python 3.10+, Pydantic, CARLA 0.9.16, unmodified ScenarioRunner v0.9.16, OpenSCENARIO 1.0.

**Spec:** docs/superpowers/specs/2026-12-04-intersection-chain-collision-design.md

## Global constraints

- Defaults: 20 vehicles, 60 simulation seconds, synchronous 20 Hz, seeded input variation and viewing pace.
- Physics remains active; no velocity forcing after setup and no teleport replay.
- Empty asynchronous world; full map identity; owned actor cleanup and settings/camera restoration.
- No automatic map switching or silent actor-count reduction; no synthetic evidence reported as live success.
- Work in the current checkout, preserving the earlier Town10 fix and user documentation changes. The user authorized implementation here; do not interrupt execution for worktree/plan approval.

## Shared interfaces

`real2sim.demo_models`: DemoConfig(duration=60, vehicle_count=20, seed integer, step=0.05); DemoRoute(route_id, points:list[RoadPoint], conflict_s, speed_limit_mps); DemoActor(role, route_id, start_s, target_speed, activation_time, reaction_delay, predecessor:str|None, vehicle:VehicleSpec); DemoScene(schema_version=1, map_name, captured=True, carla_version='0.9.16', junction_id:int, config, routes:dict[str,DemoRoute], actors:list[DemoActor], conflict_location:tuple[float,float,float]); DemoState(role,t,frame,x,y,z,yaw,speed); DemoCollision(role,other_role:str|None,t,frame,impulse:tuple[float,float,float]). All numeric fields finite; role identities and references validated.

`real2sim.demo_logic`: point_at(route,s)->RoadPoint; project_route(route,x,y)->(along,lateral_distance); initial_overlaps(scene)->list[tuple[str,str]]; DemoPolicy(scene).step(t,states:dict[str,DemoState],collisions:list[DemoCollision])->dict[str,float] of target speeds, with `.events` list[dict] and `.conflict_time` optional float; evaluate_demo(scene,states,collisions,events,runtime_complete,errors,sensor_drained)->dict report. Events have kind='intrusion'/'brake', t and role plus reason as relevant.

`real2sim_carla.demo_scene`: prepare_scene(host,port,config:DemoConfig,junction_id:int|None=None)->DemoScene. Return only real map/speed/vehicle evidence; cleanup temporary measurement actor on failure.

`real2sim.demo_exporter`: export_demo_xml(scene)->bytes validates XSD. `real2sim_carla.demo_bundle`: build_demo_bundle(scene,output:Path)->Path; load_demo_bundle(path)->DemoScene validates hashes, schema and regenerated XML. Bundle files scene.json,demo.xosc,manifest.json.

`real2sim_carla.demo_runtime`: run_demo(scene,bundle,scenario_runner,output,host,port)->dict writes raw states/collisions/events/report/runtime log on success or failure. `real2sim_carla.demo` exposes prepare/build/run/evaluate commands.

## Review focus

- Junction topology ambiguity: reject disconnected routes rather than snap through roads.
- Missing/late collision callbacks: explicitly fail evidence completeness rather than report success.
- Long queues and initial overlap: capacity failure is explicit; preserve requested count.
- Runtime interruption: raw partial results persist and all owned resources are cleaned.
- Collision unrelated to ego intrusion: cannot satisfy pileup acceptance.

### Task 1: Contracts, geometry, policy and evaluator

Files: src/real2sim/demo_models.py, demo_logic.py; tests/test_demo_logic.py.

- [x] Write/run RED tests for finite validation, seeded scene persistence, route projection/interpolation, footprint overlap, crossing-time threat versus unrelated geometry, delayed follower brakes, boundary stopping, collision deduplication and ego-rooted chain evaluation.
- [x] Implement shared interfaces; reject invalid scene references and malformed timestamps.
- [x] Run focused tests GREEN and review against spec.

### Task 2: Real-map intersection preparation

Files: src/real2sim_carla/demo_scene.py; tests/test_demo_scene.py.

- [x] RED: fake CARLA topology exercises actual selection algorithm, connected crossing routes, finite capacity, no initial overlap, speed-limit evidence and measurement cleanup.
- [x] Implement waypoint sampling and seeded placement of requested count, no import-time CARLA dependency. Require real captured scene; no silent map change.
- [x] GREEN: focused tests and review.

### Task 3: Exporter and bundle

Files: src/real2sim/demo_exporter.py, src/real2sim_carla/demo_bundle.py; tests/test_demo_exporter.py.

- [x] RED: XSD, arbitrary actor roles/count, NPC controller, no trajectory time forcing, horizon, manifest tampering and output collision tests.
- [x] Implement scene bundle with fresh-output behavior and validated source route actions. Runtime supplies live event response through the built-in controller API.
- [x] GREEN: focused tests and review.

### Task 4: Runtime, CLI and docs

Files: src/real2sim_carla/demo_runtime.py, demo.py; tests/test_demo_runtime.py; README.md; docs/huong-dan-chay.md; docs/implementation-status.md.

- [x] RED tests cover CLI validation, real controller orchestration without a second tick owner, pacing, sensor lifecycle, partial failure outputs and independent report evaluation.
- [x] Implement ScenarioRunner wrapper, policy speed updates on its owner thread, collision sensors, callback drain, continuous camera view, raw evidence and cleanup.
- [x] Document CMD prepare/run/evaluate commands and live-verification limitation.
- [x] Run full pytest suite, schema/bundle smoke and diff checks; request independent review and fix important findings with regression tests.

## Execution record

Proceed under the user's explicit implementation approval. Subagents own disjoint files; primary agent integrates runtime and documentation. No commits/push/merge in this task; keep changes reviewable alongside pre-existing edits. Live CARLA acceptance is pending unless the server is reachable and the complete physical demo can be observed.

- Controller choice verified against local and upstream ScenarioRunner source: simple_vehicle_control forces velocity; npc_vehicle_control applies physical VehicleControl and has initial-velocity forcing disabled by zero setup speed and subsequent update_target_speed calls.
- Route action compatibility: v0.9.16 ChangeActorWaypoints evaluates len(times) when AssignRouteAction passes None. XML is setup/horizon-only; validated scene routes are bound by the owner-thread orchestration via ActorControl.update_waypoints. This avoids modifying ScenarioRunner or timed trajectory forcing. Bundle metadata and user documentation explicitly require the demo CLI.
- Full map identity stays in scene/bundle and runtime preflight. XML LogicFile uses the short map name required by ScenarioRunner's world comparison, avoiding its full-path reload loop.
- Runtime review found provider cleanup can destroy sensor parents before run_scenario returns. Added RED regression and moved sensor drain into the owner wrapper immediately after its last tick, before provider cleanup; partial sensor setup also drains/stops existing listeners.
- Final review fixes use measured overspeed and braking evidence, bounded temporal/predecessor chain attribution, strict postcommand frames, frame-group closure, reciprocal collision callbacks and raw actor IDs. Existing friction triggers are rejected before SR init; weather is restored, newly created friction removed, partial NPCs and watchdog/provider state explicitly cleaned. Terminal waypoint graph edge must be verified even for nearby endpoints. Every important finding received a RED regression before correction.
- Scoped re-review residuals fixed with RED-to-GREEN regressions: prior collision blockers examine both participants irrespective of callback direction, and intruder states record/use the contemporaneous live speed limit rather than only the prepared route reference.
- Final verification: Python 3.10.22 full suite **133 passed in 22.09s**; compileall, demo CLI help and whitespace checks passed. Live CARLA run and target-map capacity remain explicitly pending; no synthetic artifact was presented as physical success.
- Follow-up user failure: Town10 prepare reported terminal edge rejection; build/run then failed because no scene/bundle existed. Native CARLA 0.9.16 offline Map parsing reproduced chord-rounding section overshoot and per-lane-section junction pairs. Added RED-to-GREEN tests for OpenDRIVE s terminal steps in both directions, short section pair expansion, declared-edge selection with unrelated successor, and rejecting expanded cores without an actual exit. Focused scene tests: 21 passed. Independent review exit-coverage finding was fixed with a failing regression before correction. Actual Town10 server remains unreachable from this session.
- After the user supplied IP192.168.101.64, the real server became reachable. Additional live-map findings received RED-to-GREEN regressions: stop before adjacent-junction branches before ambiguity checking, permit continuous turning routes, and distribute all20 actors according to unequal route capacity with staged physical launch. Prepare/build succeeded for junction719 with12/8 queues, seed42. Scoped review found no blockers.
- Live run03 completed60.6s and observed a physical chain but failed sensor validation on CARLA environmental counterpartID0. Preserved its failed artifacts; changed only counterpartID to allow0 while negative IDs remain rejected, verified RED-to-GREEN and reviewed. Fresh run04 exited0 with success=true, chain6vehicles/5pairs,19vehiclepairs overall. Independent raw reevaluation exactly matched. Post-run world was asynchronous with no owned leftovers. Final full suite143passed in23.31s; no synthetic evidence substituted for this live run.
