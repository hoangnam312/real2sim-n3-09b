# Diverse traffic implementation plan

> **For agentic workers:** Use subagent-driven-development or executing-plans, with RED-to-GREEN tests per task.

**Goal:** Apply the user's visual/traffic feedback to the existing physical demo.
**Architecture:** Additive legacy-compatible contracts, real blueprint fleet capture, and a multidirectional lane planner integrated with existing NPC runtime.
**Tech stack:** Python3.10+, Pydantic, CARLA0.9.16, unmodified ScenarioRunnerv0.9.16, XML1.0.
**Spec:** docs/superpowers/specs/2026-12-04-diverse-traffic-feedback-design.md

## Constraints and shared interfaces

- Preserve existing uncommitted work and old validated bundles. Default20, maximum30, duration60, no map switch, no actor-count/category reduction, physical NPC controls.
- DemoConfig adds `traffic_layout: Literal['legacy_two_route','multidirectional']='legacy_two_route'`; vehicle_count max30; multidirectional config requires20..30. CLI prepare explicitly uses multidirectional by default.
- DemoActor adds `color: tuple[uint8,uint8,uint8]|None=None`, `vehicle_category: Literal['car','van','truck','bus']='car'`.
- DemoRoute adds `approach_id: str|None=None`, `lane_key: str|None=None`. Multidirectional scene validates4active lane_keys,3approach_ids, no lane>halfcount,4categories and6nonwhite colors. Legacy skips new diversity checks.
- `real2sim_carla.demo_fleet.FleetVehicle` frozen dataclass(category:str, vehicle:VehicleSpec, color_supported:bool=True).
- `capture_fleet(carla,world,point:RoadPoint)->list[FleetVehicle]` selects actual recolorable installed blueprints and measures each via temporary actor, always cleaning up. Require all4categories; prefer several car models. `vehicle_mix(count,rng)->list[str]` first two cars for ego/intruder then mixed categories; `actor_color(role,index)->tuple[int,int,int]` saturated palette.
- `real2sim_carla.demo_multidirectional.prepare_multidirectional_scene(carla,world,config,junction_id=None)->DemoScene` consumes already validated empty async world. Reuse demo_scene._sample_route/_crossing/_measure for topology/speed limits, fleet capture for per-blueprint dimensions. Existing demo_scene.prepare_scene dispatches by config.traffic_layout.
- Multiple routes from same inbound physical lane must share lane_key. Derive lane key from actual waypoint a few metres before junction entry; approach groups from inbound heading clustered into distinct directions. Return only a feasible real20/30-actor scene.

## Review focus

- Old scene with missing added fields must load with unchanged regenerated XML.
- Bus/truck length and offset must affect packing, not only width.
- Routes diverging from the same entry lane must not inflate direction/lane counts.
- Missing class/recoloring capability must produce explicit preparation failure.
- Actual spawned colors/dimensions must match recorded scene, not just XML text.

### Task1: Contracts and exporter

Own demo_models.py, demo_exporter.py, new tests/test_demo_diversity_contracts.py and existing exporter tests if necessary.
- [x] RED tests for added fields, diversity gates, category/color XML and legacy bundle compatibility.
- [x] Implement shared fields, validation and actor-specific export. Legacy None color retains exact old role-based fallback for regeneration.
- [x] GREEN focused tests; notify dependent agents fields available.

### Task2: Measured fleet catalogue

Own new demo_fleet.py, tests/test_demo_fleet.py.
- [x] RED selection/cleanup/missing-class tests at CARLA boundary.
- [x] Implement capture_fleet, vehicle_mix, actor_color, using actual supported blueprint metadata and per-type dimensions.
- [x] GREEN focused tests; no import-time CARLA dependency.

### Task3: Multidirectional placement

Own new demo_multidirectional.py, tests/test_demo_multidirectional.py.
- [x] RED route/approach identity, heterogeneous20/30 placement, capacity failure and initial overlap tests.
- [x] Implement prepared junction lane selection, at least3directions and4entrylanes, seeded category-aware packing with measured footprints, preserved ego/intruder conflict.
- [x] GREEN focused tests; do not edit legacy planner.

### Task4: Integration, runtime and docs

Primary owns demo.py, demo_scene dispatch, demo_runtime verification, demo_logic traffic summary and documentation.
- [x] RED CLI default, runtime color/class verification, and summary/recompute tests.
- [x] Integrate new layout without changing old bundle behavior; prepare/build fresh artifacts.
- [x] Run full suite, source review, real prepare and60-second run when server available; independently evaluate raw report and verify cleanup.
- [x] Update CMD instructions with new output names and explain old bundle keeps old traffic.

## Execution record

User feedback authorizes these concrete modifications. Use current checkout and disjoint-file subagents; no commits/push/merge requested. Record offline versus live evidence accurately.

- Added explicit user request for30Hz: new prepare defaults --fps30 with --fps20 compatibility; serialized legacy defaultstep remains.05 so old bundles regenerate unchanged.
- Actualblueprint library and fleet measured on192.168.101.64. Bus width3.94m invariant across0/45/90yaw; implemented recorded adjacent same-direction Driving corridors and physicalNPCoffset with fullfootprints/SAT. Normal bodies remain centered; wide vehicle policy brakes before corridor narrows.
- Independent review found early bus/intruder collision in diverse20Hz run01 and no ego followers. Preserved that failure. Fix reserves two immediate ego car followers and excludes background initial bodies from cached primary swept paths; circular direction clustering replaces bin-edge classification. Measurement destroy failures are terminal and actualblueprint categories are independently checked.
- Native actual20Hz fleet was validated at setup, but the first30Hz run completed its horizon with no ego-rooted chain because compact AudiA2 followers accelerated slower than Tesla ego. Preserved that report as failed. Immediate followers now use the ego blueprint and its measured dimensions; reserve worst-case car body length when allocating capacity. Normal traffic retains allfourclasses and severalcarblueprints. A prior test pinning an arbitrary compass label was changed to enforce actual feasible crossing and follower capacity after staged launch allowed both orientations.
- Finalverification237testsPASS; actualrun `intersection-diverse30-result-02` PASS,20cars60sec30Hz with14car/3van/1truck/2bus,7blueprints10colors5lanes3approaches andego-rooted3vehicle2pairchain. Rawreevaluationexactmatch andpostrunworldasyncnoleftovers. Prepared30vehicles at30Hz separately (no full30runtimeclaim). Recorded simulation_fps/fixed_delta_seconds inruntime metadata. Review fixes remainedtestverified; no sourceScenarioRunnerchange oroldartifactmutation.
