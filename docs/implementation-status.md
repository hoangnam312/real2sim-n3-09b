# Implementation status — 2026-12-04

## Diverse traffic and 30 Hz feedback — current live verification

- New preparation defaults to multidirectional traffic,20 vehicles (20–30 supported),60 seconds and30Hz (`--fps 30`, step1/30). Existing legacy bundles retain20Hz and unchanged XML regeneration. New scene/bundle creation is required to get the new layout.
- Actual CARLA0.9.16 Town10HD_Opt scene at junction719, host192.168.101.64, seed42: **20 vehicles,14cars/3vans/1truck/2buses,7actualblueprints,10actualRGBcolors,5inboundlanes and3approaches**. Prepared `artifacts/intersection-diverse30-scene-02.json`, built `artifacts/intersection-diverse30-demo-02`.
- **Live run passed:** `artifacts/intersection-diverse30-result-02/report.json` success=true, runtime_complete=true, intrusion_observed=true, emergency_response=true, chain_collision=true, sensor_drained=true, reasons empty. Accepted ego chain has3vehicles/2pairs;6distinctvehiclepairs observed overall. Actual fixed step0.03333333333333333, simulation_fps30,36,360states through60.566669825s. Runtime independently checks actual colors, curated blueprint-derived categories and measured vehicle dimensions, preserving `spawned_fleet` in runtime.json.
- Raw CLI reevaluation exactly matched: `artifacts/intersection-diverse30-recomputed-02.json`. Post-run API query confirmed asynchronous world and no remaining vehicles/walkers, collision sensors or friction triggers. ScenarioRunner's already-destroyed ego warning remains nonfatal; raw logs are preserved.
- Actual prepare also succeeded for30vehicles at30Hz: `artifacts/intersection-diverse30cars-scene-01.json`. A full30-vehicle runtime is not claimed; full live success above covers20vehicles.
- Bus actual bbox10.27mx3.94m was measured at0/45/90yaw; width exceeds individual3.5mTown10lanes. Separate corridor geometry derives only from real geometrically adjacent same-direction Driving lanes, with lane provenance and physicalNPC lateraloffset. SAT and full footprint include offset. Wide buses stop before narrowing, while normal vehicles stay centered. No fake lane-width increase or teleport/velocity replay.
- Review findings fixed with regression tests: preserve primary approach sweep from stationary bus blockers; reserve two ego car followers; use same blueprint as ego to avoid acceleration-induced gap growth; circular heading clustering avoids counting two nearparallel lanes as two approaches; cleanup failure is terminal; category labels are checked against actualblueprint catalogue. Initial unsuccessful diverse/30Hz runs remain separate failed artifacts.
- Final offline verification: **237 tests passed on Python3.10.22**, CLI/compileall/diff checks passed. Both20/30Hz owner-loop cases verify ScenarioRunner frameRate, synchronous step, pacing boundary and cleanup. Render FPS remains dependent on server performance and is not guaranteed to equal30.

## Historical two-route intersection demo — 20 Hz

### Earlier verified live result

- CARLA host updated to **192.168.101.64:2000** and verified server/API 0.9.16, full map `Carla/Maps/Town10HD_Opt`. Scene `artifacts/intersection-scene-01.json`, seed 42, junction 719, contains 20 vehicles distributed 12/8 across the actual routes. Bundle `artifacts/intersection-demo-01` passes XSD and hash checks.
- **Live demo passed:** `artifacts/intersection-result-04/report.json` has setup_success, runtime_complete, intrusion_observed, emergency_response, chain_collision, sensor_drained and success all true, reasons empty. Twenty actors produced 24,260 observations through t=60.600000903 s; there are 19 distinct vehicle-contact pairs in the run, with an accepted ego-rooted chain of 6 vehicles and 5 pairs. These are measured results, not a guarantee for all seeds or proof of absolute physical causality.
- Independent CLI evaluation from raw files exactly matches the saved report: `artifacts/intersection-recomputed-04.json`. A live post-run query confirmed the same map, asynchronous world and no remaining vehicles/walkers, collision sensors or friction triggers. ScenarioRunner printed an already-missing ego cleanup warning; this did not prevent successful cleanup or evaluation.
- Run03 genuinely completed its physical horizon but remained failed because a valid environmental collision with other_actor.id=0 was rejected. The ID contract now preserves nonnegative counterpart IDs while retaining a positive owned actor ID. Environmental contacts have other_role=None and cannot count as vehicle-chain edges. The failed raw run was preserved; run04 is a separate fresh run after the RED-to-GREEN regression fix.
- Route selection additionally filters adjacent-junction branches before ambiguity checking, permits connected turning routes and adapts the queue split/launch times to real capacity without reducing the requested actor count. These changes were reviewed and tested, and enabled real Town10 preparation after the original fixed10/10 placement failed.
- Latest local verification: **143 tests passed on Python 3.10.22**; compileall, CLI checks and `git diff --check` passed. No ScenarioRunner source changes, commit, push or web-app implementation is claimed.

### Earlier implementation and investigation record

- Follow-up prepare fix: use OpenDRIVE `s` for the terminal `next()` query, allow a uniquely matching declared endpoint among unrelated successors, and expand lane-section pairs across the connected selected junction before searching for crossings. Require actual connected samples outside the junction at the exit. Failure messages aggregate all rejection reasons and stage counts instead of printing only the last six lane errors.
- Reproduced the endpoint issue with CARLA Python API 0.9.16's native offline Map parser and the official `carla-simulator/opendrive-test-files` Town03 OpenDRIVE fixture: old source produced 318 terminal-edge rejections and 67 accepted routes; revised source produced zero terminal-edge rejections and 148 accepted routes (three incomplete exit routes rejected separately). This validates map sampling only, not a live Town10 run or physical pileup. Read-only connection attempts to 172.30.64.1:2000 timed out in this session.
- Follow-up local verification: **138 tests passed on Python 3.10.22**, including 21 junction-selection cases; compileall and `git diff --check` passed.

- Added separate demo prepare/build/run/evaluate workflow: 20 vehicles, 60-second horizon, real junction route discovery, measured vehicle dimensions/speed limits, seeded speeds/gaps/reaction delays, live crossing-threat policy, physical NPC controller and spectator camera.
- Demo contracts and evaluator are separate from the fixed compatibility probe. Raw states, collision events, input configuration/seed, actual runtime version metadata and independent reports are preserved. Expected pileup success requires an ego-rooted collision sequence involving at least three vehicles and two distinct vehicle pairs after intrusion/emergency braking.
- Source investigation found ScenarioRunner v0.9.16's route atomic calls len(times) on a missing/empty timing value. Demo XML therefore provides setup/controller/horizon, while the demo runtime binds captured routes through the existing ActorControl API. Bundles explicitly declare that they require the demo runtime rather than standalone OpenSCENARIO execution. No ScenarioRunner source changes.
- Offline algorithm, topology, XSD/bundle and runtime-boundary tests alone do not establish a successful physical pileup. That earlier limitation was resolved for the specific Town10 seed42 run recorded above; broader map/seed behavior remains unverified.
- This is an additional staged visual demo, not implementation of the planned nuScenes/web application or a safety evaluation.
- Final local verification: **133 tests passed on Python 3.10.22**; demo CLI help, compileall and `git diff --check` passed. Independent review findings received regression coverage: contemporaneous speed-limit evidence, pre-impact measured braking, postcommand/frame-order-independent chain attribution, reciprocal callbacks/raw actor IDs, final topology adjacency, sensor health and partial environment/actor cleanup.

## Town10HD_Opt handoff integration — 2026-12-04

- Applied the source and regression-test changes from user-supplied `handoff-town10-fixed-01.zip`. Original archive remains unchanged; extracted evidence is under ignored `artifacts/handoff-town10-fixed-01/`.
- Diagnostics record level waypoints with pitch 360 degrees. Capture now normalizes finite pitch/roll modulo 360 before enforcing the unchanged 5-degree inclination limit, and rejects nonfinite inclination.
- Automatic selection tries spawn points first, then generated lane waypoints spaced approximately 5 m apart. Explicit spawn selection remains strict; junction, heading, lane-ID and full-footprint checks remain enforced. Use `--length 65` for the supplied Town10HD_Opt case; the handoff did not find a suitable 75 m segment in the positions tested.
- Regression tests reproduced wrapped-angle rejection and NaN acceptance on the old source. Tests also cover lazy fallback and explicit spawn selection.
- Local verification after applying the fix: **64 tests passed on Python 3.10.22**; `git diff --check` passed.
- Independently loaded and validated the supplied probe bundle and reevaluated raw `run.json` locally. The report exactly matches both supplied reports: passed=true, scenario hash `26599f6ad4b36fe7c6d73fce3812f545804fb7c1f16eac8bb7e99d923b0b0870`, coverage 100% for both actors, ego ADE 0.061448 m and lead ADE 0.054391 m. Verified nested `results.zip` CRC and byte-for-byte agreement with the supplied raw result files.
- This is reevaluation of supplied CARLA runtime artifacts, not a fresh simulator run in this checkout. Handoff notes report CARLA server/API 0.9.16 and unmodified ScenarioRunner v0.9.16. The archive does not establish an additional OpenDriveMap run, so no such claim is adopted from its documentation patch.
- Supplied console/log include an actor-already-destroyed cleanup warning and ScenarioRunner no-criteria messages. The passing result refers to the fixed-probe evaluator gates, not a separate autonomous-driving safety evaluation. Tasks 2–8 remain unimplemented.

## Historical development record — 2026-11-30

The sections below describe the earlier state before the supplied Town10HD_Opt runtime evidence was integrated.

## Delivered scope
Task 1 offline probe kit only. Real CARLA runtime gate remains pending; Tasks 2–8 have not started. No web app, real nuScenes experiment, autonomous agent, or actual CARLA demo video is claimed.

## Decisions and environment
- Created an isolated project subdirectory under the user's requested L2 folder; existing projects untouched. Repository branch: feat/carla-probe.
- Maintained a Windows-portable execution ledger under ignored .superpowers/; no bash-only bookkeeping helpers or shared-machine settings were changed.
- Initially only Python 3.14 was available. Installed a private Python 3.10.22 under project work/ with no registry/PATH registration; used its full executable path after Windows denied uv's optional minor-version link.
- Redirected process-local TEMP/TMP into project work/tmp to avoid Windows long-path/braces failures in setuptools. No global TEMP setting changed.
- Implemented minimum shared models and probe-only capture/logger/evaluator ahead of later tasks because these are necessary to measure the Task 1 gate. Generic batch exporter/UI remain gated.
- Followed the explicit runtime gate rather than expanding the exporter without live evidence.

## Verification
- Test-first initial RED: 25 missing-feature failures; road capture RED: 4 missing-feature failures.
- Initial offline GREEN: 31 tests.
- Fresh-context read-only review reproduced runtime-budget, marker/frame-clock, missing endpoints, footprint, terminal status, cleanup/SystemExit, release-identity and map-identity defects.
- Added RED regressions; fixed the findings in one pass, with source comparison against ScenarioRunner v0.9.16.
- Reviewed 3.10 grammar and ran compileall, CLI help, CPU schema export and failed-runtime result ZIP creation.
- A positive gate-branch unit fixture is explicitly synthetic testing and is never presented as real CARLA evidence.
- Final suite: **43 passed on Python 3.10.22** and **43 passed on Python 3.14.10**.
- Pure-Python wheel built successfully, installed into a separate clean Python 3.10 environment, imported from site-packages and smoke-tested for schema export and failure result ZIP creation.
- Runtime gate: **not passed / actual CARLA not run**. All synthetic smoke artifacts retain offline-only or failed-runtime status.

## Review decisions
- Actual controller accuracy, callback delivery under load, live-server cleanup and actual blueprint measurements remain pending the real probe. Offline mocks cannot decide these.
- Python 3.10 behavior, originally left unjudged by the reviewer, was subsequently checked with a private real Python 3.10.22 interpreter.
- Dataset links are outside Task 1 and remain covered by the approved later-task plan.
- No deferred minor findings.

## Required external evidence
Run capture/build/run on CARLA 0.9.16 with the official unmodified ScenarioRunner v0.9.16 commit, then return the exact probe directory and results.zip. Runtime must pass all declared gates before the application pipeline is expanded.
