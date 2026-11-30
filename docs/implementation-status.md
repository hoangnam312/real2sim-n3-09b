# Implementation status — 2026-11-30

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
